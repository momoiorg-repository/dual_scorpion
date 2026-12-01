# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Calibration module for the web interface.

This module provides calibration functionality similar to the CLI calibrate.py,
but adapted for the web interface with step-by-step guidance.
"""

import logging
import threading
import time
from copy import deepcopy
from dataclasses import dataclass
from typing import Any, Literal
from uuid import uuid4

from lerobot.motors import MotorCalibration
from lerobot.motors.human_gripper import HumanGripperSetupConfig, calibrate_human_gripper
from lerobot.robots import (
    Robot,
    make_robot_from_config,
)
from lerobot.teleoperators import (
    Teleoperator,
    make_teleoperator_from_config,
)
from lerobot.utils.utils import init_logging

from .hardware import RobotModel, scorpion_follower, scorpion_leader
from .utils.config import is_valid_robot_name
from .utils.devices import follower_lock, safe_disconnect_device

SCORPION_MIN_MOVEMENT_STEPS = 32

logger = logging.getLogger(__name__)

# Feetech sts3215 Present_Position readings are 12-bit (0-4095). A reading at or
# below 0, or at/above this loose ceiling, is a bad frame (disconnected motor or
# an encoder wrap-around) rather than a real joint position, so it's filtered out
# everywhere a raw position is consumed.
_MIN_VALID_POSITION = 0
_MAX_VALID_POSITION = 5000

# A single-frame jump larger than this is the encoder wrapping past 0/4095
# (a ~4096-step delta), not real motion — see CalibrationDiscontinuityError.
_MAX_POSITION_JUMP = 2000

# A recorded min..max sweep smaller than this many encoder steps means the joint
# barely moved; the user is warned their range of motion looks insufficient.
_MIN_CALIBRATION_RANGE = 100


def _is_valid_position(pos: float) -> bool:
    """True when a raw Present_Position reading sits within the plausible encoder
    range, filtering out 0/negative/extreme bad frames before they pollute the
    recorded min/max."""
    return _MIN_VALID_POSITION < pos < _MAX_VALID_POSITION


class CalibrationDiscontinuityError(Exception):
    """Raised when a motor position reading jumps across the encoder wrap-around.

    The Feetech encoder is 12-bit (0-4095); if calibration starts with a joint
    near a boundary, moving it past 0 or 4095 produces a single-frame delta of
    ~4096. The user-side fix is to start with all joints in the middle of their
    range, as documented in the SO-101 docs.
    """


class HumanGripperCalibrationCancelledError(Exception):
    """The operator stopped HumanGripper calibration."""


@dataclass
class CalibrationStatus:
    """Status information for calibration process"""

    calibration_active: bool = False
    status: str = "idle"
    device_type: str | None = None
    error: str | None = None
    message: str = ""
    step: int = 0  # Current calibration step
    total_steps: int = 1  # Total number of calibration steps
    current_positions: dict[str, float] = None
    recorded_ranges: dict[str, dict[str, float]] = None  # {motor: {min: val, max: val, current: val}}
    session_id: str | None = None


@dataclass
class CalibrationRequest:
    """Request parameters for starting calibration"""

    device_type: Literal["robot", "teleop"]
    port: str
    config_file: str
    robot_name: str | None = None  # Write back the port and calibration on success.
    robot_model: RobotModel = "so101"
    left_port: str = ""
    right_port: str = ""


class CalibrationManager:
    """Manages calibration process for the web interface"""

    def __init__(self):
        self.status = CalibrationStatus()
        self.device: Robot | Teleoperator | None = None
        self.calibration_thread: threading.Thread | None = None
        self.stop_calibration = False
        self._status_lock = threading.Lock()
        self._step_complete = threading.Event()
        self._recording_active = False
        self._start_positions = {}
        self._mins = {}
        self._maxes = {}
        self._homing_offsets = {}
        self._current_request: CalibrationRequest | None = None

        # Initialize logging
        init_logging()

    def get_status(self) -> CalibrationStatus:
        """Get current calibration status"""
        with self._status_lock:
            # Return a snapshot so status serialization cannot race with
            # range updates from the calibration worker.
            return deepcopy(self.status)

    def _update_status(self, **kwargs):
        """Update calibration status thread-safely"""
        with self._status_lock:
            for key, value in kwargs.items():
                if hasattr(self.status, key):
                    setattr(self.status, key, value)

    def _cache_recorded_ranges(self, positions: dict[str, float]) -> None:
        """Update cached range data for status polling."""
        # Build the update outside the lock to keep status polling responsive.
        updates = {
            motor: {
                "min": self._mins[motor],
                "max": self._maxes[motor],
                "current": pos,
            }
            for motor, pos in positions.items()
            if motor in self._mins
        }
        with self._status_lock:
            if self.status.status != "recording":
                return
            recorded_ranges = dict(self.status.recorded_ranges or {})
            recorded_ranges.update(updates)
            self.status.recorded_ranges = recorded_ranges

    def start_calibration(self, request: CalibrationRequest | HumanGripperSetupConfig) -> dict[str, Any]:
        """Start calibration while holding the same mutex as motor operations."""
        from . import record, replay, rollout, scorpion_mapping, teleoperate
        from .mocopi_recording import active as mocopi_recording_active

        with follower_lock:
            if mocopi_recording_active():
                return {"success": False, "message": "A Mocopi recording or camera test is currently active."}
            if (
                record.recording_active
                or replay.replay_active
                or rollout.inference_active
                or scorpion_mapping.mapping_active
                or teleoperate.teleoperation_busy()
            ):
                return {"success": False, "message": "Stop the current robot operation before calibrating."}
            return self._start_calibration(request)

    def _start_calibration(self, request: CalibrationRequest | HumanGripperSetupConfig) -> dict[str, Any]:
        try:
            if isinstance(request, HumanGripperSetupConfig):
                device_type, worker, steps = "human_gripper", self._human_gripper_worker, 3
                session_id = uuid4().hex
            else:
                # The configuration name becomes part of the LeRobot calibration file path.
                if not is_valid_robot_name(request.config_file):
                    return {"success": False, "message": "Invalid configuration name"}
                device_type, worker, steps = request.device_type, self._calibration_worker, 1
                session_id = None

            with self._status_lock:
                if self.status.calibration_active or (
                    self.calibration_thread and self.calibration_thread.is_alive()
                ):
                    return {"success": False, "message": "Calibration already active"}

                self._start_positions = {}
                self._mins = {}
                self._maxes = {}
                self._homing_offsets = {}
                self._current_request = request if isinstance(request, CalibrationRequest) else None
                self.stop_calibration = False
                self._step_complete.clear()
                self.status = CalibrationStatus(
                    calibration_active=True,
                    status="connecting",
                    device_type=device_type,
                    message="Connecting to device...",
                    total_steps=steps,
                    session_id=session_id,
                )
                self.calibration_thread = threading.Thread(target=worker, args=(request,), daemon=True)
                self.calibration_thread.start()

            result = {"success": True, "message": "Calibration started"}
            if session_id is not None:
                result["session_id"] = session_id
            return result

        except Exception as e:
            logger.error(f"Error starting calibration: {e}")
            self._update_status(
                calibration_active=False, status="error", error=str(e), message="Failed to start calibration"
            )
            return {"success": False, "message": str(e)}

    def complete_step(self, step: int | None = None, *, session_id: str | None = None) -> dict[str, Any]:
        """Complete the current calibration step"""
        try:
            if step is not None or session_id is not None:
                with self._status_lock:
                    if (
                        not session_id
                        or self.status.session_id != session_id
                        or self.status.status != "waiting"
                        or self.status.step != step
                    ):
                        return {"success": False, "message": "This gripper step is no longer active."}
                    self.status.status = "capturing"
                    self.status.message = "Reading the gripper position..."
                    self._step_complete.set()
                return {"success": True, "message": "Gripper position confirmed"}

            if not self.status.calibration_active:
                return {"success": False, "message": "No calibration active"}

            if self.status.status == "recording":
                if self._current_request and self._current_request.robot_model == "dual_scorpion":
                    ranges = self.get_status().recorded_ranges or {}
                    if not ranges or any(
                        row["max"] - row["min"] < SCORPION_MIN_MOVEMENT_STEPS for row in ranges.values()
                    ):
                        return {
                            "success": False,
                            "message": "Move every joint through its safe working range.",
                        }
                # Complete recording step
                self._recording_active = False
                self._step_complete.set()
                return {"success": True, "message": "Range recording completed"}

            else:
                return {"success": False, "message": f"Cannot complete step in status: {self.status.status}"}

        except Exception as e:
            logger.error(f"Error completing step: {e}")
            return {"success": False, "message": str(e)}

    def stop_calibration_process(
        self, *, session_id: str | None = None, robot_only: bool = False
    ) -> dict[str, Any]:
        """Stop calibration process"""
        try:
            with self._status_lock:
                is_gripper = self.status.device_type == "human_gripper"
                if (
                    not self.status.calibration_active
                    or (robot_only and is_gripper)
                    or (session_id is not None and self.status.session_id != session_id)
                ):
                    return {"success": False, "message": "No calibration active"}
                if (
                    is_gripper
                    and self.status.status == "capturing"
                    and self.status.step == self.status.total_steps
                ):
                    return {"success": False, "message": "The gripper calibration is being saved."}
                self.stop_calibration = True
                self._recording_active = False
                self.status.status = "stopping"
                self.status.message = "Stopping calibration..."
                self._step_complete.set()
                thread = self.calibration_thread

            logger.info("Stopping calibration process...")
            if thread and thread.is_alive():
                thread.join(timeout=5.0)

            if thread and thread.is_alive():
                return {
                    "success": True,
                    "message": "Stopping calibration. The serial ports are still in use.",
                }

            with follower_lock:
                # Preserve a restore error and avoid clearing a newly started calibration.
                if self.calibration_thread is thread and self.get_status().status != "error":
                    self._cleanup_and_finish("Calibration stopped", status="idle")

            logger.info("Calibration stop completed")
            return {"success": True, "message": "Calibration stopped"}

        except Exception as e:
            logger.error(f"Error stopping calibration: {e}")
            # Force cleanup on error too
            self._cleanup_and_finish("Calibration stopped with error", status="error")
            return {"success": False, "message": str(e)}

    def _confirm_gripper_position(self, instruction: str) -> None:
        with self._status_lock:
            if self.stop_calibration:
                raise HumanGripperCalibrationCancelledError
            self._step_complete.clear()
            self.status.step += 1
            self.status.status = "waiting"
            self.status.message = instruction

        # Release the port even if the browser closes during calibration.
        if not self._step_complete.wait(timeout=300):
            raise TimeoutError("Timed out waiting for the gripper position.")
        if self.stop_calibration:
            raise HumanGripperCalibrationCancelledError

    def _human_gripper_worker(self, request: HumanGripperSetupConfig) -> None:
        try:
            path = calibrate_human_gripper(request, self._confirm_gripper_position)
        except HumanGripperCalibrationCancelledError:
            self._cleanup_and_finish("Calibration cancelled", status="idle")
        except Exception as exc:
            logger.exception("Human gripper calibration failed")
            self._cleanup_and_finish(str(exc), status="error")
        else:
            self._cleanup_and_finish(f"Calibration saved to {path}", status="completed")

    def _calibration_worker(self, request: CalibrationRequest):
        """Worker thread for calibration process"""
        try:
            logger.info(f"Starting calibration worker for {request.device_type}")

            # Create device configuration
            if request.robot_model == "dual_scorpion":
                factory = scorpion_follower if request.device_type == "robot" else scorpion_leader
                config = factory(request.left_port, request.right_port, request.config_file, calibrating=True)
                if (config.calibration_dir / f"{config.id}.json").exists():
                    raise FileExistsError("Use a new configuration name for Dual Scorpion calibration.")
            elif request.device_type == "robot":
                from lerobot.robots.so_follower import SO101FollowerConfig

                config = SO101FollowerConfig(port=request.port, id=request.config_file)
            elif request.device_type == "teleop":
                from lerobot.teleoperators.so_leader import SO101LeaderConfig

                config = SO101LeaderConfig(port=request.port, id=request.config_file)
            else:
                raise ValueError(f"Unknown device type: {request.device_type}")

            self._update_status(status="connecting", message="Connecting to device...")

            # Create and connect device
            if request.device_type == "robot":
                self.device = make_robot_from_config(config)
            else:
                self.device = make_teleoperator_from_config(config)

            logger.info("Connecting to device...")
            if request.robot_model == "dual_scorpion":
                # Configure and calibrate with torque disabled, without the follower's startup hold.
                for _, bus in self._calibration_buses():
                    bus.connect()
            else:
                self.device.connect(calibrate=False)

            if self.stop_calibration:
                logger.info("Calibration stopped after device connection")
                self._cleanup_and_finish("Calibration cancelled")
                return

            # Start Step 1: Homing
            self._step_homing()

            if self.stop_calibration:
                logger.info("Calibration stopped after homing step")
                self._cleanup_and_finish("Calibration cancelled")
                return

            # Start Step 2: Range Recording
            self._step_range_recording()

            if self.stop_calibration:
                logger.info("Calibration stopped after recording step")
                self._cleanup_and_finish("Calibration cancelled")
                return

            # Complete calibration
            self._complete_calibration()

            logger.info("Calibration completed successfully")
            self._cleanup_and_finish("Calibration completed successfully", status="completed")

        except CalibrationDiscontinuityError as e:
            logger.error(f"Calibration discontinuity: {e}")
            self._update_status(error=str(e))
            self._cleanup_and_finish(str(e), status="error")
        except Exception as e:
            logger.exception(f"Calibration error: {e}")
            # Ensure cleanup happens even on error
            self._cleanup_and_finish(f"Calibration failed: {e}", status="error")
        finally:
            # Ensure we always clean up and reset the active flag
            logger.info("Calibration worker thread finishing")
            if self.status.calibration_active:
                logger.warning(
                    "Worker thread ending but calibration still marked as active - forcing cleanup"
                )
                self._cleanup_and_finish("Calibration stopped", status="idle")

    def _calibration_buses(self):
        if self._current_request and self._current_request.robot_model == "dual_scorpion":
            return (("right_", self.device.right_bus), ("left_", self.device.left_bus))
        return (("", self.device.bus),)

    def _positions(self):
        return {
            f"{prefix}{motor}": value
            for prefix, bus in self._calibration_buses()
            for motor, value in bus.sync_read("Present_Position", normalize=False).items()
        }

    def _step_homing(self):
        """Auto-capture homing offsets from the device's current position."""
        logger.info("Setting homing offsets from current position")

        # Disable torque to allow manual movement during recording
        self._homing_offsets = {}
        for prefix, bus in self._calibration_buses():
            bus.disable_torque()
            bus.set_operating_mode("position")
            self._homing_offsets.update(
                {f"{prefix}{motor}": offset for motor, offset in bus.set_half_turn_homings().items()}
            )
        logger.info(f"Calculated homing offsets: {self._homing_offsets}")

    def _step_range_recording(self):
        """Record range of motion as the user moves all joints."""
        logger.info("Starting range recording step")

        # Initialize range tracking with retry and validation
        self._start_positions = {}
        for attempt in range(5):  # Try multiple times to get valid initial positions
            try:
                positions = self._positions()
                # Validate initial positions
                valid_positions = {}
                for motor, pos in positions.items():
                    if _is_valid_position(pos):
                        valid_positions[motor] = pos

                if len(valid_positions) == len(positions):  # All positions are valid
                    self._start_positions = valid_positions
                    break
                else:
                    logger.warning(f"Attempt {attempt + 1}: Got invalid initial positions, retrying...")
                    time.sleep(0.1)
            except Exception as e:
                logger.warning(f"Attempt {attempt + 1}: Failed to read initial positions: {e}")
                time.sleep(0.1)

        if not self._start_positions:
            raise RuntimeError("Could not get valid initial positions after multiple attempts")

        logger.info(f"Starting positions for range recording: {self._start_positions}")

        self._mins = self._start_positions.copy()
        self._maxes = self._start_positions.copy()
        logger.info(f"Initialized mins: {self._mins}")
        logger.info(f"Initialized maxes: {self._maxes}")

        self._update_status(
            status="recording",
            step=1,
            message="Move ALL joints through their FULL ranges of motion - from minimum to maximum positions. Ensure each joint moves significantly from its starting position.",
            recorded_ranges={
                motor: {"min": pos, "max": pos, "current": pos}
                for motor, pos in self._start_positions.items()
            },
        )

        self._recording_active = True
        prev_positions: dict[str, int] = dict(self._start_positions)

        # Record positions until user completes step
        while not self._step_complete.is_set() and not self.stop_calibration:
            try:
                positions = self._positions()

                if positions:
                    # Validate the readings - filter out invalid/zero values
                    valid_positions = {}
                    for motor, pos in positions.items():
                        # Filter out clearly invalid readings (0, negative, or extreme values)
                        if _is_valid_position(pos):
                            valid_positions[motor] = pos
                        else:
                            logger.debug(f"Filtered invalid position for {motor}: {pos}")

                    # Only update if we have valid readings
                    if valid_positions:
                        for motor, pos in valid_positions.items():
                            if (
                                motor in prev_positions
                                and abs(pos - prev_positions[motor]) > _MAX_POSITION_JUMP
                            ):
                                raise CalibrationDiscontinuityError(
                                    "Motor discontinuity detected. Make sure to start "
                                    "the calibration with the robot in a middle position "
                                    "- all joints in the middle of their ranges."
                                )
                            prev_positions[motor] = pos
                            if motor in self._mins:
                                self._mins[motor] = min(self._mins[motor], pos)
                                self._maxes[motor] = max(self._maxes[motor], pos)

                        # Update cached ranges for the status endpoint.
                        self._cache_recorded_ranges(valid_positions)

                time.sleep(0.05)  # 20Hz update rate
            except CalibrationDiscontinuityError:
                raise
            except Exception as e:
                logger.warning(f"Error reading positions during recording: {e}")
                time.sleep(0.2)

        if self.stop_calibration:
            logger.info("Range recording step cancelled due to stop request")
            return

        # Log the final recorded ranges for debugging
        logger.info("Final recorded ranges:")
        for motor in self._mins:
            logger.info(
                f"  {motor}: min={self._mins[motor]}, max={self._maxes[motor]}, range={self._maxes[motor] - self._mins[motor]}"
            )

        # Validate ranges
        same_min_max = [motor for motor in self._mins if self._mins[motor] == self._maxes[motor]]
        if same_min_max:
            raise ValueError(f"Some motors have the same min and max values: {same_min_max}")

        # Check for insufficient range movement (less than 100 motor steps)
        insufficient_range = []
        for motor in self._mins:
            range_diff = self._maxes[motor] - self._mins[motor]
            if range_diff < _MIN_CALIBRATION_RANGE:
                insufficient_range.append(f"{motor}: {range_diff}")

        if insufficient_range:
            logger.warning(
                f"Some motors may not have been moved through sufficient range: {insufficient_range}"
            )
            logger.warning("Consider moving all joints through their full range of motion during calibration")

        self._step_complete.clear()
        logger.info("Range recording step completed")

    def _complete_calibration(self):
        """Complete the calibration and save results"""
        logger.info("Completing calibration...")

        calibration = {
            f"{prefix}{name}": MotorCalibration(
                id=motor.id,
                drive_mode=0,
                homing_offset=self._homing_offsets[f"{prefix}{name}"],
                range_min=self._mins[f"{prefix}{name}"],
                range_max=self._maxes[f"{prefix}{name}"],
            )
            for prefix, bus in self._calibration_buses()
            for name, motor in bus.motors.items()
        }
        for prefix, bus in self._calibration_buses():
            bus.write_calibration({name: calibration[f"{prefix}{name}"] for name in bus.motors})
        self.device.calibration = calibration
        self.device._save_calibration()

        logger.info(f"Calibration saved to {self.device.calibration_fpath}")

        # Robot-record write-back: if this calibration was launched from a tile,
        # update the robot's port + config field for the side that was just calibrated.
        request = self._current_request
        if request is not None and request.robot_name:
            from .utils.config import save_robot_record

            side = "leader" if request.device_type == "teleop" else "follower"
            patch = {f"{side}_config": f"{request.config_file}.json"}
            if request.robot_model == "dual_scorpion":
                patch.update(
                    {f"{side}_left_port": request.left_port, f"{side}_right_port": request.right_port}
                )
            else:
                patch[f"{side}_port"] = request.port
            try:
                save_robot_record(request.robot_name, patch, allow_create=False)
            except Exception as e:
                logger.warning(f"Robot-record write-back failed for {request.robot_name}: {e}")

    def _cleanup_and_finish(self, message: str, status: str = "completed"):
        """Clean up and finish calibration"""
        self._cleanup_device()
        self._recording_active = False
        self._update_status(calibration_active=False, status=status, message=message)

    def _cleanup_device(self):
        """Clean up device connection.

        Uses safe_disconnect_device so a failed disconnect (flaky USB/serial)
        force-releases the port/cameras instead of leaving the device busy and
        blocking the next calibration/teleop/record run.
        """
        if self.device:
            logger.info("Disconnecting device...")
            safe_disconnect_device(self.device, logger, context="calibration cleanup")
            self.device = None


# Global calibration manager instance
calibration_manager = CalibrationManager()
