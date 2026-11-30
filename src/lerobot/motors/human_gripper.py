# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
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

from collections.abc import Callable
from dataclasses import asdict, dataclass
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Literal

from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, TELEOPERATORS
from lerobot.utils.io_utils import write_json

from .motors_bus import DriveMode, Motor, MotorCalibration, MotorNormMode, SerialMotorsBus


@dataclass
class HumanGripperSetupConfig:
    """Bus settings for one handheld gripper motor."""

    name: Literal["HumanGripper_L", "HumanGripper_R"]
    port: str
    model: str = "sts3215"
    motor_id: int = 1

    def __post_init__(self) -> None:
        if not self.port or self.port.strip() != self.port:
            raise ValueError("Select a valid serial port.")
        if not self.model or self.model.strip() != self.model:
            raise ValueError("Enter a valid motor model.")
        if not 0 <= self.motor_id <= 252:
            raise ValueError("Motor ID must be between 0 and 252.")


def _make_bus(config: HumanGripperSetupConfig) -> SerialMotorsBus:
    return SerialMotorsBus(
        port=config.port,
        motors={config.name: Motor(config.motor_id, config.model, MotorNormMode.RANGE_0_100)},
    )


def setup_human_gripper(config: HumanGripperSetupConfig) -> int:
    """Set up a gripper with its motor isolated on the selected bus and return the baud rate."""
    bus = _make_bus(config)
    try:
        bus.setup_motor(config.name)
    finally:
        bus.disconnect(disable_torque=False)
    return bus.default_baudrate


def _read_position(bus: SerialMotorsBus, name: str, resolution: int) -> int:
    position = int(bus.read("Present_Position", name, normalize=False, num_retry=2))
    if not 0 <= position < resolution:
        raise ValueError(f"{name} reported position {position} outside its encoder range.")
    return position


def _measure_calibration(
    bus: SerialMotorsBus, name: str, drive_mode: int, confirm: Callable[[str], object]
) -> MotorCalibration:
    motor = bus.motors[name]
    resolution = bus.resolution(motor.model)
    if bus._definition(name).homing_offset_sign is None:
        bus.reset_calibration()
        homing_offset = 0
    else:
        homing_offset = bus.set_half_turn_homings()[name]
    midpoint = _read_position(bus, name, resolution)

    confirm(f"Fully close {name} by hand within its working range.")
    closed = _read_position(bus, name, resolution)
    confirm(f"Fully open {name} by hand within its working range.")
    opened = _read_position(bus, name, resolution)

    range_min, range_max = sorted((closed, opened))
    if not range_min < midpoint < range_max:
        raise ValueError("The closed and open positions must bracket the midpoint. Start halfway open.")
    if bus._inverts_in_software(name):
        drive_mode = (DriveMode.INVERTED if closed > opened else DriveMode.NON_INVERTED).value
    return MotorCalibration(motor.id, drive_mode, homing_offset, range_min, range_max)


def calibrate_human_gripper(config: HumanGripperSetupConfig, confirm: Callable[[str], object]) -> Path:
    """Calibrate one gripper by hand. The confirmation callback can raise to cancel."""
    name = config.name
    path = HF_LEROBOT_CALIBRATION / TELEOPERATORS / "human_gripper" / f"{name}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    bus = _make_bus(config)
    try:
        bus.connect()
        _, detected_id = bus._find_single_motor(name, bus.default_baudrate)
        if detected_id != config.motor_id:
            raise ValueError(f"Expected motor ID {config.motor_id} for {name}, found ID {detected_id}.")

        previous_calibration = bus.read_calibration()
        position_mode = bus._definition(name).operating_modes.get("position")
        previous_mode = bus.read("Operating_Mode", name) if position_mode is not None else None
        bus.disable_torque(num_retry=2)
        confirm(f"Hold {name} halfway open by hand.")

        try:
            if previous_mode != position_mode:
                bus.set_operating_mode("position")
            calibration = _measure_calibration(bus, name, previous_calibration[name].drive_mode, confirm)
            with TemporaryDirectory(dir=path.parent) as directory:
                staged = Path(directory) / path.name
                write_json({name: asdict(calibration)}, staged)
                bus.write_calibration({name: calibration})
                if not bus.is_calibrated:
                    raise RuntimeError(f"{name} did not retain the new calibration.")
                staged.replace(path)
        except (Exception, KeyboardInterrupt) as error:
            try:
                bus.write_calibration(previous_calibration)
                if previous_mode is not None and previous_mode != position_mode:
                    bus.write("Operating_Mode", name, previous_mode)
                if not bus.is_calibrated:
                    raise RuntimeError("The calibration read back from the motor did not match.")
            except Exception as restore_error:
                raise RuntimeError(
                    f"{name} calibration did not complete and the previous calibration could not be restored. "
                    f"{restore_error}"
                ) from error
            raise
    finally:
        bus.disconnect(disable_torque=False)

    return path
