"""Read standalone HumanGripper encoders and optional wrist cameras."""

import hashlib
import json
import math
import threading
import time
from pathlib import Path

from .camera_writer import CameraWriter
from .gripper_calibration import SIDES, nominal_gripper_inverted


class GripperEncoder:
    """Poll one calibrated gripper without writing motor registers."""

    def __init__(self, side, config, calibration_path):
        from lerobot.motors import MotorCalibration
        from lerobot.motors.human_gripper import HumanGripperSetupConfig, _make_bus

        name = f"HumanGripper_{side[0].upper()}"
        payload = calibration_path.read_bytes()
        self.calibration_sha256 = hashlib.sha256(payload).hexdigest()
        previous = json.loads(payload)
        motor = MotorCalibration(**previous[name])
        options = HumanGripperSetupConfig(
            name=name,
            port=str(config["port"]),
            model=config.get("model", "sts3215"),
            motor_id=config.get("motor_id", motor.id),
        )
        if motor.id != options.motor_id:
            raise ValueError(f"{side} encoder ID does not match its motor calibration")
        self.bus, self.name = _make_bus(options), name
        self.bus.calibration = {name: motor}
        self.bus.connect()
        try:
            if not self.bus.is_calibrated:
                raise ValueError(f"{side} encoder calibration does not match the actuator")
        except BaseException:
            self.close()
            raise

    def read(self):
        before = time.monotonic()
        count = self.bus.read("Present_Position", self.name, normalize=False)
        after = time.monotonic()
        return (before + after) / 2, {"count": int(count), "read_duration_s": after - before}

    def close(self):
        self.bus.disconnect(disable_torque=False)


def open_gripper_sources(settings, path, resources, *, sides=None, calibration=None):
    """Open the selected encoders and register their ownership with the caller."""
    sides = tuple(settings) if sides is None else sides
    if not sides or not set(sides) <= set(SIDES):
        raise ValueError("Specify the active standalone left and/or right gripper encoders")
    if not set(sides) <= settings.keys():
        raise ValueError("Select an encoder for each active HumanGripper")
    ports = [Path(settings[side]["port"]).resolve() for side in sides]
    if len(set(ports)) != len(ports):
        raise ValueError("Grippers must use separate controller ports")
    sources = {}
    for side in sides:
        config = settings[side]
        identifiers = {key: config.get(key) for key in ("sensor_id", "mount_id")}
        for key, value in identifiers.items():
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"{side} {key} must identify the installed sensor/mount")
        profile = calibration["sides"][side] if calibration is not None else None
        if profile and any(value != profile[key] for key, value in identifiers.items()):
            raise ValueError(f"{side} sensor or mount differs from the calibration")
        invert = config.get("invert")
        if invert is None:
            invert = nominal_gripper_inverted(profile["gripper"]) if profile else False
        if type(invert) is not bool:
            raise ValueError(f"{side} gripper inversion must be true, false or automatic")
        encoder = GripperEncoder(side, config, (path.parent / config["motor_calibration"]).resolve())
        resources.callback(encoder.close)
        if profile and encoder.calibration_sha256 != profile["gripper"]["human_calibration_sha256"]:
            raise ValueError(f"{side} encoder calibration does not match")
        sources[f"gripper_{side}"] = (
            encoder,
            1 / 60,
            {
                **identifiers,
                "calibration_sha256": encoder.calibration_sha256,
                "timestamp": "pc_monotonic_read_midpoint",
                "invert": invert,
            },
        )
    return sources


class AccessoryRecorder:
    def __init__(self, output, origin, abort, errors, *, on_sample=None):
        self.output, self.origin, self.abort, self.errors = output, origin, abort, errors
        self.on_sample = on_sample
        self.stop = threading.Event()
        self.threads = []
        self.streams = {}

    def start(self, sources, started_at):
        for name, (source, period, metadata) in sources.items():
            camera = name.startswith("wrist_")
            if camera:
                (self.output / name).mkdir()
            self._start_stream(name, source, period, dict(metadata), started_at, camera=camera)
        return self.streams

    def _start_stream(self, name, source, period, metadata, started_at, *, camera):
        metadata.update(file=f"{name}.jsonl", frames=0)
        if camera:
            metadata["frame_id_source"] = (
                "camera_sequence" if hasattr(source, "last_frame_id") else "recorder_sequence"
            )
        self.streams[name] = metadata

        def record():
            try:
                previous = float("-inf")
                with (self.output / metadata["file"]).open("x", encoding="utf-8") as file:
                    if camera:
                        writer = CameraWriter(self.output, file, name)
                        # Keep one nominal period of pre-roll for nearest-frame alignment at the start.
                        earliest = started_at - 1 / (metadata.get("nominal_fps") or metadata["fps"])
                        try:
                            with writer:
                                while not self.stop.is_set():
                                    recorded = writer.record_frame(
                                        source,
                                        origin=self.origin,
                                        earliest=earliest,
                                        directory=name,
                                        shape=(metadata["height"], metadata["width"], 3),
                                        stop=self.stop,
                                    )
                                    if recorded is not None and self.on_sample is not None:
                                        self.on_sample(name, recorded[0]["timestamp_s"], recorded)
                        finally:
                            metadata.update(frames=writer.frames, writer=writer.stats())
                        return
                    while not self.stop.is_set():
                        start = time.monotonic()
                        stamp, data = source.read()
                        if not math.isfinite(stamp) or stamp <= previous:
                            raise ValueError(f"{name} timestamps must be finite and increase")
                        if self.stop.is_set():
                            break
                        previous = stamp
                        rel_stamp = stamp - self.origin
                        file.write(
                            json.dumps({"timestamp_s": rel_stamp, **data}, allow_nan=False) + "\n"
                        )
                        metadata["frames"] += 1
                        if self.on_sample is not None:
                            self.on_sample(name, rel_stamp, data)
                        self.stop.wait(max(0, period - (time.monotonic() - start)))
            except Exception as exc:
                self.errors.append(exc)
                self.stop.set()
                self.abort.set()

        worker = threading.Thread(target=record, name=name, daemon=True)
        worker.start()
        self.threads.append(worker)

    def close(self):
        self.stop.set()
        for worker in self.threads:
            worker.join()
        if any(stream["frames"] == 0 for stream in self.streams.values()):
            self.errors.append(RuntimeError("Accessory stream has no samples"))
