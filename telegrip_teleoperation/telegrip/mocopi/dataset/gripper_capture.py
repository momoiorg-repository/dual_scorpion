"""Read standalone HumanGripper encoders and optional wrist cameras."""

import hashlib
import json
import threading
import time
from pathlib import Path

import yaml

from ..camera import UvcCamera
from .gripper_calibration import SIDES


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


class AccessoryRecorder:
    def __init__(self, path, output, origin, stop, errors, *, borrowed=None):
        self.path, self.output = Path(path).resolve() if path else None, output
        self.borrowed = borrowed
        self.origin, self.stop, self.errors = origin, stop, errors
        self.threads = []
        self.sources = []
        self.streams = {}

    def start(self):
        if self.borrowed is not None:
            for name, (source, period, metadata) in self.borrowed.items():
                directory = None
                if name.startswith("wrist_"):
                    directory = self.output / name
                    directory.mkdir()
                self._start_stream(name, source, period, dict(metadata), directory=directory)
            return self.streams
        settings = yaml.safe_load(self.path.read_text())
        grippers = settings["grippers"]
        if not grippers or not set(grippers) <= set(SIDES):
            raise ValueError("Specify the active standalone left and/or right gripper encoders")
        ports = [str(Path(config["port"]).resolve()) for config in grippers.values()]
        if len(set(ports)) != len(ports):
            raise ValueError("Grippers must use separate controller ports")
        for side, config in grippers.items():
            for key in ("sensor_id", "mount_id"):
                if not isinstance(config[key], str) or not config[key].strip():
                    raise ValueError(f"{side} {key} must identify the installed sensor/mount")
            encoder = GripperEncoder(side, config, (self.path.parent / config["motor_calibration"]).resolve())
            self._start_stream(
                f"gripper_{side}",
                encoder,
                1 / 60,
                {
                    "sensor_id": config["sensor_id"],
                    "mount_id": config["mount_id"],
                    "calibration_sha256": encoder.calibration_sha256,
                    "timestamp": "pc_monotonic_read_midpoint",
                },
            )
        for side, config in settings.get("wrist_cameras", {}).items():
            if side not in SIDES:
                raise ValueError("Wrist camera keys must be left/right")
            name = f"wrist_{side}"
            directory = self.output / name
            directory.mkdir()
            camera = UvcCamera(config)
            self._start_stream(
                name,
                camera,
                0.0,
                {
                    "height": config["height"],
                    "width": config["width"],
                    "timestamp": "pc_monotonic_camera_read",
                },
                directory=directory,
            )
        return self.streams

    def _start_stream(self, name, source, period, metadata, directory=None):
        self.sources.append(source)
        metadata.update(file=f"{name}.jsonl", frames=0)
        self.streams[name] = metadata

        def record():
            try:
                previous = float("-inf")
                with (self.output / metadata["file"]).open("x", encoding="utf-8") as file:
                    while not self.stop.is_set():
                        start = time.monotonic()
                        stamp, data = source.read()
                        if stamp <= previous:
                            raise ValueError(f"{name} timestamps stopped increasing")
                        previous = stamp
                        if directory is not None:
                            import cv2

                            if data.shape != (metadata["height"], metadata["width"], 3):
                                raise ValueError(f"{name} camera resolution changed")
                            target = directory / f"{metadata['frames']:08d}.jpg"
                            if not cv2.imwrite(str(target), data):
                                raise OSError(f"Could not write {target}")
                            data = {"file": str(target.relative_to(self.output))}
                        file.write(
                            json.dumps({"timestamp_s": stamp - self.origin, **data}, allow_nan=False) + "\n"
                        )
                        metadata["frames"] += 1
                        self.stop.wait(max(0, period - (time.monotonic() - start)))
            except Exception as exc:
                self.errors.append(exc)
                self.stop.set()

        worker = threading.Thread(target=record, name=name, daemon=True)
        worker.start()
        self.threads.append(worker)

    def close(self):
        for worker in self.threads:
            worker.join(timeout=3)
        for source in self.sources if self.borrowed is None else ():
            try:
                source.close()
            except Exception as exc:
                self.errors.append(exc)
        if any(worker.is_alive() for worker in self.threads):
            self.errors.append(RuntimeError("Accessory capture worker did not stop"))
        if any(stream["frames"] == 0 for stream in self.streams.values()):
            self.errors.append(RuntimeError("Accessory stream has no samples"))
