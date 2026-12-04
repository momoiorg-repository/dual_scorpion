"""Record timestamped camera frames and mocopi poses without a robot or IK."""

import hashlib
import json
import sys
import threading
import time
from contextlib import ExitStack, nullcontext
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from ..calibration import HeadCalibration
from ..camera import UvcCamera, camera_metadata, intrinsics_id, load_intrinsics, recording_camera_specs
from ..geometry import pose, validate_pose
from ..receiver import MocopiReceiver
from ..slam import SlamReceiver
from ..sources import fake_pair
from .camera_writer import CameraWriter, write_json_line
from .gripper_capture import AccessoryRecorder, open_gripper_sources

REQUIRED_BONES = (0, 10, 12, 13, 14, 16, 17, 18)
SCHEMA = "dual_scorpion.mocopi.capture.v1"


class CaptureRejectedError(ValueError):
    """A take failed while its devices can still be used for another take."""


def _count_rows_until(path, end_s):
    path = Path(path)
    if not path.is_file():
        return 0
    with path.open(encoding="utf-8") as file:
        return sum(json.loads(line)["timestamp_s"] <= end_s for line in file if line.strip())


def _summarize_camera_capture(root, metadata):
    from .gripper_quality import camera_measurements
    from .session import _read_rows

    profiles = {"camera": metadata["camera"]}
    profiles.update(
        {name: spec for name, spec in metadata.get("accessories", {}).items() if name.startswith("wrist_")}
    )
    for name, spec in profiles.items():
        path = root / f"{name}.jsonl"
        rows, stamps = _read_rows(path)
        nominal = spec.get("nominal_fps") or spec.get("fps") or metadata["camera"]["nominal_fps"]
        spec["capture_metrics"] = camera_measurements(stamps, rows, nominal, spec.get("writer"))


def set_usable_end(root, metadata, *, end_s, trim_end_s):
    """Mark the usable time window of a fully archived take."""
    metadata.update(usable_end_s=end_s, trim_end_s=trim_end_s)
    for stream in ("camera", "mocopi", "slam"):
        path = root / f"{stream}.jsonl"
        if path.is_file():
            metadata[f"usable_{stream}_frames"] = _count_rows_until(path, end_s)
    path = root / "session.json"
    staged = path.with_suffix(".json.tmp")
    staged.write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    staged.replace(path)


class FakeCamera:
    """Timed and visibly synthetic input for exercising the complete pipeline."""

    def __init__(self, config):
        self.width, self.height = int(config["width"]), int(config["height"])
        self.period = 1 / float(config["fps"])
        self.next_frame = time.monotonic()
        self.index = 0
        self.metadata = {**camera_metadata(config), "actual_fourcc": None, "timestamp": "fake_pc_monotonic"}
        self.last_frame_id = 0
        self.last_metrics = {}

    def read(self):
        import cv2

        started = time.monotonic()
        time.sleep(max(0, self.next_frame - started))
        stamp = time.monotonic()
        self.next_frame = stamp + self.period
        image = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        image[:, :, 0] = (self.index * 13) % 256
        cv2.putText(
            image,
            f"FAKE {self.index}",
            (10, min(45, self.height - 5)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 255),
            2,
        )
        self.index += 1
        if self.metadata["rotation"]:
            from lerobot.cameras.utils import clockwise_camera_rotation, get_cv2_rotation

            image = cv2.rotate(image, get_cv2_rotation(clockwise_camera_rotation(self.metadata["rotation"])))
        self.last_frame_id = self.index
        self.last_metrics = {
            "read_duration_s": stamp - started,
            "skipped_frames": 0,
            "sampled_content_repeat": False,
        }
        return stamp, image

    def close(self):
        pass


class QuitKeyWatcher:
    """Watch for a single ``q`` key while the main thread records camera frames."""

    def __init__(self, stop):
        self.stop = stop
        self._thread = None
        self._watcher_stop = threading.Event()
        self._old_termios = None
        self._fd = None

    def _watch(self):
        import select

        while not self._watcher_stop.is_set() and not self.stop.is_set():
            if select.select([sys.stdin], [], [], 0.05)[0] and sys.stdin.read(1).lower() == "q":
                self.stop.set()
                break

    def __enter__(self):
        if not sys.stdin.isatty():
            return self
        import termios
        import tty

        self._fd = sys.stdin.fileno()
        self._old_termios = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        self._thread = threading.Thread(target=self._watch, name="capture-quit-key", daemon=True)
        self._thread.start()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self._watcher_stop.set()
        if self._thread:
            self._thread.join(timeout=1)
        if self._old_termios is not None:
            import termios

            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_termios)
        return False


class FakeMocopi:
    def __init__(self, fps):
        self.period = 1 / float(fps)
        self.start = self.next_sample = time.monotonic()
        self.index = 0

    def poll(self):
        stamp = time.monotonic()
        if stamp < self.next_sample:
            return []
        self.next_sample = stamp + self.period
        sample, _ = fake_pair(stamp - self.start, stamp)
        sample.frame_id = self.index
        self.index += 1
        return [sample]

    def close(self):
        pass


class FakeSlam:
    def __init__(self, fps, start):
        self.period = 1 / float(fps)
        self.start = self.next_sample = start

    def poll(self):
        stamp = time.monotonic()
        if stamp < self.next_sample:
            return []
        self.next_sample = stamp + self.period
        return [fake_pair(stamp - self.start, stamp)[1]]

    def close(self):
        pass


def capture_session(
    config,
    output,
    duration,
    task,
    *,
    fake=False,
    camera=None,
    receiver=None,
    head_source="mocopi",
    image_port=12354,
    slam_receiver=None,
    calibration=None,
    reference_id=None,
    trim_end_s=0.0,
    manual_stop=None,
    accessories=None,
    accessory_sources=None,
    camera_role="head",
    keep_devices=False,
    on_started=None,
):
    """Write one immutable raw session. Each stream keeps its acquisition times.

    The camera timestamp is the PC's monotonic time just after its blocking
    read; mocopi timestamps are PC receive times, adjusted by config. These
    are not exposure times or measured sensor timestamps.
    """
    if not np.isfinite(duration) or duration <= 0 or not task.strip():
        raise ValueError("duration must be positive and task must not be empty")
    if not np.isfinite(trim_end_s) or not 0 <= trim_end_s < duration:
        raise ValueError("trim_end_s must be 0 or positive and less than duration")
    if head_source not in ("mocopi", "slam") or not 0 < image_port <= 65535:
        raise ValueError("head_source must be mocopi/slam and image_port must be valid")
    if reference_id is not None and not reference_id.strip():
        raise ValueError("reference_id must not be empty")
    if accessories is not None and (fake or reference_id is None):
        raise ValueError("Live gripper capture needs an explicit reference ID and real sources")
    options_path = Path(accessories).resolve() if accessories else None
    options = yaml.safe_load(options_path.read_text()) if options_path else {}
    config_camera = config["camera"]
    sources = dict(accessory_sources or {})
    additional_cameras = {}
    if camera is None and (head_source == "mocopi" or fake):
        configured_wrists = config.get("wrist_cameras", {}) if accessory_sources is None else {}
        camera_settings = recording_camera_specs(
            config_camera,
            options.get("wrist_cameras", configured_wrists),
            fake=fake,
        )
        camera_role = next(iter(camera_settings))
        config_camera = camera_settings.pop(camera_role)
        additional_cameras = camera_settings
    elif options_path:
        # The external SLAM bridge supplies the primary stream.
        camera_settings = recording_camera_specs(config_camera, options.get("wrist_cameras", {}))
        if "head" not in camera_settings:
            raise ValueError("The external camera must be enabled")
        config_camera = camera_settings.pop("head")
        additional_cameras = camera_settings
    if head_source == "slam" and (
        camera_role != "head" or config_camera.get("rotation", 0) or not config_camera.get("enabled", True)
    ):
        raise ValueError("The SLAM bridge needs its calibrated, unrotated head camera")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / "images").mkdir()
    origin = time.monotonic()
    metadata = {
        "schema": SCHEMA,
        "status": "recording",
        "source": "fake" if fake else "real",
        "task": task.strip(),
        "requested_duration_s": float(duration),
        "trim_end_s": float(trim_end_s),
        "stop_method": "duration",
        "camera_role": camera_role,
        "camera": {
            **camera_metadata(config_camera),
            "timestamp": "pc_monotonic_after_camera_read",
            "image_format": "jpeg_bgr",
            "rectified": head_source == "slam",
        },
        "mocopi": {
            "mode_declared": config["mocopi"]["tracking_mode"],
            "timestamp": "pc_monotonic_udp_receive_plus_offset",
            "timestamp_offset_s": config["mocopi"]["timestamp_offset_s"],
            "coordinate_axes": "x_forward_y_left_z_up",
            "position_unit": "metre",
            "quaternion_order": "xyzw",
            "bone_space": "mocopi_global",
            "reference_id": reference_id.strip() if reference_id is not None else None,
        },
        "head_pose_source": head_source,
        "startup_head_error_m": config["tracking"]["startup_head_error_m"],
        "startup_head_error_rad": config["tracking"]["startup_head_error_rad"],
        "gripper_recorded": False,
        "robot_ik_at_capture": False,
    }
    metadata_path = output / "session.json"

    def save_metadata():
        temp = metadata_path.with_suffix(".json.tmp")
        temp.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temp.replace(metadata_path)

    save_metadata()
    stop = threading.Event()
    manual_stop = manual_stop if manual_stop is not None else threading.Event()
    ready = threading.Event()
    slam_ready = threading.Event()
    usable_end_s = -np.inf
    receive_until = np.inf
    tail = (
        config["tracking"]["timeout_s"]
        if head_source == "slam"
        else min(0.1, config["tracking"]["max_pair_dt_s"])
    )
    if head_source == "mocopi":
        slam_ready.set()
    errors = []
    counts = {"camera_frames": 0, "mocopi_frames": 0, "mocopi_discarded": 0}
    worker = None
    accessory_recorder = None
    accessory_devices = ExitStack()
    try:
        if receiver is None:
            receiver = (
                FakeMocopi(config_camera["fps"])
                if fake
                else MocopiReceiver(
                    config["mocopi"]["host"],
                    config["mocopi"]["port"],
                    config["mocopi"]["source_ip"],
                    config["mocopi"]["timestamp_offset_s"],
                )
            )
        if head_source == "slam":
            if calibration is None:
                if fake:
                    extrinsic = pose([0.035, -0.015, 0.06], Rotation.from_rotvec([0.2, -0.1, 0.15]).as_quat())
                    calibration = HeadCalibration(1.7, pose(), extrinsic, {}, "fake", "fake")
                else:
                    calibration = HeadCalibration.load(config["slam"]["head_calibration"])
                    if calibration.intrinsics_id != intrinsics_id(config["slam"]["intrinsics"]):
                        raise ValueError("Head calibration and camera intrinsics do not match")
            if slam_receiver is None:
                slam_receiver = (
                    FakeSlam(config_camera["fps"], receiver.start)
                    if fake
                    else SlamReceiver(config["slam"]["pose_port"])
                )
            calibration.save(output / "head_calibration.yaml")
            metadata["head_calibration_sha256"] = hashlib.sha256(
                (output / "head_calibration.yaml").read_bytes()
            ).hexdigest()
            counts.update(slam_frames=0, slam_invalid=0)
        intrinsic_path = Path(config["slam"]["intrinsics"])
        if camera_role == "head" and config_camera.get("rotation", 0):
            metadata["camera"]["intrinsics_status"] = (
                "rotation differs from native calibration; intrinsics omitted"
            )
        preferred = config_camera.get("preferred_device_name")
        name = config_camera.get("device_name")
        wrong_intrinsics_camera = (
            camera_role == "head" and preferred and name and preferred.casefold() not in name.casefold()
        )
        if wrong_intrinsics_camera:
            metadata["camera"]["intrinsics_status"] = (
                "camera differs from calibration profile; intrinsics omitted"
            )
        if (
            not fake
            and camera_role == "head"
            and not config_camera.get("rotation", 0)
            and not wrong_intrinsics_camera
            and intrinsic_path.is_file()
        ):
            try:
                load_intrinsics(intrinsic_path, [int(config_camera["width"]), int(config_camera["height"])])
            except ValueError:
                if head_source == "slam":
                    raise
                metadata["camera"]["intrinsics_status"] = "resolution mismatch"
            else:
                (output / "intrinsics.yaml").write_bytes(intrinsic_path.read_bytes())
                metadata["camera"]["intrinsics_sha256"] = hashlib.sha256(
                    intrinsic_path.read_bytes()
                ).hexdigest()
        if camera is None and (head_source == "mocopi" or fake):
            camera = FakeCamera(config_camera) if fake else UvcCamera(config_camera)
        for name, spec in additional_cameras.items():
            wrist = FakeCamera(spec) if fake else UvcCamera(spec)
            accessory_devices.callback(wrist.close)
            sources[name] = (wrist, 0, wrist.metadata)
        if options_path:
            sources.update(open_gripper_sources(options["grippers"], options_path, accessory_devices))

        def receive():
            previous = -np.inf
            previous_frame_id = -1
            previous_epoch = None
            try:
                with ExitStack() as stack:
                    file = stack.enter_context((output / "mocopi.jsonl").open("w", encoding="utf-8"))
                    slam_file = (
                        stack.enter_context((output / "slam.jsonl").open("w", encoding="utf-8"))
                        if slam_receiver
                        else None
                    )
                    previous_slam = -np.inf
                    while not stop.is_set() and time.monotonic() < receive_until:
                        for sample in receiver.poll():
                            if (
                                not sample.valid
                                or not np.isfinite(sample.timestamp)
                                or sample.timestamp <= previous
                            ):
                                counts["mocopi_discarded"] += 1
                                continue
                            if any(bone not in sample.bones for bone in REQUIRED_BONES):
                                counts["mocopi_discarded"] += 1
                                continue
                            if (
                                sample.frame_id >= 0
                                and previous_frame_id >= 0
                                and sample.frame_id <= previous_frame_id
                            ):
                                raise ValueError(
                                    "mocopi frame sequence reset; start a new recording and reference"
                                )
                            epoch = getattr(sample, "stream_epoch", None)
                            if sources and previous_epoch is not None and epoch != previous_epoch:
                                raise ValueError("Mocopi skeleton changed during calibrated capture")
                            bones = {
                                str(k): validate_pose(v).tolist() for k, v in sample.bones.items() if k <= 18
                            }
                            relative_stamp = sample.timestamp - origin
                            write_json_line(
                                file,
                                {
                                    "timestamp_s": relative_stamp,
                                    "frame_id": sample.frame_id,
                                    "stream_epoch": epoch,
                                    "bones": bones,
                                },
                            )
                            previous = sample.timestamp
                            previous_frame_id = sample.frame_id
                            previous_epoch = epoch
                            counts["mocopi_frames"] += 1
                            ready.set()
                        if slam_receiver:
                            for sample in slam_receiver.poll():
                                if (
                                    sample.session != calibration.session
                                    or sample.intrinsics_id != calibration.intrinsics_id
                                ):
                                    raise ValueError("SLAM map or intrinsics changed; recalibrate")
                                if not np.isfinite(sample.timestamp) or sample.timestamp <= previous_slam:
                                    continue
                                write_json_line(
                                    slam_file,
                                    {
                                        "timestamp_s": sample.timestamp - origin,
                                        "camera_pose": validate_pose(sample.camera).tolist(),
                                        "valid": sample.valid,
                                    },
                                )
                                previous_slam = sample.timestamp
                                counts["slam_frames"] += 1
                                if sample.valid:
                                    slam_ready.set()
                                else:
                                    counts["slam_invalid"] += 1
                        stop.wait(0.003)
            except Exception as exc:
                errors.append(exc)
                ready.set()
                stop.set()

        worker = threading.Thread(target=receive, name="mocopi-capture", daemon=True)
        worker.start()
        if not fake and not keep_devices:
            print("mocopiのSENDを一度停止→再開してください。受信後に撮影を開始します。", flush=True)
        deadline = time.monotonic() + 15
        while (
            time.monotonic() < deadline and not (ready.is_set() and slam_ready.is_set()) and not stop.is_set()
        ):
            if keep_devices and manual_stop.is_set():
                raise RuntimeError("Capture stopped while waiting for Mocopi")
            stop.wait(0.01)
        if errors:
            raise RuntimeError(f"mocopi receiver failed: {errors[0]}") from errors[0]
        if not ready.is_set() or not slam_ready.is_set():
            raise RuntimeError("No mocopi/SLAM frames. Restart SEND and check tracking and UDP ports")
        if camera is None:
            from .image_stream import HeadFrameClient

            camera = HeadFrameClient(image_port)
        metadata["camera"].update(getattr(camera, "metadata", {}))
        if head_source == "slam" and hasattr(camera, "last_jpeg"):
            metadata["camera"]["frame_id_source"] = "bridge_sequence"
        else:
            metadata["camera"]["frame_id_source"] = (
                "camera_sequence" if hasattr(camera, "last_frame_id") else "recorder_sequence"
            )
        print(
            f"Recording up to {duration:g} s to {output} ({camera_role} camera + mocopi); press q to finish",
            flush=True,
        )
        start = time.monotonic()
        recording_start_s = start - origin
        usable_end_s = recording_start_s + duration - trim_end_s
        metadata["recording_start_s"] = recording_start_s
        metadata["usable_end_s"] = usable_end_s
        if sources:
            accessory_recorder = AccessoryRecorder(output, origin, stop, errors)
            metadata["accessories"] = accessory_recorder.start(sources, start)
            metadata["gripper_recorded"] = any(name.startswith("gripper_") for name in sources)
        if on_started is not None:
            on_started(origin, start)
        shape = (metadata["camera"]["height"], metadata["camera"]["width"], 3)
        with (output / "camera.jsonl").open("w", encoding="utf-8") as file:
            writer = CameraWriter(output, file, camera_role)
            try:
                with writer, nullcontext() if keep_devices else QuitKeyWatcher(manual_stop):
                    try:
                        manual_deadline = None
                        while not stop.is_set():
                            now = time.monotonic()
                            if manual_stop.is_set():
                                if manual_deadline is None:
                                    metadata["stop_method"] = "q"
                                    metadata["manual_stop_time_s"] = now - origin
                                    usable_end_s = now - origin
                                    metadata["usable_end_s"] = usable_end_s
                                    manual_deadline = now + trim_end_s
                                    print(
                                        f"q received; finishing after {trim_end_s:g} s trim buffer",
                                        flush=True,
                                    )
                                if now >= manual_deadline:
                                    break
                            elif now - start >= duration:
                                break
                            writer.record_frame(
                                camera,
                                origin=origin,
                                earliest=start,
                                directory="images",
                                shape=shape,
                                stop=stop,
                            )
                    finally:
                        if accessory_recorder:
                            accessory_recorder.stop.set()
                        finished = time.monotonic()
                        recording_end_s = finished - origin
                        receive_until = finished + tail
            finally:
                metadata["camera"]["writer"] = writer.stats()
                counts["camera_frames"] = writer.frames
        metadata.update(
            recording_end_s=recording_end_s,
            actual_recording_duration_s=recording_end_s - recording_start_s,
        )
        # Retain a brief tail so the last camera frame can pair with a later UDP frame.
        stop.wait(max(0, receive_until - time.monotonic()))
        if errors:
            raise RuntimeError(str(errors[0])) from errors[0]
        if not counts["camera_frames"] or not counts["mocopi_frames"]:
            if keep_devices and manual_stop.is_set():
                raise CaptureRejectedError("Episode ended before a camera frame and Mocopi sample were saved")
            raise RuntimeError("No camera or mocopi frames recorded")
        metadata["status"] = "complete"
    except BaseException:
        metadata["status"] = "aborted"
        raise
    finally:
        stop.set()
        if accessory_recorder:
            accessory_recorder.close()
            if errors:
                metadata["status"] = "aborted"
        try:
            accessory_devices.close()
        except Exception as exc:
            metadata["status"] = "aborted"
            errors.append(exc)
        if worker:
            worker.join(timeout=5)
            if worker.is_alive():
                metadata["status"] = "aborted"
                errors.append(RuntimeError("mocopi receiver did not stop"))
        if trim_end_s > 0:
            metadata["usable_camera_frames"] = _count_rows_until(output / "camera.jsonl", usable_end_s)
            metadata["usable_mocopi_frames"] = _count_rows_until(output / "mocopi.jsonl", usable_end_s)
            if head_source == "slam":
                metadata["usable_slam_frames"] = _count_rows_until(output / "slam.jsonl", usable_end_s)
        if receiver:
            metadata["mocopi_bad_packets"] = int(getattr(receiver, "bad_packets", 0))
            metadata["mocopi_waiting_for_skdf_packets"] = int(
                getattr(receiver, "waiting_for_skdf_packets", 0)
            )
            if not keep_devices:
                receiver.close()
        if slam_receiver:
            metadata["slam_bad_packets"] = int(getattr(slam_receiver, "invalid", 0))
            slam_receiver.close()
        if camera and not keep_devices:
            camera.close()
        metadata.update(counts)
        if metadata["status"] == "complete":
            try:
                _summarize_camera_capture(output, metadata)
            except (ValueError, OSError) as exc:
                metadata["status"] = "aborted"
                errors.append(exc)
        save_metadata()
    if errors:
        raise RuntimeError(str(errors[0]))
    return metadata
