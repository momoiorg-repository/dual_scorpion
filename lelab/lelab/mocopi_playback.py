"""Prepare seekable camera footage and joint poses for managed recording review."""

import hashlib
import json
import math
import tempfile
import threading
from pathlib import Path

import numpy as np

CAMERA_LABELS = {"head": "Head", "wrist_left": "Left wrist", "wrist_right": "Right wrist"}
_cache_lock = threading.Lock()


def attempt_folder(session, attempt):
    folder = (session / f"attempt-{attempt:04d}").resolve()
    if folder.parent != session.resolve():
        raise ValueError("Attempt folder is outside the recording")
    return folder


def _recording_cameras(raw, metadata):
    from telegrip.mocopi.dataset.session import _read_rows

    primary = metadata.get("camera_role", "head")
    roles = [primary, *(role for role in CAMERA_LABELS if role in metadata.get("accessories", {}))]
    cameras = {}
    for role in dict.fromkeys(roles):
        if role not in CAMERA_LABELS:
            raise ValueError("Unknown recording camera")
        stream = raw / ("camera.jsonl" if role == primary else f"{role}.jsonl")
        if stream.is_file() and stream.stat().st_size:
            rows, stamps = _read_rows(stream)
            folder = raw / ("images" if role == primary else role)
            cameras[role] = rows, stamps, folder
    if not cameras:
        raise ValueError("This take has no saved camera frames")
    return cameras


def _camera_layout(roles):
    first, *others = roles
    if len(others) == 2:
        return (
            960,
            512,
            [
                (first, 0, 0, 640, 480),
                (others[0], 640, 0, 320, 224),
                (others[1], 640, 256, 320, 224),
            ],
        )
    width = 480 if others else 640
    height = width * 3 // 4
    return (
        width * len(roles),
        height + 32,
        [(role, index * width, 0, width, height) for index, role in enumerate(roles)],
    )


def _encode_video(output, raw, cameras, times, fps):
    import av
    import cv2
    from telegrip.mocopi.dataset.session import nearest_index

    width, height, layout = _camera_layout(list(cameras))
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        staged = Path(tmp) / output.name
        with av.open(str(staged), mode="w", options={"movflags": "faststart"}) as media:
            stream = media.add_stream("libx264", rate=fps, options={"preset": "veryfast", "crf": "21"})
            stream.width, stream.height, stream.pix_fmt = width, height, "yuv420p"
            template = np.full((height, width, 3), (26, 21, 16), dtype=np.uint8)
            for role, x, y, _, _ in layout:
                cv2.putText(
                    template,
                    CAMERA_LABELS[role],
                    (x + 10, y + 21),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (244, 241, 236),
                    1,
                    cv2.LINE_AA,
                )
            last_images = {}
            for stamp in times:
                pixels = template.copy()
                for role, x, y, tile_width, tile_height in layout:
                    rows, stamps, folder = cameras[role]
                    index = nearest_index(stamps, stamp)
                    if abs(stamps[index] - stamp) > max(0.1, 2 / fps):
                        cv2.putText(
                            pixels,
                            "No frame",
                            (x + 10, y + 60),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.55,
                            (190, 182, 174),
                            1,
                            cv2.LINE_AA,
                        )
                        continue
                    if role not in last_images or last_images[role][0] != index:
                        path = (raw / rows[index]["file"]).resolve()
                        if not path.is_relative_to(folder) or not path.is_file():
                            raise ValueError(f"Missing frame for {CAMERA_LABELS[role]}")
                        image = cv2.imread(str(path))
                        if image is None:
                            raise ValueError(f"Unreadable frame for {CAMERA_LABELS[role]}")
                        factor = min(tile_width / image.shape[1], tile_height / image.shape[0])
                        size = tuple(max(1, round(length * factor)) for length in image.shape[:2][::-1])
                        last_images[role] = index, cv2.resize(image, size, interpolation=cv2.INTER_AREA)
                    image = last_images[role][1]
                    image_height, image_width = image.shape[:2]
                    left = x + (tile_width - image_width) // 2
                    top = y + 32 + (tile_height - image_height) // 2
                    pixels[top : top + image_height, left : left + image_width] = image
                media.mux(stream.encode(av.VideoFrame.from_ndarray(pixels, format="bgr24")))
            media.mux(stream.encode())
        staged.replace(output)


def _saved_plan(manager, row, folder, raw):
    from telegrip.mocopi.dataset import gripper_bundle, gripper_pipeline

    path = row.get("plan") or row.get("diagnostic_plan")
    if not path or not Path(path).is_file():
        paths = list(folder.glob("plan*/*.plan.json"))
        if not paths:
            return None
        path = max(paths, key=lambda candidate: candidate.stat().st_mtime_ns)
    selected = Path(path).resolve()
    if not selected.is_relative_to(folder):
        raise ValueError("Saved plan is outside the recorded attempt")
    plan = gripper_pipeline.load_plan(selected, manager.config)
    if plan.get("raw_mocopi_sha256") != gripper_bundle.digest(raw / "mocopi.jsonl"):
        raise ValueError("Saved plan belongs to a different recording")
    return plan


def _comparison_plan(manager, row, raw, cache, calibration_path):
    from telegrip.mocopi.dataset import gripper_bundle, gripper_pipeline

    if not (row.get("quality") or {}).get("passes") or not row.get("reference"):
        raise ValueError("Changing the calibration requires a synchronized take and its reference")
    calibration = gripper_bundle.load_calibration(calibration_path, manager.config)
    closure = calibration.get("gripper_closure") or {}
    mode = "trajectory-opt"
    if closure.get("source_calibration_id") == manager.calibration_id and manager.settings.ik_mode != "default":
        mode = manager.settings.ik_mode
    identity = gripper_bundle.signature(
        [
            calibration["calibration_id"],
            mode,
            row["start_s"],
            row["end_s"],
            manager.settings.fps,
            gripper_bundle.digest(raw / "mocopi.jsonl"),
        ]
    )
    destination = cache / f"calibration-{identity}"
    plan_path = destination / f"{mode}.plan.json"
    with _cache_lock:
        if not plan_path.is_file():
            with tempfile.TemporaryDirectory(dir=cache) as temp:
                staged = Path(temp) / "plan"
                gripper_pipeline.run(
                    manager.config,
                    raw,
                    calibration_path,
                    staged,
                    fps=manager.settings.fps,
                    gap=0.06,
                    mocopi_gap_s=manager.mocopi_gap_s,
                    reference=row["reference"],
                    start=row["start_s"],
                    end=row["end_s"],
                    obstacles=manager.obstacles,
                    mode=mode,
                    side=manager.settings.side,
                    park=manager.settings.park,
                )
                staged.rename(destination)
    return gripper_pipeline.load_plan(plan_path, manager.config)


def prepare_playback(manager, row, calibration_path=None):
    from telegrip.mocopi.dataset.capture import SCHEMA
    from telegrip.mocopi.dataset.gripper_pipeline import ROBOT_ORDER

    folder = attempt_folder(manager.directory, row["attempt"])
    raw = (folder / "raw").resolve()
    if raw.parent != folder or not (raw / "session.json").is_file():
        raise ValueError("This take has no saved camera capture")
    metadata_path = raw / "session.json"
    metadata = json.loads(metadata_path.read_text())
    if metadata.get("schema") != SCHEMA or metadata.get("status") not in ("complete", "aborted"):
        raise ValueError("Wait for this take to finish saving before replaying")
    cameras = _recording_cameras(raw, metadata)
    cache = folder / "playback"
    cache.mkdir(exist_ok=True)
    if cache.resolve().parent != folder:
        raise ValueError("Playback folder is outside the recorded attempt")
    plan = (
        _comparison_plan(manager, row, raw, cache, calibration_path)
        if calibration_path
        else _saved_plan(manager, row, folder, raw)
    )
    if plan is None:
        stamps = next(iter(cameras.values()))[1]
        start = max(stamps[0], row.get("start_s", metadata.get("recording_start_s", stamps[0])))
        end = min(stamps[-1], row.get("end_s", stamps[-1]))
        if not start <= end:
            start, end = stamps[0], stamps[-1]
        fps = manager.settings.fps
        count = int(math.floor((end - start) * fps + 1e-8)) + 1
        motion = None
    else:
        start, fps, count = plan["frames"][0]["source_time_s"], plan["fps"], len(plan["frames"])
        blocking = {reason["frame"] for reason in plan.get("blocking_reasons", [])}
        motion = {
            "mode": plan["mode"],
            "blocking_frames": sorted(blocking),
            "joints_deg": [
                [angle for side in ROBOT_ORDER for angle in frame["arms"][side]["joint_deg"]]
                for frame in plan["frames"]
            ],
        }
    key = repr(("recorded-cameras-v1", metadata_path.stat().st_mtime_ns, start, fps, count))
    identifier = hashlib.sha256(key.encode()).hexdigest()
    output = cache / f"{identifier}.mp4"
    with _cache_lock:
        if not output.is_file():
            _encode_video(output, raw, cameras, start + np.arange(count) / fps, fps)
    return {"video_id": identifier, "fps": fps, "frames": count, "motion": motion}
