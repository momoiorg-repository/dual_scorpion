"""Measure physical capture cadence and mode with independent preview encoding."""

import base64
import time
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier, BrokenBarrierError, Lock

import numpy as np

from ..camera import UvcCamera
from .capture import FakeCamera
from .gripper_quality import camera_measurements, camera_quality
from .session import camera_grid_start


def preview_jpeg(image):
    import cv2

    height, width = image.shape[:2]
    scale = min(320 / max(height, width), 1)
    small = cv2.resize(image, (max(1, round(width * scale)), max(1, round(height * scale))))
    ok, jpeg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 72])
    if not ok:
        raise RuntimeError("Preview JPEG encoding failed")
    return base64.b64encode(jpeg).decode()


def camera_previews(devices):
    """Take one identification image per endpoint, releasing each before opening the next."""
    from lerobot.cameras.v4l2 import resolve_camera_set

    previews = {}
    for device in devices:
        path = device["device"]
        modes = [mode for mode in device.get("modes", []) if mode["fps"]]
        config = {
            "device": path,
            "physical_id": device["physical_id"],
            "hardware_id": device["hardware_id"],
            "width": 640,
            "height": 480,
            "fps": 30,
            "fourcc": "MJPG",
        }
        if modes:
            mode = min(
                modes,
                key=lambda item: (
                    abs(item["width"] - 640) + abs(item["height"] - 480),
                    item["fourcc"] != "MJPG",
                    min(abs(fps - 30) for fps in item["fps"]),
                ),
            )
            config.update(
                width=mode["width"],
                height=mode["height"],
                fourcc=mode["fourcc"],
                fps=min(mode["fps"], key=lambda fps: abs(fps - 30)),
            )
        try:
            config = resolve_camera_set({"preview": config})["preview"]
            camera = UvcCamera(config, require_format=False)
            try:
                _, frame = camera.read()
                previews[path] = {"image": preview_jpeg(frame)}
            finally:
                camera.close()
        except Exception as exc:
            previews[path] = {"error": str(exc)}
    return previews


def run_camera_test(cameras, duration_s, dataset_fps, *, fake=False, publish=lambda _: None):
    """A test never opens robot or Mocopi connections and creates no episode files."""
    if not cameras:
        raise ValueError("Enable at least one camera")
    guard = Lock()
    latest = {}
    timelines = {}
    state = {role: {"connected": False, "status": "opening"} for role in cameras}
    images = {}
    start = 0.0

    def start_clock():
        nonlocal start
        start = time.monotonic()

    ready = Barrier(len(cameras), action=start_clock, timeout=10)

    def capture(role, config):
        camera = None
        try:
            camera = FakeCamera(config) if fake else UvcCamera(config, require_format=False)
            ready.wait()
            end = start + duration_s
            stamps, rows = [], []
            while time.monotonic() < end:
                stamp, frame = camera.read()
                if not start <= stamp <= end:
                    continue
                stamps.append(stamp)
                rows.append(camera.last_metrics.copy())
                with guard:
                    latest[role] = frame
                    if len(stamps) == 1 or len(stamps) % 10 == 0:
                        state[role] = {
                            **camera.metadata,
                            **camera_measurements(np.asarray(stamps), rows, config["fps"]),
                            "connected": True,
                            "status": "testing",
                        }
            measured = camera_measurements(np.asarray(stamps), rows, config["fps"])
            actual_fps = measured["actual_fps"] or 0
            target = max(dataset_fps, config["fps"])
            mode_matches = fake or (
                camera.metadata["actual_fourcc"] == config["fourcc"]
                and camera.metadata["actual_native_width"] == config["width"]
                and camera.metadata["actual_native_height"] == config["height"]
            )
            passes = (
                mode_matches
                and actual_fps >= 0.9 * target
                and (measured["max_interval_s"] or float("inf")) <= 1.8 / target
            )
            with guard:
                timelines[role] = np.asarray(stamps)
                state[role] = {
                    **camera.metadata,
                    **measured,
                    "connected": False,
                    "status": "released",
                    "passes": passes,
                    "capture_succeeded": True,
                    "check_bandwidth": not fake and len(cameras) > 1 and actual_fps < 0.9 * target,
                }
        except Exception as exc:
            ready.abort()
            with guard:
                error = (
                    "The selected cameras did not all open for the test"
                    if isinstance(exc, BrokenBarrierError)
                    else str(exc)
                )
                state[role] = {"connected": False, "status": "error", "error": error, "passes": False}
        finally:
            if camera is not None:
                camera.close()

    with ThreadPoolExecutor(max_workers=len(cameras), thread_name_prefix="camera-probe") as pool:
        futures = [pool.submit(capture, role, spec) for role, spec in cameras.items()]
        while True:
            with guard:
                frames = latest.copy()
                snapshot = state.copy()
            images = {role: preview_jpeg(frame) for role, frame in frames.items()}
            publish({"cameras": snapshot, "images": images, "fake": fake})
            if all(future.done() for future in futures):
                break
            time.sleep(0.25)
        for future in futures:
            future.result()
    if len(timelines) == len(cameras) and all(len(stamps) > 1 for stamps in timelines.values()):
        latest_first_frame = max(stamps[0] for stamps in timelines.values())
        end = min(stamps[-1] for stamps in timelines.values())
        primary = timelines[next(iter(cameras))]
        start_grid = camera_grid_start(primary, latest_first_frame) if latest_first_frame <= end else end
        grid = start_grid + np.arange(max(0, int((end - start_grid) * dataset_fps) + 1)) / dataset_fps
        if len(grid) >= 2:
            for role, stamps in timelines.items():
                sync = camera_quality(stamps, grid, 1 / dataset_fps)
                state[role].update({**sync, "passes": state[role]["passes"] and sync["passes"]})
        else:
            for role in state:
                state[role].update(passes=False, error="Camera captures do not share a usable interval")
    return {
        "cameras": state,
        "images": images,
        "fake": fake,
        "passes": all(item["passes"] for item in state.values()),
        "clock": "PC acquisition; exposure and USB transmission delays not measured",
    }
