"""LeLab adapter for Telegrip's shared episode recorder."""

import inspect
import json
import re
import shutil
import threading
import time
import uuid
from collections import deque
from contextlib import suppress
from pathlib import Path
from typing import Literal

import numpy as np
from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, ConfigDict, Field

from lerobot.utils.constants import HF_LEROBOT_HOME

from .camera_config import PhysicalCameraSettings
from .utils.devices import follower_lock

router = APIRouter(prefix="/mocopi-recording")
WORKSPACE = Path(__file__).resolve().parents[2]
STATE_DIR = HF_LEROBOT_HOME / "mocopi-recordings"
ACTIVE_PHASES = {
    "preparing",
    "countdown",
    "recording",
    "validating",
    "saving",
    "resetting",
    "paused",
    "converting",
}
_registry = {}
_jobs = {}
_camera_preview_active = False
_stationary_session = None
_replay_preflights = {}
_lock = threading.RLock()
source_factory = None  # Offline tests inject fake camera, Mocopi and encoder sources.
stationary_receiver_factory = None  # Offline tests inject a fake Mocopi receiver.


class GripperDevice(BaseModel):
    model_config = ConfigDict(extra="forbid")
    port: str
    motor_calibration: str
    sensor_id: str
    mount_id: str
    invert: bool | None = None


class StartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    mode: Literal["mocopi", "human-gripper", "mujoco"]
    repo_id: str
    task: str
    reference_id: str
    num_episodes: int = Field(10, ge=1, le=1000)
    episode_time_s: float = Field(30, ge=0.1, le=3600)
    trim_end_s: float = Field(0, ge=0, lt=3600)
    reset_time_s: float = Field(10, ge=0, le=600)
    countdown_s: float = Field(3, ge=0, le=600)
    reference_time_s: float = Field(40, ge=0, le=600)
    fps: int = Field(30, ge=1, le=60)
    calibration: str | None = None
    side: Literal["left", "right"] | None = None
    park: list[float] | None = None
    obstacles: str | None = None
    cube_scene: str | None = None
    ik_mode: str = "trajectory-opt"
    conversion: Literal["defer", "batch", "episode"] = "defer"
    reference_points: list[dict] = Field(default_factory=list, max_length=30)
    preview: bool = True
    raw_only: bool = False
    pivot_mode: Literal["strict", "mocopi"] = "strict"
    fake: bool = False
    resume_dataset: bool = False
    host: str = "0.0.0.0"
    port: int = Field(12351, ge=1024, le=65535)
    source_ip: str | None = None
    tracking_mode: Literal["standard", "upper_body"] = "upper_body"
    camera: PhysicalCameraSettings
    grippers: dict[Literal["left", "right"], GripperDevice] = Field(default_factory=dict)
    wrist_cameras: dict[Literal["left", "right"], PhysicalCameraSettings] = Field(default_factory=dict)


class CameraTestRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    cameras: dict[Literal["head", "wrist_left", "wrist_right"], PhysicalCameraSettings]
    seconds: int = Field(8, ge=5, le=30)
    dataset_fps: int = Field(30, ge=1, le=60)
    fake: bool = False


class CubeSetupRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    side: Literal["left", "right"]
    obstacles: str
    scene: str


class CalibrationJob(BaseModel):
    model_config = ConfigDict(extra="forbid")
    command: Literal["cad", "pivot", "calibrate", "rigidity"]
    side: Literal["left", "right"] = "left"
    closed_cad_deg: float | None = None
    view_mapping: str | None = None
    fit: str | None = None
    validation: str | None = None
    recipe: str | None = None
    measurements: dict | None = None
    measurement: str | None = None
    calibration: str | None = None
    pivot_mode: Literal["strict", "mocopi"] = "strict"
    support: Literal["edge", "plane", "vertical"] = "edge"
    max_contact_mm: float | None = Field(None, gt=0, le=100)
    max_registration_mm: float | None = Field(None, gt=0, le=150)
    max_orientation_deg: float | None = Field(None, gt=0, le=60)


class PivotSource(BaseModel):
    model_config = ConfigDict(extra="forbid")
    fit: str
    validation: str
    pivot_mode: Literal["strict", "mocopi"] = "mocopi"
    max_contact_mm: float | None = Field(None, gt=0, le=100)
    sensor_id: str | None = None
    mount_id: str | None = None
    motor_calibration: str | None = None


class StationaryCalibrationStart(BaseModel):
    model_config = ConfigDict(extra="forbid")
    calibration_mode: Literal["desk_5pt", "neutral_pose"] = "desk_5pt"
    pose_preset: Literal["forward_cam_up", "vertical_cam_forward", "vertical_cam_back"] = "forward_cam_up"
    side: Literal["left", "right"] = "right"
    sides: list[Literal["left", "right"]] | None = None
    reference_id: str
    host: str = "0.0.0.0"
    port: int = Field(12351, ge=1024, le=65535)
    source_ip: str | None = None
    tracking_mode: Literal["standard", "upper_body"] = "upper_body"
    sensor_id: str = "mocopi-wrist"
    mount_id: str = "wrist-strap"
    physical_contact_evidence: str = "Fixed finger tip aligned to measured desk marks"
    wrist_to_tcp_mm: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0], min_length=3, max_length=3)
    pivot_sources: dict[Literal["left", "right"], PivotSource] = Field(default_factory=dict)
    table_marks_base_m: dict[Literal["origin", "x_inward", "y_along"], list[float]] | None = None
    max_registration_mm: float = Field(50.0, gt=0, le=150)
    max_orientation_deg: float = Field(20.0, gt=0, le=60)
    closed_cad_deg: float | None = None
    view_mapping: str | None = None
    motor_calibration: str | None = None
    fake: bool = False


class StationarySampleRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    side: Literal["left", "right"] | None = None
    split: Literal["fit", "validation"]
    kind: Literal["position", "orientation", "neutral"]
    index: int = Field(ge=0, le=30)
    robot_point_m: list[float] | None = None
    axes: list[str] | None = None
    axis_frame: Literal["alignment", "tcp"] = "alignment"
    duration_s: float = Field(0.45, ge=0.05, le=3.0)


class StationaryFinishRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    max_registration_mm: float | None = Field(None, gt=0, le=150)
    max_orientation_deg: float | None = Field(None, gt=0, le=60)
    wrist_to_tcp_mm: list[float] | None = Field(None, min_length=3, max_length=3)


class EpisodeJob(BaseModel):
    command: Literal["compare", "replay", "cube"]
    attempt: int = Field(ge=0)
    scene: str | None = None
    include_temporal: bool = False
    modes: list[str] | None = None


class RebuildRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    repo_id: str
    attempts: list[int] = Field(min_length=1, max_length=1000)
    ik_mode: str
    overwrite: bool = False
    follower_output_repo_id: str | None = None
    mapping: str | None = None
    limits: str | None = None


class PlaybackRequest(BaseModel):
    calibration: str | None = None


class EpisodeIkCheckRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    ik_mode: str | None = None


class EpisodeEditSaveRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    keep_segments: list[list[float]] = Field(min_length=1, max_length=200)
    recheck_ik: bool = True
    ik_mode: str | None = None


class LocateHardwareSourceRequest(BaseModel):
    repo_id: str
    episode_index: int = Field(ge=0)


class FollowerExportRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    source_repo_id: str
    output_repo_id: str
    mapping: str = ""
    limits: str | None = None
    robot_id: str | None = None
    allow_partial_mapping: bool = False
    overwrite: bool = False
    conversion_mode: Literal["mapped_ik_bounded", "mapped_raw", "identity_raw"] = "mapped_ik_bounded"


class ReplayPreflight(BaseModel):
    model_config = ConfigDict(extra="forbid")
    attempt: int = Field(ge=0)
    robot_id: str = Field(pattern=r"^[\w.-]+$")
    mapping: str
    limits: str
    calibration_dir: str | None = None
    rigidity_report: str | None = None
    cube_report: str | None = None
    speed_deg_s: float = Field(gt=0, le=15)
    gripper_speed_percent_s: float = Field(gt=0, le=30)
    speed_factor: float = Field(ge=0.1, le=1)


class ReplayStart(BaseModel):
    model_config = ConfigDict(extra="forbid")
    preflight_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    confirm_robot: str
    confirm_ready: Literal[True]
    left_port: str
    right_port: str
    control_hz: int = Field(ge=10, le=60)


def _api_error(exc):
    return HTTPException(400, str(exc))


def _config(overrides=None):
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.dataset.with_camera_cad import require_model

    cfg = load_config(WORKSPACE / "config/mocopi/tracking.yaml")
    if overrides:
        cfg["mocopi"].update(overrides["mocopi"])
        cfg["camera"].update(overrides["camera"])
    cfg["recording_model_provenance"] = require_model(cfg)
    return cfg


def _path(value):
    if not value:
        raise ValueError("Select an existing file or directory")
    path = (WORKSPACE / value).resolve()
    if not any(path.is_relative_to(root.resolve()) for root in (WORKSPACE, HF_LEROBOT_HOME)):
        raise ValueError("Choose a path within the workspace or LeRobot home")
    if not path.exists():
        raise ValueError(f"Path does not exist: {path.name}")
    return str(path)


def _recording_gripper_calibration(path):
    """Select the verified closure adjustment for this calibration, if one has been recorded."""
    current = json.loads(Path(path).read_text(encoding="utf-8"))
    identity = current.get("calibration_id", "")
    if not isinstance(identity, str) or not re.fullmatch(r"[a-f0-9]{64}", identity):
        return path
    candidate = STATE_DIR / "jobs" / f"gripper-closure-{identity}" / "calibration.json"
    if candidate.is_file():
        correction = json.loads(candidate.read_text(encoding="utf-8"))
        if correction.get("gripper_closure", {}).get("source_calibration_id") != identity:
            raise ValueError("The saved gripper closure adjustment belongs to a different calibration")
        return _path(candidate)
    return path


def _device(value, kind):
    if kind == "camera" and isinstance(value, int) and 0 <= value <= 64:
        return value
    path = Path(str(value)).resolve()
    pattern = r"/dev/video\d+" if kind == "camera" else r"/dev/tty(?:ACM|USB)\d+"
    if not re.fullmatch(pattern, str(path)) or not path.is_char_device():
        raise ValueError(f"Select an available {kind} device")
    return value  # Preserve stable by-id suffixes in recording settings.


def _manager(id):
    from telegrip.mocopi.dataset.recording import EpisodeRecorder, RecordingSettings

    if not re.fullmatch(r"[a-f0-9]{32}", id):
        raise HTTPException(404, "Unknown recording")
    with _lock:
        if id not in _registry:
            root = STATE_DIR / id
            if not (root / "recording.json").is_file():
                raise HTTPException(404, "Unknown recording")
            doc = json.loads((root / "recording.json").read_text())
            _registry[id] = EpisodeRecorder(
                _config(json.loads((root / "devices.json").read_text())),
                RecordingSettings(**doc["settings"]),
                root,
                doc["dataset_root"],
                source_factory=source_factory if doc["settings"].get("fake") else None,
            )
        return _registry[id]


_OFFLINE_JOB_KINDS = frozenset(
    {"calibration-cad", "calibration-pivot", "calibration-calibrate", "calibration-rigidity"}
)


def active():
    return (
        _camera_preview_active
        or bool(_stationary_session and _stationary_session.active)
        or any(item.worker and item.worker.is_alive() for item in tuple(_registry.values()))
        or any(
            job.get("kind") == "camera-test" and job["status"] == "running" for job in tuple(_jobs.values())
        )
    )


def _busy_reasons(*, ignore_stationary: bool = False, ignore_offline_jobs: bool = False) -> list[str]:
    from . import record, replay, rollout, scorpion_mapping, teleoperate
    from .calibrate import calibration_manager

    reasons: list[str] = []
    if _camera_preview_active:
        reasons.append("camera preview")
    if not ignore_stationary and _stationary_session and _stationary_session.active:
        reasons.append("calibration capture session")
    if any(item.worker and item.worker.is_alive() for item in tuple(_registry.values())):
        reasons.append("Mocopi recording")
    running_jobs = [
        job.get("kind") or "background job"
        for job in tuple(_jobs.values())
        if job["status"] == "running"
        and (not ignore_offline_jobs or job.get("kind") not in _OFFLINE_JOB_KINDS)
    ]
    if running_jobs:
        reasons.append(f"running job ({', '.join(running_jobs)})")
    if record.recording_active:
        reasons.append("robot recording")
    if replay.replay_active:
        reasons.append("replay")
    if scorpion_mapping.mapping_active:
        reasons.append("Scorpion mapping")
    if rollout.inference_active:
        reasons.append("policy inference")
    if teleoperate.teleoperation_busy():
        reasons.append("teleoperation")
    if calibration_manager.get_status().calibration_active:
        reasons.append("motor calibration")
    return reasons


def _ensure_idle(*, allow_stationary_replace: bool = False, ignore_offline_jobs: bool = False):
    from . import tracking_studio

    reasons = _busy_reasons(
        ignore_stationary=allow_stationary_replace,
        ignore_offline_jobs=ignore_offline_jobs,
    )
    if tracking_studio.capture_hardware_busy():
        reasons.append("Tracking Studio capture")
    if reasons:
        raise ValueError(f"Stop the current recording or device session first ({', '.join(reasons)})")


@router.get("/serial-ports")
def serial_ports():
    from .utils.config import find_available_ports

    stable_paths = sorted(path for path in Path("/dev/serial/by-id").glob("*") if path.is_char_device())
    stable = [str(path) for path in stable_paths]
    by_id = {str(path.resolve()): str(path) for path in stable_paths}
    available = [
        port for port in find_available_ports() if not re.fullmatch(r"/dev/tty(?:\d*|printk|S\d+)", port)
    ]
    return {"ports": stable + available, "by_id": by_id}


def _is_editable_ik_row(settings: dict, item: dict) -> bool:
    """Return True when a rejected take passed sync and can be edited/rebuilt."""
    return bool(
        settings.get("calibration")
        and item.get("status") == "rejected"
        and (item.get("quality") or {}).get("passes")
        and item.get("reference")
        and (item.get("metrics") or {}).get("blocking_frames")
    )


@router.get("/sessions")
def sessions():
    result = []
    for path in sorted(STATE_DIR.glob("*/recording.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            row = json.loads(path.read_text())
            stat_mtime = path.stat().st_mtime
        except (OSError, ValueError):
            continue
        episodes = row.get("episodes") or []
        settings = row.get("settings") or {}
        saved = sum(item.get("status") in ("accepted", "converted") for item in episodes)
        editable = sum(
            item.get("status") in ("accepted", "converted") or _is_editable_ik_row(settings, item)
            for item in episodes
        )
        result.append(
            {
                "id": path.parent.name,
                "phase": row.get("phase"),
                "settings": settings,
                "saved_episodes": saved,
                "editable_episodes": editable,
                "attempted_episodes": len(episodes),
                "converted_episodes": sum(item.get("status") == "converted" for item in episodes),
                "rejected_episodes": sum(item.get("status") == "rejected" for item in episodes),
                "updated_at": stat_mtime,
                "dataset": row.get("dataset"),
            }
        )
    return result


@router.delete("/sessions/{id}")
def delete_session(id: str):
    if not re.fullmatch(r"[a-f0-9]{32}", id):
        raise HTTPException(404, "Unknown recording")
    root = STATE_DIR / id
    with _lock:
        manager = _registry.get(id)
        if manager and manager.worker and manager.worker.is_alive():
            raise HTTPException(409, "Stop the active recording before deleting this session")
        if any(job.get("status") == "running" for job in _jobs.values()):
            raise HTTPException(409, "Wait for running jobs to finish before deleting this session")
        if not root.exists():
            raise HTTPException(404, "Unknown recording")
        _registry.pop(id, None)
        shutil.rmtree(root)
    return {"deleted": id}


@router.get("/calibrations")
def calibrations():
    from telegrip.mocopi.dataset.gripper_calibration import nominal_gripper_inverted

    paths = [*(WORKSPACE / "outputs/mocopi").glob("*.json")]
    paths.extend(STATE_DIR.glob("jobs/*/calibration.json"))
    paths.extend((WORKSPACE / "outputs/mocopi").glob("**/calibration.json"))
    cfg = _config()
    result = []
    for path in dict.fromkeys(paths):
        try:
            # Read cheaply before checking 70 MB of model hashes for a selected calibration.
            doc = json.loads(path.read_text())
            if doc.get("status") != "validated" or not doc.get("model_provenance"):
                continue
            if doc["model_provenance"] != cfg["recording_model_provenance"]:
                continue
            result.append(
                {
                    "path": str(path),
                    "calibration_id": doc["calibration_id"],
                    "world": doc["world"],
                    "sides": list(doc["sides"]),
                    "evidence": doc["evidence"],
                    "gripper_invert_default": {
                        side: nominal_gripper_inverted(profile["gripper"])
                        for side, profile in doc["sides"].items()
                    },
                    "manual_offset": all(
                        "wrist_to_tcp_in_tcp_m" in (profile.get("pivot") or {})
                        for profile in doc["sides"].values()
                    ),
                    "gripper_closure_for": (doc.get("gripper_closure") or {}).get("source_calibration_id"),
                    "working_closed_counts": {
                        side: profile["gripper"]["working_closed_count"]
                        for side, profile in doc["sides"].items()
                        if "working_closed_count" in profile["gripper"]
                    },
                }
            )
        except (OSError, ValueError, KeyError):
            continue
    return result


@router.get("/calibration")
def calibration(path: str):
    from telegrip.mocopi.dataset.gripper_bundle import load_calibration

    try:
        doc = load_calibration(_path(path), _config())
        if not doc.get("model_provenance"):
            raise ValueError("Select a With Camera calibration")
        return doc
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc


def _camera_devices(*, include_unavailable=False):
    from lerobot.cameras.v4l2 import list_cameras

    devices = list_cameras(include_unavailable=include_unavailable)
    for device in devices:
        # Matching USB cameras may publish the same serial number and fight over a by-id link.
        device["device"] = next(
            (path for path in device["aliases"] if path.startswith("/dev/v4l/by-path/")), device["device"]
        )
    return devices


@router.get("/cameras/devices")
def camera_devices():
    from telegrip.mocopi.config import load_config

    cfg = load_config(WORKSPACE / "config/mocopi/tracking.yaml")
    return {
        "devices": _camera_devices(include_unavailable=True),
        "defaults": {
            "head": cfg["camera"],
            **{f"wrist_{side}": spec for side, spec in cfg.get("wrist_cameras", {}).items()},
        },
    }


@router.post("/cameras/previews")
def preview_cameras():
    from telegrip.mocopi.dataset.camera_probe import camera_previews

    global _camera_preview_active
    try:
        with follower_lock, _lock:
            _ensure_idle()
            _camera_preview_active = True
    except ValueError as exc:
        raise _api_error(exc) from exc
    try:
        devices = _camera_devices()
        return {"devices": devices, "previews": camera_previews(devices)}
    finally:
        with _lock:
            _camera_preview_active = False


@router.post("/cameras/test")
def camera_test(request: CameraTestRequest):
    from telegrip.mocopi.dataset.camera_probe import run_camera_test

    from lerobot.cameras.v4l2 import resolve_camera_set

    def run(root):
        def publish(data):
            _jobs[root.name] = {"status": "running", "kind": "camera-test", "preview": data}

        return run_camera_test(
            cameras, request.seconds, request.dataset_fps, fake=request.fake, publish=publish
        )

    try:
        with follower_lock, _lock:
            _ensure_idle()
            cameras = resolve_camera_set(request.model_dump()["cameras"], fake=request.fake)
            return _job(run, kind="camera-test")
    except (OSError, ValueError) as exc:
        raise _api_error(exc) from exc


@router.post("/start")
def start(request: StartRequest):
    from telegrip.mocopi.dataset.recording import EpisodeRecorder, RecordingSettings

    if request.fake and request.mode == "human-gripper" and source_factory is None:
        raise HTTPException(400, "HumanGripper Fake uses the offline test sources")
    try:
        with follower_lock, _lock:
            _ensure_idle()
            id = uuid.uuid4().hex
            root = STATE_DIR / id
            model = request.model_dump()
            cam = model.pop("camera")
            grippers, wrist_cameras = model.pop("grippers"), model.pop("wrist_cameras")
            if request.mode == "mujoco":
                model.update(reference_id="virtual", fake=False)
                wrist_cameras = {}
            else:
                from telegrip.mocopi.camera import recording_camera_specs

                selected = recording_camera_specs(cam, wrist_cameras, fake=request.fake)
                cam = selected.pop("head", cam)
                wrist_cameras = {role.removeprefix("wrist_"): spec for role, spec in selected.items()}
            options = {
                "mocopi": {key: model.pop(key) for key in ("host", "port", "source_ip", "tracking_mode")},
                "camera": cam,
            }
            for values in grippers.values():
                values["port"] = _device(values["port"], "serial")
                values["motor_calibration"] = _path(values["motor_calibration"])
            root.mkdir(parents=True, exist_ok=False)
            accessory_path = root / "devices-accessory.json"
            if grippers or wrist_cameras:
                accessory_path.write_text(json.dumps({"grippers": grippers, "wrist_cameras": wrist_cameras}))
            if model["calibration"]:
                model["calibration"] = _path(model["calibration"])
                if request.mode == "human-gripper":
                    model["calibration"] = _recording_gripper_calibration(model["calibration"])
            if model["obstacles"]:
                model["obstacles"] = _path(model["obstacles"])
            if model["cube_scene"]:
                model["cube_scene"] = _path(model["cube_scene"])
            settings = RecordingSettings(
                **model, accessories=str(accessory_path) if accessory_path.exists() else None
            )
            dataset_root = HF_LEROBOT_HOME / settings.repo_id
            if not dataset_root.resolve().is_relative_to(HF_LEROBOT_HOME.resolve()):
                raise ValueError("Dataset output escapes LeRobot home")
            if dataset_root.exists() and not settings.resume_dataset and not settings.raw_only:
                raise ValueError("Dataset already exists. Select Resume Dataset or another Repo ID.")
            (root / "devices.json").write_text(json.dumps(options))
            manager = EpisodeRecorder(
                _config(options),
                settings,
                root,
                dataset_root,
                source_factory=source_factory if settings.fake else None,
            )
            _registry[id] = manager
            manager.start()
        return {"id": id, **manager.status()}
    except (ValueError, OSError, KeyError, TypeError) as exc:
        raise _api_error(exc) from exc


@router.post("/cube-setup/check")
def check_cube_setup(request: CubeSetupRequest):
    from telegrip.mocopi.dataset.cube_trial import load_scene
    from telegrip.mocopi.obstacles import load_obstacles

    try:
        scene = load_scene((request.side,), load_obstacles(_path(request.obstacles)), _path(request.scene))
        return {key: scene[key] for key in ("table_name", "table_top_m", "cube_start_xy_m", "cube_goal_xy_m")}
    except (ValueError, OSError, TypeError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/target/set")
def simulation_target(id: str, joints: list[float]):
    try:
        _manager(id).simulation_target(joints)
        return {"ok": True}
    except ValueError as exc:
        raise _api_error(exc) from exc


@router.get("/sessions/{id}")
def status(id: str):
    try:
        return {"id": id, **_manager(id).status()}
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/{action}")
def control(
    id: str,
    action: Literal["next", "rerecord", "pause", "resume", "stop", "mark", "restart", "export", "retry-ik"],
):
    try:
        item = _manager(id)
        if action in ("restart", "export", "retry-ik"):
            with follower_lock, _lock:
                _ensure_idle()
                item.start(export_only=action != "restart", retry_ik=action == "retry-ik")
        else:
            item.control(action)
        return {"id": id, **item.status()}
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc


def _job(callback, *, kind=None, launch=None):
    id = uuid.uuid4().hex
    root = STATE_DIR / "jobs" / id
    root.mkdir(parents=True)
    _jobs[id] = {"status": "running", "kind": kind}

    def run():
        try:
            final = {"status": "completed", "result": callback(root), "kind": kind}
        except Exception as exc:
            final = {"status": "failed", "error": str(exc), "kind": kind}
        try:
            encoded = json.dumps(final, allow_nan=False)
        except (TypeError, ValueError) as exc:
            final = {"status": "failed", "error": f"Invalid job result: {exc}"}
            encoded = json.dumps(final)
        try:
            (root / "result.json").write_text(encoded)
        except OSError as exc:
            final = {"status": "failed", "error": f"Could not save job result: {exc}", "kind": kind}
        _jobs[id] = final

    try:
        if launch:
            launch(run)
        else:
            threading.Thread(target=run, daemon=True).start()
    except RuntimeError:
        _jobs.pop(id)
        raise
    return {"id": id, "status": "running"}


@router.get("/jobs/{id}")
def job(id: str):
    if not re.fullmatch(r"[a-f0-9]{32}", id):
        raise HTTPException(404, "Unknown job")
    path = STATE_DIR / "jobs" / id / "result.json"
    result = _jobs.get(id)
    if result is None and path.is_file():
        result = json.loads(path.read_text())
    if result is None:
        raise HTTPException(404, "Unknown job")
    return result


def _replay_inputs(manager, settings):
    from telegrip.mocopi.dataset import gripper_bundle, gripper_pipeline

    status = manager.status()
    rows = status["episodes"]
    if settings.attempt >= len(rows):
        raise ValueError("Unknown replay attempt")
    row = rows[settings.attempt]
    if (
        manager.settings.mode != "human-gripper"
        or not status["dataset"]
        or row["status"] != "converted"
        or not row.get("plan")
    ):
        raise ValueError("Replay requires a finalized HumanGripper Dataset episode and its saved plan")
    calibration = gripper_bundle.load_calibration(manager.settings.calibration, manager.config)
    plan = gripper_pipeline.load_plan(row["plan"], manager.config)
    if calibration.get("evidence") != "real" or plan.get("evidence") != "real":
        raise ValueError("Hardware replay requires recorded real evidence")
    if len(plan.get("active_sides", [])) == 1 and not settings.cube_report:
        raise ValueError("Select the passing MuJoCo Cube report for this single-arm plan")
    paths = {
        key: _path(value) if value else None
        for key, value in settings.model_dump().items()
        if key in ("mapping", "limits", "calibration_dir", "rigidity_report", "cube_report")
    }
    return plan, calibration, paths


def _prepare_replay(manager, settings, plan, calibration, paths):
    from telegrip.mocopi.dataset.gripper_hardware import prepare

    return prepare(
        manager.config,
        plan,
        calibration,
        manager.dataset_root,
        paths["mapping"],
        settings.robot_id,
        paths["calibration_dir"],
        paths["limits"],
        speed_deg_s=settings.speed_deg_s,
        gripper_speed_s=settings.gripper_speed_percent_s,
        cube_report=paths["cube_report"],
        rigidity_report=paths["rigidity_report"],
        speed_factor=settings.speed_factor,
    )


@router.post("/sessions/{id}/hardware/preflight")
def hardware_preflight(id: str, body: ReplayPreflight):
    from telegrip.mocopi.dataset.gripper_bundle import write_new_json

    def run(root):
        plan, calibration, paths = _replay_inputs(manager, body)
        report = _prepare_replay(manager, body, plan, calibration, paths)
        write_new_json(root / "preflight.json", report)
        if report["status"] == "offline_checks_passed":
            with _lock:
                _replay_preflights[root.name] = (id, body, report)
        return {
            "replay_status": report["status"],
            "issues": report.get("issues", []),
            "robot_id": body.robot_id,
            "speed_factor": body.speed_factor,
            "files": ["preflight.json"],
        }

    try:
        with follower_lock, _lock:
            _ensure_idle()
            manager = _manager(id)
            return _job(run, kind="hardware-preflight")
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/hardware/start")
def hardware_start(id: str, body: ReplayStart):
    from telegrip.mocopi.dataset import gripper_hardware
    from telegrip.mocopi.dataset.gripper_bundle import write_new_json

    from . import replay

    def run(root):
        plan, calibration, paths = _replay_inputs(manager, settings)
        report = _prepare_replay(manager, settings, plan, calibration, paths)
        if report != reviewed:
            raise ValueError("Replay inputs changed. Run the offline check again.")
        result = gripper_hardware.execute(
            manager.config,
            plan,
            report,
            STATE_DIR / "jobs" / body.preflight_id / "preflight.json",
            paths["mapping"],
            paths["limits"],
            settings.robot_id,
            paths["calibration_dir"],
            left,
            right,
            speed_factor=settings.speed_factor,
            control_hz=body.control_hz,
            cancelled=replay.replay_stop_requested,
        )
        write_new_json(root / "hardware-replay.json", result)
        return {
            "replay_status": result["status"],
            "reason": result.get("reason"),
            "commands_sent": result.get("commands_sent", 0),
            "files": ["hardware-replay.json"],
        }

    try:
        with follower_lock, _lock:
            _ensure_idle()
            approval = _replay_preflights.get(body.preflight_id)
            if not approval or approval[0] != id or body.confirm_robot != approval[1].robot_id:
                raise ValueError("Run a passing offline check and enter the exact robot ID")
            _, settings, reviewed = approval
            manager = _manager(id)
            # Resolve once before approving motion so a retargeted by-id link can't swap buses.
            left = str(Path(_device(body.left_port, "serial")).resolve())
            right = str(Path(_device(body.right_port, "serial")).resolve())
            if left == right:
                raise ValueError("Select separate left and right follower ports")
            result = _job(run, kind="hardware-replay", launch=replay.start_prepared_replay)
            _replay_preflights.pop(body.preflight_id)
            return result
    except (ValueError, RuntimeError, OSError) as exc:
        raise _api_error(exc) from exc


@router.post("/jobs/{id}/stop-replay")
def stop_hardware_replay(id: str):
    from . import replay

    with follower_lock, _lock:
        active_job = _jobs.get(id)
        if not active_job or active_job.get("kind") != "hardware-replay" or active_job["status"] != "running":
            raise HTTPException(409, "No matching hardware replay is running")
        return replay.handle_stop_replay()


@router.get("/jobs/{id}/files/{name:path}")
def artifact(id: str, name: str):
    if not re.fullmatch(r"[a-f0-9]{32}", id):
        raise HTTPException(404, "Unknown job")
    root = (STATE_DIR / "jobs" / id).resolve()
    file = (root / name).resolve()
    if (
        not file.is_relative_to(root)
        or file.suffix not in (".rrd", ".png", ".json", ".csv", ".svg")
        or not file.is_file()
    ):
        raise HTTPException(404, "Unknown artifact")
    return FileResponse(file)


@router.post("/sessions/{id}/attempt/{attempt}/exclude")
def exclude_attempt(id: str, attempt: int):
    if attempt < 0:
        raise HTTPException(400, "Attempt must be nonnegative")
    item = _manager(id)
    try:
        item.exclude(attempt)
    except ValueError as exc:
        raise _api_error(exc) from exc
    return {"id": id, **item.status()}


@router.post("/sessions/{id}/attempt/{attempt}/playback")
def prepare_take_playback(id: str, attempt: int, request: PlaybackRequest):
    from .mocopi_playback import prepare_playback

    manager = _manager(id)
    status = manager.status()
    rows = status["episodes"]
    if not 0 <= attempt < len(rows):
        raise HTTPException(404, "Unknown attempt")
    row = rows[attempt]
    if row["status"] in ("recording", "validating", "saving") or (
        status.get("current_phase") == "converting"
        and (row["status"] == "accepted" or row.get("can_retry_ik"))
    ):
        raise HTTPException(409, "Wait for this take to finish saving")
    try:
        return prepare_playback(manager, row, _path(request.calibration) if request.calibration else None)
    except (ValueError, OSError, KeyError) as exc:
        raise _api_error(exc) from exc


@router.get("/sessions/{id}/attempt/{attempt}/playback/{video_id}.mp4")
def take_playback_video(id: str, attempt: int, video_id: str):
    from .mocopi_playback import attempt_folder

    if attempt < 0 or not re.fullmatch(r"[a-f0-9]{32}", id) or not re.fullmatch(r"[a-f0-9]{64}", video_id):
        raise HTTPException(404, "Unknown playback video")
    session = (STATE_DIR / id).resolve()
    if session.parent != STATE_DIR.resolve():
        raise HTTPException(404, "Unknown playback video")
    try:
        folder = attempt_folder(session, attempt)
    except ValueError as exc:
        raise HTTPException(404, "Unknown playback video") from exc
    path = (folder / "playback" / f"{video_id}.mp4").resolve()
    if not path.is_relative_to(folder) or not path.is_file():
        raise HTTPException(404, "Unknown playback video")
    return FileResponse(path, media_type="video/mp4")


@router.post("/datasets/locate-hardware-source")
def locate_hardware_source(body: LocateHardwareSourceRequest):
    """Locate the managed HumanGripper session/attempt that produced a dataset episode."""
    from . import episode_media

    try:
        dataset_dir = episode_media.resolve_dataset_dir(body.repo_id)
    except Exception:
        return {"found": False}
    manifest_path = dataset_dir / "meta" / "human_gripper_dataset.json"
    if not manifest_path.is_file():
        return {"found": False}
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        episodes = manifest.get("episodes") or [manifest]
        target = next((ep for ep in episodes if ep.get("episode_index") == body.episode_index), None)
        if target is None and 0 <= body.episode_index < len(episodes):
            target = episodes[body.episode_index]
        target_sha = (target or {}).get("raw_mocopi_sha256")
        if not target_sha:
            return {"found": False}
        from telegrip.mocopi.dataset import gripper_bundle

        for rec_path in sorted(STATE_DIR.glob("*/recording.json"), key=lambda p: p.stat().st_mtime, reverse=True):
            doc = json.loads(rec_path.read_text(encoding="utf-8"))
            if (doc.get("settings") or {}).get("fake"):
                continue
            for row in doc.get("episodes", []):
                if row.get("status") != "converted" or not row.get("plan") or not row.get("raw"):
                    continue
                moc_path = Path(row["raw"]) / "mocopi.jsonl"
                if moc_path.is_file() and gripper_bundle.digest(moc_path) == target_sha:
                    return {"found": True, "session_id": rec_path.parent.name, "attempt": int(row["attempt"])}
    except (OSError, ValueError, KeyError):
        return {"found": False}
    return {"found": False}


def _resolve_mapping_file(value: str) -> str:
    from . import scorpion_view

    raw = (value or "").strip()
    if not raw:
        raise ValueError("Mapping YAML を選択してください")
    candidate = (scorpion_view.SCORPION_MAPPING_DIR / Path(raw).name).resolve()
    if Path(raw).name == raw and candidate.is_file():
        return str(candidate)
    return _path(raw)


@router.get("/follower-export/options")
def get_follower_export_options():
    """List verified Scorpion mapping files, optional limits YAMLs, and exportable kinematic datasets."""
    import yaml

    from . import scorpion_view

    mappings = []
    for name in scorpion_view.list_view_mappings():
        path = scorpion_view.SCORPION_MAPPING_DIR / name
        doc: dict = {}
        try:
            loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                doc = loaded
        except Exception:
            doc = {}
        mappings.append(
            {
                "name": name,
                "path": str(path),
                "robot_id": doc.get("robot_id"),
                "verified": bool(doc.get("verified")),
                "verification_status": doc.get("verification_status"),
            }
        )

    limits_files = []
    config_root = WORKSPACE / "config" / "mocopi"
    if config_root.is_dir():
        for p in sorted(config_root.glob("*.y*ml")):
            if "example" in p.name or "tracking" in p.name or "agent" in p.name:
                continue
            try:
                loaded = yaml.safe_load(p.read_text(encoding="utf-8"))
                if isinstance(loaded, dict) and isinstance(loaded.get("sides"), dict) and any(
                    isinstance(side_doc, dict) and "cad_deg_to_follower_percent" in side_doc
                    for side_doc in loaded["sides"].values()
                ):
                    limits_files.append({"name": p.name, "path": str(p)})
            except Exception:
                continue

    kinematic_datasets = []
    base = HF_LEROBOT_HOME.resolve()
    if base.is_dir():
        for manifest_path in sorted(base.glob("*/*/meta/human_gripper_dataset.json"), key=lambda p: p.stat().st_mtime, reverse=True):
            ds_root = manifest_path.parent.parent
            try:
                repo_id = ds_root.relative_to(base).as_posix()
                info = json.loads((ds_root / "meta" / "info.json").read_text(encoding="utf-8"))
                kinematic_datasets.append(
                    {
                        "repo_id": repo_id,
                        "total_episodes": info.get("total_episodes"),
                        "fps": info.get("fps"),
                    }
                )
            except Exception:
                continue

    return {"mappings": mappings, "limits": limits_files, "kinematic_datasets": kinematic_datasets}


def _atomic_swap_dataset_dir(staged_out: Path, output_root: Path) -> None:
    """Replace output_root cleanly once staged_out has completed without half-written state."""
    if not output_root.exists():
        staged_out.rename(output_root)
        return
    backup = output_root.with_name(f".{output_root.name}.bak-{time.time_ns()}")
    output_root.rename(backup)
    try:
        staged_out.rename(output_root)
    except BaseException:
        if backup.exists() and not output_root.exists():
            backup.rename(output_root)
        raise
    shutil.rmtree(backup, ignore_errors=True)


def _prepare_follower_export_params(
    output_repo_id: str,
    mapping: str,
    limits: str | None,
    *,
    overwrite: bool,
    conversion_mode: str = "mapped_ik_bounded",
) -> tuple[str, Path, str | None, str | None, str | None]:
    out_repo = output_repo_id.strip().strip("/")
    if not out_repo or "\\" in out_repo or ".." in out_repo.split("/"):
        raise ValueError("出力先 Repo ID は 'namespace/name' の形式で指定してください")
    output_root = (HF_LEROBOT_HOME / out_repo).resolve()
    if not output_root.is_relative_to(HF_LEROBOT_HOME.resolve()):
        raise ValueError("出力先が LeRobot データセット領域外です")
    if output_root.exists():
        if not overwrite:
            raise ValueError(f"出力先 {out_repo} は既に存在します（別名にするか上書きを許可してください）")
        if not (output_root / "meta" / "dual_scorpion_follower_export.json").is_file():
            raise ValueError(f"既存データセット {out_repo} は手動または別形式のため上書きできません")
    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION

    mapping_file = _resolve_mapping_file(mapping) if (mapping.strip() or conversion_mode != "identity_raw") else None
    limits_file = _path(limits) if (limits and limits.strip()) else None
    cal_dir = HF_LEROBOT_CALIBRATION / "robots" / "dual_scorpion_follower"
    return out_repo, output_root, mapping_file, limits_file, (str(cal_dir) if cal_dir.is_dir() else None)


def _execute_follower_export(
    source_dir: Path,
    out_repo: str,
    output_root: Path,
    mapping_file: str | None,
    limits_file: str | None,
    cal_dir: str | None,
    *,
    overwrite: bool,
    robot_id: str | None = None,
    allow_partial_mapping: bool = False,
    conversion_mode: str = "mapped_ik_bounded",
) -> dict:
    from telegrip.mocopi.dataset.hardware_dataset import export_human_gripper_follower_dataset

    staged_out = output_root
    temp_out = None
    if output_root.exists() and overwrite:
        temp_out = output_root.with_name(f".{output_root.name}.tmp-{time.time_ns()}")
        staged_out = temp_out
    try:
        manifest = export_human_gripper_follower_dataset(
            source_dir,
            mapping_file,
            staged_out,
            out_repo,
            limits_path=limits_file,
            calibration_dir=cal_dir,
            robot_id=robot_id,
            allow_partial_mapping=allow_partial_mapping,
            conversion_mode=conversion_mode,
        )
        if temp_out is not None:
            _atomic_swap_dataset_dir(temp_out, output_root)
    except BaseException:
        if temp_out is not None and temp_out.exists():
            shutil.rmtree(temp_out, ignore_errors=True)
        raise
    return {
        "kind": "follower-export",
        "exported_repo_id": manifest["repo_id"],
        "robot_type": manifest["robot_type"],
        "conversion_mode": manifest.get("conversion_mode", conversion_mode),
        "episodes": len(manifest["episodes"]),
        "cameras": manifest["cameras"],
        "initial_pose": manifest["initial_pose"],
        "hardware_limits_verified": bool(manifest.get("hardware_limits_verified")),
        "re_solved_episodes": manifest.get("re_solved_episodes", []),
        "clamped_values_count": int(manifest.get("clamped_values_count", 0)),
        "warnings": manifest.get("warnings", []),
        "files": [],
    }


@router.post("/datasets/export-follower")
def export_dataset_for_follower(body: FollowerExportRequest):
    """Export a converted HumanGripper (CAD deg) dataset into dual_scorpion_follower motor units for ACT."""
    from . import episode_media

    try:
        source_dir = episode_media.resolve_dataset_dir(body.source_repo_id)
        out_repo, output_root, mapping_file, limits_file, cal_dir = _prepare_follower_export_params(
            body.output_repo_id,
            body.mapping,
            body.limits,
            overwrite=body.overwrite,
            conversion_mode=body.conversion_mode,
        )
        return _job(
            lambda _root: _execute_follower_export(
                source_dir,
                out_repo,
                output_root,
                mapping_file,
                limits_file,
                cal_dir,
                overwrite=body.overwrite,
                robot_id=body.robot_id,
                allow_partial_mapping=body.allow_partial_mapping,
                conversion_mode=body.conversion_mode,
            ),
            kind="follower-export",
        )
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc


@router.get("/sessions/{id}/attempt/{attempt}/editor")
def get_attempt_editor(id: str, attempt: int):
    from .mocopi_editor import get_editor_state

    if attempt < 0:
        raise HTTPException(400, "Attempt must be nonnegative")
    try:
        return get_editor_state(_manager(id), attempt)
    except (ValueError, OSError, KeyError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/attempt/{attempt}/editor/check-ik")
def check_attempt_ik(id: str, attempt: int, body: EpisodeIkCheckRequest):
    from .mocopi_editor import check_take_ik

    if attempt < 0:
        raise HTTPException(400, "Attempt must be nonnegative")
    if active():
        raise HTTPException(409, "録画完了後に IK チェックを実行してください")
    try:
        return check_take_ik(_manager(id), attempt, ik_mode=body.ik_mode)
    except (ValueError, OSError, KeyError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/attempt/{attempt}/editor/save")
def save_attempt_editor(id: str, attempt: int, body: EpisodeEditSaveRequest):
    from .mocopi_editor import edit_attempt

    if attempt < 0:
        raise HTTPException(400, "Attempt must be nonnegative")
    if active():
        raise HTTPException(409, "録画完了後にエピソード編集を保存してください")
    try:
        return edit_attempt(
            _manager(id),
            attempt,
            body.keep_segments,
            recheck_ik=body.recheck_ik,
            ik_mode=body.ik_mode,
        )
    except (ValueError, OSError, KeyError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/attempt/{attempt}/editor/reset")
def reset_attempt_editor(id: str, attempt: int):
    from .mocopi_editor import reset_attempt_edits

    if attempt < 0:
        raise HTTPException(400, "Attempt must be nonnegative")
    if active():
        raise HTTPException(409, "録画完了後に元データへ戻してください")
    try:
        return reset_attempt_edits(_manager(id), attempt)
    except (ValueError, OSError, KeyError) as exc:
        raise _api_error(exc) from exc


@router.post("/sessions/{id}/rebuild/dataset")
def rebuild_dataset(id: str, body: RebuildRequest):
    from telegrip.mocopi.dataset import episode_batch, gripper_pipeline

    manager = _manager(id)
    if active() or not manager.calibration:
        raise HTTPException(409, "Finish capture and select a HumanGripper recording")
    if not re.fullmatch(
        r"[A-Za-z0-9][A-Za-z0-9_.-]*/[A-Za-z0-9][A-Za-z0-9_.-]*", body.repo_id
    ) or body.ik_mode not in gripper_pipeline.SUPPORTED_IK_MODES:
        raise HTTPException(400, "Enter a new namespace/dataset Repo ID and select a valid IK mode")
    output = (HF_LEROBOT_HOME / body.repo_id).resolve()
    if not output.is_relative_to(HF_LEROBOT_HOME.resolve()):
        raise HTTPException(409, "Choose a new local Repo ID")
    if output.exists():
        if not body.overwrite:
            raise HTTPException(409, "Choose a new local Repo ID")
        if not (output / "meta" / "human_gripper_dataset.json").is_file():
            raise HTTPException(409, "Existing dataset cannot be safely overwritten")
    follower_params = None
    if body.follower_output_repo_id is not None:
        if not body.mapping:
            raise HTTPException(400, "Select a Mapping YAML for Follower ACT export")
        try:
            follower_params = _prepare_follower_export_params(
                body.follower_output_repo_id,
                body.mapping,
                body.limits,
                overwrite=body.overwrite,
            )
        except (ValueError, OSError) as exc:
            raise _api_error(exc) from exc
    rows = {
        item["attempt"]: item
        for item in manager.status()["episodes"]
        if item["status"] in ("converted", "accepted") or item.get("can_retry_ik")
    }
    selected = sorted(set(body.attempts))
    if any(attempt not in rows for attempt in selected):
        raise HTTPException(400, "Select accepted or converted HumanGripper takes")
    try:
        calibration_path = _recording_gripper_calibration(manager.settings.calibration)
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc

    def run(root):
        from telegrip.mocopi.ik_temporal import cad_joint_limits_from_mapping

        joint_limits_by_side = None
        if follower_params is not None:
            joint_limits_by_side = cad_joint_limits_from_mapping(
                follower_params[2], calibration_dir=follower_params[4], margin_deg=1.5
            )
        else:
            from lerobot.utils.constants import HF_LEROBOT_CALIBRATION
            from . import scorpion_view

            mappings = scorpion_view.list_view_mappings()
            if len(mappings) == 1:
                cal_dir = HF_LEROBOT_CALIBRATION / "robots" / "dual_scorpion_follower"
                joint_limits_by_side = cad_joint_limits_from_mapping(
                    scorpion_view.SCORPION_MAPPING_DIR / mappings[0],
                    calibration_dir=(str(cal_dir) if cal_dir.is_dir() else None),
                    margin_deg=1.5,
                )
        entries = []
        for attempt in selected:
            row = manager._make_plan(
                rows[attempt],
                mode=body.ik_mode,
                destination=root / f"take-{attempt}",
                calibration_path=calibration_path,
                **({"joint_limits_by_side": joint_limits_by_side} if joint_limits_by_side is not None else {}),
            )
            entries.append({**row, "calibration": calibration_path})
        staged = output.with_name(f".{output.name}.tmp-{time.time_ns()}") if output.exists() and body.overwrite else output
        try:
            result = episode_batch.build(manager.config, entries, staged, body.repo_id)
            if staged != output:
                _atomic_swap_dataset_dir(staged, output)
        except BaseException:
            if staged != output and staged.exists():
                shutil.rmtree(staged, ignore_errors=True)
            raise
        result.pop("indices", None)
        result["ik_mode"] = body.ik_mode
        if follower_params is not None:
            out_repo, out_root, mapping_file, limits_file, cal_dir = follower_params
            result["follower_export"] = _execute_follower_export(
                output,
                out_repo,
                out_root,
                mapping_file,
                limits_file,
                cal_dir,
                overwrite=body.overwrite,
            )
        return result

    return _job(run, kind="rebuild-dataset")


@router.post("/sessions/{id}/verify/dataset")
def verify_recorded_dataset(id: str):
    from telegrip.mocopi.dataset.verify import verify_dataset

    item = _manager(id)
    status = item.status()
    if status["recording_active"] or not status["dataset"]:
        raise HTTPException(409, "Wait for a finalized dataset")
    return _job(lambda _: verify_dataset(item.dataset_root, config=item.config))


def _write_table_recipe(root, body, max_contact_m):
    from telegrip.mocopi.dataset import gripper_bundle as bundle, table_calibration as table, table_wizard
    from telegrip.mocopi.dataset.session import Session

    data = body.measurements
    pivot_fit, pivot_validation = _path(body.fit), _path(body.validation)
    fit, validation = _path(data["pose_fit"]), _path(data["pose_validation"])
    source = Session(pivot_fit)
    registration, orientation = {}, {}
    for label, raw in (("fit", fit), ("validation", validation)):
        registration[label] = [
            {"side": body.side, "session": raw, "timestamp_s": stamp, "robot_point_m": xyz}
            for stamp, *xyz in data["position_" + label]
        ]
        orientation[label] = [
            {"session": raw, "timestamp_s": float(stamp), "alignment_axes_along_table_xz": axes}
            for stamp, *axes in data["orientation_" + label]
        ]
    if body.closed_cad_deg is None:
        gripper = {
            "encoder_endpoints": {
                "motor_calibration": _path(data["motor_calibration"])
                if data.get("motor_calibration")
                else None,
                "view_mapping": _path(body.view_mapping) if body.view_mapping else None,
            }
        }
    else:
        gripper = {
            "gripper": table_wizard.angle_recipe(
                data["gripper_fit"],
                data["gripper_validation"],
                _path(data["motor_calibration"]),
                data["gripper_basis"],
                data["gripper_limits"],
                data["gripper_max_deg"],
            ),
            "robot_closed_cad_deg": body.closed_cad_deg,
            "human_closed_count": data["human_closed_count"],
        }
    recipe = {
        "method": table.METHOD,
        "world": bundle.world_context(source),
        "evidence": source.meta["source"],
        "pivot_mode": body.pivot_mode,
        "max_contact_m": max_contact_m,
        **(
            {"max_registration_m": body.max_registration_mm / 1000}
            if body.max_registration_mm is not None
            else {}
        ),
        **(
            {"max_orientation_deg": body.max_orientation_deg}
            if body.max_orientation_deg is not None
            else {}
        ),
        "observation_session": fit,
        "table_marks_base_m": data["table_marks_base_m"],
        "registration": registration,
        "sides": {
            body.side: {
                "sensor_id": data["sensor_id"],
                "mount_id": data["mount_id"],
                "physical_contact_evidence": data["physical_contact_evidence"],
                "pivot_fit": pivot_fit,
                "pivot_validation": pivot_validation,
                "orientation": orientation,
                **gripper,
                "support": "edge",
            }
        },
    }
    if any(
        not isinstance(data[key], str) or not data[key].strip()
        for key in ("sensor_id", "mount_id", "physical_contact_evidence")
    ):
        raise ValueError("Enter the sensor and mount IDs and observed contact evidence")
    path = root / "table-recipe.json"
    bundle.write_new_json(path, recipe)
    return path


@router.post("/calibration-jobs")
def calibration_job(body: CalibrationJob):
    if active():
        raise HTTPException(409, "Finish the recording before running calibration")
    from telegrip.mocopi.dataset import gripper_bundle as bundle, gripper_quality, table_wizard
    from telegrip.mocopi.dataset.gripper_calibration import MOCOPI_PIVOT_CONTACT_M, TABLE_PIVOT_CONTACT_M

    default_contact_m = (
        MOCOPI_PIVOT_CONTACT_M if body.pivot_mode == "mocopi" else TABLE_PIVOT_CONTACT_M
    )
    max_contact_m = default_contact_m if body.max_contact_mm is None else body.max_contact_mm / 1000

    def run(root):
        cfg = _config()
        if body.command == "cad":
            return table_wizard.cad_guide(
                cfg,
                root / "cad",
                side=body.side,
                closed=body.closed_cad_deg,
                support=body.support,
                view_mapping=_path(body.view_mapping) if body.view_mapping else None,
            )
        if body.command == "pivot":
            fit_path, val_path = _path(body.fit), _path(body.validation)
            result = table_wizard.pivot_preview(
                cfg,
                fit_path,
                val_path,
                body.side,
                max_contact_m,
                output=root / "pivot",
                pivot_mode=body.pivot_mode,
            )
            return {**result, "fit_path": fit_path, "validation_path": val_path}
        if body.command == "calibrate":
            return bundle.build_calibration(
                cfg,
                _write_table_recipe(root, body, max_contact_m)
                if body.measurements is not None
                else _path(body.recipe),
                root / "calibration.json",
                report_dir=root / "diagnostics",
            )
        calibration = bundle.load_calibration(_path(body.calibration), cfg)
        report = gripper_quality.rigid_check(cfg, calibration, _path(body.measurement))
        bundle.write_new_json(root / "rigidity.json", report)
        return {**report, "report_path": str(root / "rigidity.json"), "files": ["rigidity.json"]}

    return _job(run, kind=f"calibration-{body.command}")


@router.post("/sessions/{id}/evaluation/run")
def evaluate(id: str, body: EpisodeJob):
    if active():
        raise HTTPException(409, "Pause evaluation until capture ends")
    from telegrip.mocopi.dataset import cube_trial, gripper_pipeline

    manager = _manager(id)
    status = manager.status()
    rows = status["episodes"]
    if body.attempt >= len(rows):
        raise HTTPException(404, "Unknown attempt")
    row = rows[body.attempt]
    human_gripper = manager.settings.mode == "human-gripper"
    plain_mocopi = manager.settings.mode == "mocopi" and status["dataset"] and row["status"] == "converted"
    comparison_ready = human_gripper and (row.get("quality") or {}).get("passes") and row.get("reference")
    if not (
        (body.command == "compare" and (comparison_ready or plain_mocopi))
        or (body.command != "compare" and human_gripper and row.get("plan"))
    ):
        raise HTTPException(409, "This take has no synchronized input for the selected evaluation")

    if body.modes is not None and (
        not body.modes or any(m not in gripper_pipeline.SUPPORTED_IK_MODES for m in body.modes)
    ):
        raise HTTPException(400, "Select supported IK modes for comparison")

    def run(root):
        if body.command == "compare":
            destination = root / "comparison"
            if plain_mocopi:
                from telegrip.mocopi.dataset.ik_experiment import run_ik_comparison

                result = run_ik_comparison(
                    manager.config,
                    manager.dataset_root,
                    destination,
                    episode=row["dataset_episode_index"],
                    obstacles=manager.settings.obstacles,
                )
                summary = destination / "comparison" / "summary.json"
                files = sorted(
                    str(path.relative_to(root))
                    for path in destination.rglob("*")
                    if path.suffix in (".png", ".svg")
                    or (path.parent == summary.parent and path.suffix in (".csv", ".json"))
                )
                return {
                    **result,
                    "attempt": row["attempt"],
                    "metrics": json.loads(summary.read_text())["modes"],
                    "files": files,
                    "plot": next((name for name in files if "tcp" in name and name.endswith(".png")), None),
                }
            started_at = time.monotonic()
            planned_modes = list(body.modes or ())
            completed_modes: list[str] = []

            def publish_progress(step_idx: int, total: int, current_mode: str | None, stage: str) -> None:
                if stage == "done" and current_mode and current_mode not in completed_modes:
                    completed_modes.append(current_mode)
                _jobs[root.name] = {
                    "status": "running",
                    "kind": "evaluation-compare",
                    "attempt": row["attempt"],
                    "progress": {
                        "attempt": row["attempt"],
                        "step": step_idx,
                        "total": total,
                        "current_mode": current_mode,
                        "completed_modes": list(completed_modes),
                        "modes": planned_modes,
                        "stage": stage,
                        "elapsed_s": round(time.monotonic() - started_at, 1),
                    },
                }

            publish_progress(0, max(len(planned_modes), 1), planned_modes[0] if planned_modes else None, "preparing")
            plan_kwargs = {
                "compare": True,
                "destination": destination,
                "include_temporal": body.include_temporal,
                "compare_modes": body.modes,
            }
            if "progress_callback" in inspect.signature(manager._make_plan).parameters:
                plan_kwargs["progress_callback"] = publish_progress
            result = manager._make_plan(row, **plan_kwargs)
            publish_progress(len(result["metrics"]), len(result["metrics"]), None, "plotting")
            _save_ik_plot(result["metrics"], destination, manager.settings.side)
            publish_progress(len(result["metrics"]), len(result["metrics"]), None, "encoding_video")
            _write_compare_view(manager, row, destination, list(result["metrics"]))
            return {
                **result,
                "attempt": row["attempt"],
                "plot": "comparison/summary.png",
                "compare_view_file": "comparison/compare_view.json",
                "files": [
                    "comparison/summary.csv",
                    "comparison/summary.json",
                    "comparison/summary.png",
                    "comparison/summary.svg",
                    "comparison/compare_view.json",
                ],
            }
        plan = gripper_pipeline.load_plan(row["plan"], manager.config)
        if body.command == "replay":
            return gripper_pipeline.replay(manager.config, plan)
        if manager.cube_scene is not None and body.scene:
            raise ValueError("This session uses its saved Cube scene")
        scene = manager.cube_scene if manager.cube_scene is not None else _path(body.scene)
        report = cube_trial.simulate(manager.config, plan, scene, root / "cube")
        return {
            **report,
            "attempt": body.attempt,
            "report_path": str(root / "cube/summary.json"),
            "files": ["cube/summary.json", "cube/trace.jsonl"],
        }

    try:
        with follower_lock, _lock:
            _ensure_idle()
            return _job(run, kind=f"evaluation-{body.command}")
    except ValueError as exc:
        raise _api_error(exc) from exc


def _finite_round(value: float, digits: int) -> float | None:
    num = float(value)
    return round(num, digits) if np.isfinite(num) else None


def _write_compare_view(manager, row, destination: Path, mode_names: list[str]) -> None:
    """Serialize compact synchronized 3D joint trajectories and per-frame error curves for UI comparison."""
    from telegrip.mocopi.dataset import gripper_pipeline

    from .mocopi_playback import prepare_playback

    video_meta = None
    try:
        playback = prepare_playback(manager, row)
        video_meta = {
            "video_id": playback["video_id"],
            "fps": playback["fps"],
            "frames": playback["frames"],
        }
    except (ValueError, OSError, KeyError):
        video_meta = None

    time_s: list[float] = []
    fps = int(manager.settings.fps or 30)
    active_sides: list[str] = []
    modes_payload: dict[str, dict] = {}
    for name in mode_names:
        plan_file = destination / f"{name}.plan.json"
        if not plan_file.is_file():
            continue
        plan = gripper_pipeline.load_plan(plan_file, manager.config)
        frames = plan.get("frames") or []
        if not frames:
            continue
        if not time_s:
            fps = int(plan.get("fps") or fps)
            t0 = float(frames[0]["source_time_s"])
            time_s = [round(float(frame["source_time_s"]) - t0, 4) for frame in frames]
            active_sides = list(
                plan.get("active_sides")
                or ([manager.settings.side] if manager.settings.side else ["left", "right"])
            )
        joints_deg = [
            [
                _finite_round(angle, 2) or 0.0
                for side in gripper_pipeline.ROBOT_ORDER
                for angle in frame["arms"][side]["joint_deg"]
            ]
            for frame in frames
        ]
        series: dict[str, dict[str, list[float | None]]] = {}
        for side in active_sides:
            q = np.asarray([frame["arms"][side]["joint_deg"][:7] for frame in frames], dtype=float)
            vel = np.zeros(len(frames), dtype=float)
            if len(frames) > 1:
                vel[1:] = np.max(np.abs(np.diff(q, axis=0)), axis=1) * float(fps)
            series[side] = {
                "tcp_pos_err_mm": [
                    _finite_round(float(frame["arms"][side]["position_error_m"]) * 1000.0, 2)
                    for frame in frames
                ],
                "tcp_ori_err_deg": [
                    _finite_round(frame["arms"][side]["orientation_error_deg"], 2) for frame in frames
                ],
                "upper_arm_err_deg": [
                    _finite_round(frame["arms"][side].get("upper_arm_direction_error_deg", 0.0), 2)
                    for frame in frames
                ],
                "max_joint_vel_deg_s": [_finite_round(v, 1) for v in vel],
            }
        modes_payload[name] = {
            "blocking_frames": sorted({int(item["frame"]) for item in plan.get("blocking_reasons", [])}),
            "collision_counts": [int((frame.get("collision") or {}).get("count", 0)) for frame in frames],
            "joints_deg": joints_deg,
            "series": series,
        }

    payload = {
        "attempt": row["attempt"],
        "fps": fps,
        "time_s": time_s,
        "active_sides": active_sides,
        "video": video_meta,
        "modes": modes_payload,
    }
    (destination / "compare_view.json").write_text(
        json.dumps(payload, ensure_ascii=False, allow_nan=False), encoding="utf-8"
    )


def _save_ik_plot(results, directory, selected_side):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    modes = list(results)
    figure = Figure(figsize=(10, 7), layout="constrained")
    FigureCanvasAgg(figure)
    plots = figure.subplots(2, 2).ravel()
    sides = (selected_side,) if selected_side else ("left", "right")
    for ax, label, key, scale in (
        (plots[0], "TCP position RMSE (mm)", "position_error_m", 1000),
        (plots[1], "TCP orientation RMSE (deg)", "orientation_error_deg", 1),
    ):
        for side in sides:
            values = [results[mode]["arms"].get(side, {}).get(key) or {} for mode in modes]
            ax.plot(
                modes, [record.get("rmse", float("nan")) * scale for record in values], marker="o", label=side
            )
        ax.set_title(label)
        ax.legend()
    plots[2].bar(modes, [results[key]["collision_rate"] * 100 for key in modes])
    plots[2].set_title("Model contact frames (%)")
    plots[3].bar(modes, [results[key]["ik_time_ms"]["p95"] for key in modes])
    plots[3].set_title("IK latency P95 (ms)")
    for axis in plots:
        axis.tick_params(axis="x", labelrotation=28)
    for extension in ("png", "svg"):
        figure.savefig(directory / f"summary.{extension}")


@router.get("/recent-pivots")
def recent_pivots():
    """Find the most recent accepted fit/validation pivot raw takes per side."""
    takes: dict[tuple[str, str], dict[str, tuple[float, str, str]]] = {}
    pattern = re.compile(r"^table pivot (left|right) (fit|validation)$", re.IGNORECASE)
    for path in sorted(STATE_DIR.glob("*/recording.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        settings = doc.get("settings") or {}
        if not settings.get("raw_only"):
            continue
        match = pattern.match(str(settings.get("task") or "").strip())
        if not match:
            continue
        side, kind = match.group(1).lower(), match.group(2).lower()
        ref = str(settings.get("reference_id") or "").strip()
        if not ref:
            continue
        accepted = next((ep for ep in doc.get("episodes", []) if ep.get("status") == "accepted"), None)
        if not accepted or not accepted.get("raw"):
            continue
        raw_dir = Path(accepted["raw"])
        if not (raw_dir / "mocopi.jsonl").is_file() or not (raw_dir / "session.json").is_file():
            continue
        bucket = takes.setdefault((side, ref), {})
        if kind not in bucket:
            bucket[kind] = (path.stat().st_mtime, str(raw_dir), str(settings.get("pivot_mode") or "mocopi"))

    latest_by_side: dict[str, dict] = {}
    pairs: list[dict] = []
    for (side, ref), bucket in takes.items():
        if "fit" not in bucket or "validation" not in bucket:
            continue
        fit_t, fit_raw, fit_mode = bucket["fit"]
        val_t, val_raw, val_mode = bucket["validation"]
        entry = {
            "side": side,
            "reference_id": ref,
            "fit": fit_raw,
            "validation": val_raw,
            "pivot_mode": "mocopi" if "mocopi" in (fit_mode, val_mode) else "strict",
            "updated_at": max(fit_t, val_t),
        }
        pairs.append(entry)
    pairs.sort(key=lambda item: item["updated_at"], reverse=True)
    for item in pairs:
        latest_by_side.setdefault(item["side"], item)
    return {"latest_by_side": latest_by_side, "pairs": pairs[:12]}


class _StationaryCalibrationSession:
    """Live Mocopi-only capture for desk-mark & orientation calibration (with or without Pivot sweeps)."""

    def __init__(self, body: StationaryCalibrationStart, cfg: dict):
        from telegrip.mocopi.dataset import (
            gripper_bundle as bundle,
            gripper_calibration as gc,
            table_calibration as table,
        )
        from telegrip.mocopi.dataset.session import Session
        from telegrip.mocopi.receiver import MocopiReceiver

        from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, TELEOPERATORS

        active_sides = list(dict.fromkeys(body.sides)) if body.sides else [body.side]
        if not active_sides or any(s not in ("left", "right") for s in active_sides):
            raise ValueError("Select left, right, or both sides")
        if not body.reference_id.strip():
            raise ValueError("Enter a World reference ID")
        if not body.sensor_id.strip() or not body.mount_id.strip() or not body.physical_contact_evidence.strip():
            raise ValueError("Enter the sensor ID, mount ID, and contact evidence")
        wrist_to_tcp_m = np.asarray(body.wrist_to_tcp_mm, dtype=float) / 1000.0
        if not np.isfinite(wrist_to_tcp_m).all() or np.linalg.norm(wrist_to_tcp_m) > 0.5:
            raise ValueError("Enter a finite wrist-to-TCP offset within 500 mm")

        if body.calibration_mode == "desk_5pt":
            if body.table_marks_base_m is None:
                raise ValueError("Specify table_marks_base_m for desk_5pt calibration")
            table.table_axes(body.table_marks_base_m)
        view_path = _path(body.view_mapping) if body.view_mapping else None
        primary_side = body.side if body.side in active_sides else active_sides[0]

        motor_paths: dict[str, str | None] = {}
        resolved_motors: dict[str, str] = {}
        pivot_paths: dict[str, dict] = {}
        world_context = None
        evidence = None
        for side in active_sides:
            src = body.pivot_sources.get(side)
            used_fallback = False
            if src and src.motor_calibration:
                raw_motor = src.motor_calibration
            elif side == primary_side and body.motor_calibration:
                raw_motor = body.motor_calibration
                used_fallback = True
            else:
                raw_motor = None
            m_path = _path(raw_motor) if raw_motor else None
            if m_path and used_fallback:
                expected_key = f"HumanGripper_{side[0].upper()}"
                other_key = f"HumanGripper_{'R' if side == 'left' else 'L'}"
                try:
                    loaded = json.loads(Path(m_path).read_text(encoding="utf-8"))
                    if expected_key not in loaded and other_key in loaded:
                        m_path = None
                except (OSError, ValueError):
                    pass
            table.encoder_gripper(cfg, side, m_path, view_path)
            motor_paths[side] = m_path
            resolved_motors[side] = m_path or str(
                HF_LEROBOT_CALIBRATION / TELEOPERATORS / "human_gripper" / f"HumanGripper_{side[0].upper()}.json"
            )
            if src is not None:
                fit_p, val_p = _path(src.fit), _path(src.validation)
                fit_sess = Session(fit_p)
                ctx = bundle.world_context(fit_sess)
                ev = fit_sess.meta["source"]
                if world_context is None:
                    world_context, evidence = ctx, ev
                elif world_context != ctx or evidence != ev:
                    raise ValueError(
                        "Left and right Pivot takes must share the same Mocopi World reference ID and source"
                    )
                pivot_paths[side] = {
                    "fit": fit_p,
                    "validation": val_p,
                    "pivot_mode": src.pivot_mode,
                    "max_contact_mm": src.max_contact_mm,
                    "sensor_id": (src.sensor_id or f"mocopi-{side}-wrist").strip(),
                    "mount_id": (src.mount_id or body.mount_id).strip(),
                }

        if world_context is None:
            world_context = {
                "reference_id": body.reference_id.strip(),
                "source": "mocopi",
                "head_calibration_sha256": None,
                "tracking_mode": body.tracking_mode,
            }
            evidence = "fake" if body.fake else "real"

        self.id = uuid.uuid4().hex
        self.body = body
        self.calibration_mode = body.calibration_mode
        self.pose_preset = body.pose_preset
        self.active_sides = active_sides
        self.primary_side = primary_side
        self.world_context = world_context
        self.evidence = evidence
        self.cfg = {**cfg, "mocopi": {**cfg["mocopi"], "tracking_mode": world_context["tracking_mode"]}}
        self.motor_paths = motor_paths
        self.resolved_motor_paths = resolved_motors
        self.motor_path = motor_paths[primary_side]
        self.resolved_motor_path = resolved_motors[primary_side]
        self.pivot_paths = pivot_paths
        self.view_path = view_path
        self.root = STATE_DIR / "jobs" / self.id
        self.bone_ids = {side: int(gc.BONES[side]) for side in active_sides}
        self.bone_id = self.bone_ids[primary_side]
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.active = True
        self.started = time.monotonic()
        self.origin_t: float | None = None
        self.frames = 0
        self.last_time: float | None = None
        self.last_bones: list[int] = []
        self.last_wrist_mm: list[float] | None = None
        self.last_wrist_mm_by_side: dict[str, list[float]] = {}
        self.last_epoch: int | None = None
        self.error: str | None = None
        self.recent = deque(maxlen=300)
        self.raw_rows: dict[str, list[dict]] = {"fit": [], "validation": []}
        self.last_frame_id: dict[str, int] = {"fit": -1, "validation": -1}
        self.last_ts: dict[str, float] = {"fit": -1.0, "validation": -1.0}
        self.samples: dict[str, dict[tuple[str, int], dict]] = {
            "fit_position": {},
            "validation_position": {},
            "fit_orientation": {},
            "validation_orientation": {},
            "fit_neutral": {},
            "validation_neutral": {},
        }
        self.attempt = 0

        if stationary_receiver_factory is not None:
            self.receiver = stationary_receiver_factory(body)
        else:
            self.receiver = MocopiReceiver(
                host=body.host,
                port=body.port,
                source_ip=body.source_ip or None,
                offset_s=cfg["mocopi"].get("timestamp_offset_s", 0.0),
            )
        self.thread = threading.Thread(target=self._poll_loop, daemon=True)
        self.thread.start()

    def _poll_loop(self):
        from telegrip.mocopi.dataset.capture import REQUIRED_BONES
        from telegrip.mocopi.geometry import validate_pose

        required = set(REQUIRED_BONES)
        while not self.stop_event.is_set():
            try:
                batch = self.receiver.poll()
            except Exception as exc:
                with self.lock:
                    self.error = str(exc)
                time.sleep(0.05)
                continue
            now = time.monotonic()
            if batch:
                with self.lock:
                    for sample in batch:
                        if not required <= sample.bones.keys():
                            continue
                        if self.origin_t is None:
                            self.origin_t = sample.timestamp
                        rel_t = float(sample.timestamp - self.origin_t)
                        bones = {str(k): validate_pose(v).tolist() for k, v in sample.bones.items() if k <= 18}
                        row = {
                            "timestamp_s": rel_t,
                            "frame_id": int(sample.frame_id),
                            "stream_epoch": sample.stream_epoch,
                            "bones": bones,
                        }
                        self.recent.append((now, row))
                        self.frames += 1
                        self.last_time = now
                        self.last_bones = sorted(sample.bones)
                        self.last_epoch = sample.stream_epoch
                        for side, bone_id in self.bone_ids.items():
                            wrist = np.asarray(bones[str(bone_id)], dtype=float)[:3, 3] * 1000.0
                            self.last_wrist_mm_by_side[side] = [round(float(v), 1) for v in wrist]
                        self.last_wrist_mm = self.last_wrist_mm_by_side.get(self.primary_side)
                        self.error = None
            time.sleep(0.01)

    def status(self):
        with self.lock:
            elapsed = max(time.monotonic() - self.started, 0.001)
            age = None if self.last_time is None else max(0.0, time.monotonic() - self.last_time)
            return {
                "id": self.id,
                "active": self.active,
                "calibration_mode": self.calibration_mode,
                "pose_preset": self.pose_preset,
                "side": self.primary_side,
                "sides": list(self.active_sides),
                "pivot_sides": sorted(self.pivot_paths),
                "reference_id": self.world_context["reference_id"],
                "hz": round(self.frames / elapsed, 1) if self.frames else 0.0,
                "age_s": None if age is None else round(age, 2),
                "frames": self.frames,
                "bones": self.last_bones,
                "wrist_mm": self.last_wrist_mm,
                "wrist_mm_by_side": dict(self.last_wrist_mm_by_side),
                "stream_epoch": self.last_epoch,
                "error": self.error,
                "samples": {
                    key: [dict(entry) for _, entry in sorted(bucket.items())]
                    for key, bucket in self.samples.items()
                },
            }

    def capture_sample(self, req: StationarySampleRequest):
        from telegrip.mocopi.dataset import table_calibration as table

        if not self.active:
            raise ValueError("Calibration session is already closed")
        sample_side = req.side or self.primary_side
        if sample_side not in self.bone_ids:
            raise ValueError(f"Side {sample_side} is not enabled in this calibration session")
        if req.kind == "position":
            if req.robot_point_m is None or len(req.robot_point_m) != 3:
                raise ValueError("Specify robot_point_m as three finite metres")
            point = [float(v) for v in req.robot_point_m]
            if not np.isfinite(point).all():
                raise ValueError("robot_point_m must contain finite numbers")
            axes = None
        elif req.kind == "orientation":
            if req.axes is None or len(req.axes) != 2:
                raise ValueError("Specify two perpendicular signed CAD axes")
            table.tcp_rotation(np.eye(3), req.axes)
            axes = list(req.axes)
            point = None
        else:
            point = None
            axes = None

        start_mono = time.monotonic()
        deadline = start_mono + req.duration_s
        hard_deadline = start_mono + max(req.duration_s + 2.0, 2.5)
        collected: list[dict] = []
        seen_t = -1.0
        while True:
            with self.lock:
                for mono, row in self.recent:
                    if mono >= start_mono and row["timestamp_s"] > seen_t:
                        collected.append(row)
                        seen_t = row["timestamp_s"]
            now = time.monotonic()
            if now >= deadline and len(collected) >= 3:
                break
            if now >= hard_deadline:
                break
            time.sleep(0.015)

        if len(collected) < 3:
            raise ValueError(
                "Mocopi の姿勢データを受信できませんでした。スマホアプリの SEND と UDP ポートを確認してください。"
            )
        epochs = {row["stream_epoch"] for row in collected if row["stream_epoch"] is not None}
        if len(epochs) > 1:
            raise ValueError("収録中に Mocopi の骨格定義が切り替わりました。静止してから撮り直してください。")

        bone_key = str(self.bone_ids[sample_side])
        positions = np.asarray(
            [np.asarray(row["bones"][bone_key], dtype=float)[:3, 3] for row in collected]
        )
        median = np.median(positions, axis=0)
        dists = np.linalg.norm(positions - median, axis=1)
        medoid_idx = int(np.argmin(dists))
        spread_mm = float(np.max(dists) * 1000.0)
        if req.kind == "neutral":
            for s in self.active_sides:
                s_pos = np.asarray(
                    [np.asarray(row["bones"][str(self.bone_ids[s])], dtype=float)[:3, 3] for row in collected]
                )
                spread_mm = max(spread_mm, float(np.max(np.linalg.norm(s_pos - np.median(s_pos, axis=0), axis=1)) * 1000.0))
        medoid_row = collected[medoid_idx]

        with self.lock:
            existing_epochs = {
                row["stream_epoch"]
                for bucket in self.raw_rows.values()
                for row in bucket
                if row["stream_epoch"] is not None
            }
            if existing_epochs and epochs and not (epochs <= existing_epochs):
                raise ValueError("Mocopi がリセットされました。校正を最初からやり直してください。")
            split = req.split
            target_ts = None
            for row in collected:
                ts = float(row["timestamp_s"])
                if ts <= self.last_ts[split]:
                    continue
                fid = int(row["frame_id"])
                if fid < 0 or fid <= self.last_frame_id[split]:
                    fid = self.last_frame_id[split] + 1
                stored = {**row, "timestamp_s": ts, "frame_id": fid}
                self.raw_rows[split].append(stored)
                self.last_ts[split] = ts
                self.last_frame_id[split] = fid
                if row is medoid_row:
                    target_ts = ts
            if target_ts is None:
                target_ts = self.raw_rows[split][-1]["timestamp_s"]
            bucket_key = f"{split}_{req.kind}"
            entry = {
                "side": "all" if req.kind == "neutral" else sample_side,
                "index": req.index,
                "split": split,
                "kind": req.kind,
                "timestamp_s": target_ts,
                "spread_mm": round(spread_mm, 1),
                "frames": len(collected),
                **(
                    {"robot_point_m": point}
                    if point is not None
                    else ({"axes": axes, "axis_frame": req.axis_frame} if axes is not None else {})
                ),
            }
            self.samples[bucket_key][("all" if req.kind == "neutral" else sample_side, req.index)] = entry
        return {"sample": entry, "status": self.status()}

    def _write_raw_split(self, directory: Path, split: str, rows: list[dict]):
        from telegrip.mocopi.dataset import capture

        directory.mkdir(parents=True, exist_ok=False)
        with (directory / "mocopi.jsonl").open("w", encoding="utf-8") as handle:
            for row in rows:
                handle.write(json.dumps(row, allow_nan=False) + "\n")
        meta = {
            "schema": capture.SCHEMA,
            "status": "complete",
            "source": self.evidence,
            "task": f"stationary-table-{'-'.join(self.active_sides)}-{split}",
            "head_pose_source": "mocopi",
            "head_calibration_sha256": None,
            "camera_frames": 0,
            "mocopi_frames": len(rows),
            "mocopi": {
                "mode_declared": self.world_context["tracking_mode"],
                "timestamp": "pc_monotonic_udp_receive_plus_offset",
                "timestamp_offset_s": float(self.cfg["mocopi"].get("timestamp_offset_s", 0.0)),
                "coordinate_axes": "x_forward_y_left_z_up",
                "position_unit": "metre",
                "quaternion_order": "xyzw",
                "bone_space": "mocopi_global",
                "reference_id": self.world_context["reference_id"],
            },
        }
        (directory / "session.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    def finish(self, req: StationaryFinishRequest):
        from telegrip.mocopi.dataset import gripper_bundle as bundle, table_calibration as table
        from telegrip.mocopi.dataset.gripper_calibration import MOCOPI_PIVOT_CONTACT_M

        with self.lock:
            if not self.active:
                raise ValueError("Calibration session is already closed")
            fit_pos = [self.samples["fit_position"][k] for k in sorted(self.samples["fit_position"])]
            val_pos = [self.samples["validation_position"][k] for k in sorted(self.samples["validation_position"])]
            fit_ori_all = [self.samples["fit_orientation"][k] for k in sorted(self.samples["fit_orientation"])]
            val_ori_all = [
                self.samples["validation_orientation"][k] for k in sorted(self.samples["validation_orientation"])
            ]
            fit_neutral = [self.samples["fit_neutral"][k] for k in sorted(self.samples["fit_neutral"])]
            val_neutral = [self.samples["validation_neutral"][k] for k in sorted(self.samples["validation_neutral"])]
            if self.calibration_mode == "neutral_pose":
                if not fit_neutral or not val_neutral:
                    raise ValueError("ニュートラル姿勢（1回目）と確認用（2回目）の両方を記録してください。")
            else:
                if len(fit_pos) < 3 or len(val_pos) < 2:
                    raise ValueError("推定用の基準点を3点以上、検証用の基準点を2点以上記録してください。")
                for side in self.active_sides:
                    side_label = "右手" if side == "right" else "左手"
                    if not any(item["side"] == side for item in fit_ori_all) or not any(
                        item["side"] == side for item in val_ori_all
                    ):
                        raise ValueError(f"{side_label}の推定姿勢と検証姿勢をそれぞれ1つ以上記録してください。")
            fit_rows = list(self.raw_rows["fit"])
            val_rows = list(self.raw_rows["validation"])
            self.attempt += 1
            attempt_dir = self.root / f"attempt-{self.attempt}"

        max_reg_m = (
            req.max_registration_mm if req.max_registration_mm is not None else self.body.max_registration_mm
        ) / 1000.0
        max_ori_deg = (
            req.max_orientation_deg if req.max_orientation_deg is not None else self.body.max_orientation_deg
        )
        wrist_mm = req.wrist_to_tcp_mm if req.wrist_to_tcp_mm is not None else self.body.wrist_to_tcp_mm
        wrist_m = (np.asarray(wrist_mm, dtype=float) / 1000.0).tolist()

        attempt_dir.mkdir(parents=True, exist_ok=True)
        fit_dir = attempt_dir / "raw-fit"
        val_dir = attempt_dir / "raw-validation"
        self._write_raw_split(fit_dir, "fit", fit_rows)
        self._write_raw_split(val_dir, "validation", val_rows)

        def orientation_row(directory: Path, item: dict):
            key = (
                "tcp_axes_along_table_xz"
                if item.get("axis_frame") == "tcp"
                else "alignment_axes_along_table_xz"
            )
            return {"session": str(directory), "timestamp_s": item["timestamp_s"], key: item["axes"]}

        sides_payload = {}
        contact_limits = []
        for side in self.active_sides:
            pinfo = self.pivot_paths.get(side)
            if pinfo is not None:
                if pinfo["max_contact_mm"] is not None:
                    contact_limits.append(pinfo["max_contact_mm"] / 1000.0)
                offset_spec = {
                    "pivot_fit": pinfo["fit"],
                    "pivot_validation": pinfo["validation"],
                    "pivot_mode": pinfo["pivot_mode"],
                }
                sensor_id = pinfo["sensor_id"]
                mount_id = pinfo["mount_id"]
            else:
                offset_spec = {"wrist_to_tcp_in_tcp_m": wrist_m}
                sensor_id = (
                    self.body.sensor_id.strip()
                    if side == self.primary_side
                    else f"mocopi-{side}-wrist"
                )
                mount_id = self.body.mount_id.strip()
            sides_payload[side] = {
                "sensor_id": sensor_id,
                "mount_id": mount_id,
                "physical_contact_evidence": self.body.physical_contact_evidence.strip(),
                **offset_spec,
                **(
                    {}
                    if self.calibration_mode == "neutral_pose"
                    else {
                        "orientation": {
                            "fit": [orientation_row(fit_dir, item) for item in fit_ori_all if item["side"] == side],
                            "validation": [
                                orientation_row(val_dir, item) for item in val_ori_all if item["side"] == side
                            ],
                        }
                    }
                ),
                "encoder_endpoints": {
                    "motor_calibration": self.motor_paths[side],
                    "view_mapping": self.view_path,
                },
                **(
                    {"robot_closed_cad_deg": self.body.closed_cad_deg}
                    if self.body.closed_cad_deg is not None
                    else {}
                ),
                "support": "edge",
            }

        registration_payload = (
            {
                "mode": "neutral_pose",
                "pose_preset": self.pose_preset,
                "fit": {"session": str(fit_dir), "timestamp_s": fit_neutral[0]["timestamp_s"]},
                "validation": {"session": str(val_dir), "timestamp_s": val_neutral[0]["timestamp_s"]},
            }
            if self.calibration_mode == "neutral_pose"
            else {
                "fit": [
                    {
                        "side": item["side"],
                        "session": str(fit_dir),
                        "timestamp_s": item["timestamp_s"],
                        "robot_point_m": item["robot_point_m"],
                    }
                    for item in fit_pos
                ],
                "validation": [
                    {
                        "side": item["side"],
                        "session": str(val_dir),
                        "timestamp_s": item["timestamp_s"],
                        "robot_point_m": item["robot_point_m"],
                    }
                    for item in val_pos
                ],
            }
        )
        recipe = {
            "method": table.METHOD,
            "world": self.world_context,
            "evidence": self.evidence,
            **(
                {
                    "pivot_mode": "mocopi",
                    "max_contact_m": max(contact_limits) if contact_limits else MOCOPI_PIVOT_CONTACT_M,
                }
                if self.pivot_paths
                else {}
            ),
            "max_registration_m": max_reg_m,
            "max_orientation_deg": max_ori_deg,
            "observation_session": str(fit_dir),
            **({} if self.calibration_mode == "neutral_pose" else {"table_marks_base_m": self.body.table_marks_base_m}),
            "registration": registration_payload,
            "sides": sides_payload,
        }
        recipe_path = attempt_dir / "table-recipe.json"
        bundle.write_new_json(recipe_path, recipe)
        cal_path = self.root / "calibration.json"
        document = bundle.build_calibration(self.cfg, recipe_path, cal_path)
        self.close()
        return {
            "calibration_path": str(cal_path),
            "motor_calibration_path": self.resolved_motor_path,
            "motor_calibration_paths": dict(self.resolved_motor_paths),
            "sides": list(self.active_sides),
            "calibration": document,
        }

    def close(self):
        self.stop_event.set()
        with self.lock:
            self.active = False
        if self.thread.is_alive():
            self.thread.join(timeout=1.5)
        with suppress(Exception):
            self.receiver.close()


def _get_stationary(session_id: str) -> _StationaryCalibrationSession:
    if _stationary_session is None or _stationary_session.id != session_id:
        raise HTTPException(404, "Unknown stationary calibration session")
    return _stationary_session


@router.post("/stationary-calibration/start")
def start_stationary_calibration(body: StationaryCalibrationStart):
    global _stationary_session
    try:
        with follower_lock, _lock:
            _ensure_idle(allow_stationary_replace=True, ignore_offline_jobs=True)
            previous = _stationary_session
            _stationary_session = None
        if previous is not None:
            previous.close()
        with follower_lock, _lock:
            _ensure_idle(ignore_offline_jobs=True)
            session = _StationaryCalibrationSession(body, _config())
            _stationary_session = session
            return session.status()
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc


@router.get("/stationary-calibration/{id}")
def stationary_calibration_status(id: str):
    with _lock:
        return _get_stationary(id).status()


@router.post("/stationary-calibration/{id}/sample")
def stationary_calibration_sample(id: str, body: StationarySampleRequest):
    with _lock:
        session = _get_stationary(id)
    try:
        return session.capture_sample(body)
    except ValueError as exc:
        raise _api_error(exc) from exc


@router.post("/stationary-calibration/{id}/finish")
def stationary_calibration_finish(id: str, body: StationaryFinishRequest | None = None):
    global _stationary_session
    with _lock:
        session = _get_stationary(id)
    try:
        result = session.finish(body or StationaryFinishRequest())
    except (ValueError, OSError) as exc:
        raise _api_error(exc) from exc
    with _lock:
        if _stationary_session is session:
            _stationary_session = None
    return result


@router.post("/stationary-calibration/{id}/cancel")
def stationary_calibration_cancel(id: str):
    global _stationary_session
    with _lock:
        session = _get_stationary(id)
        if _stationary_session is session:
            _stationary_session = None
    session.close()
    return {"id": id, "active": False}


def stop_all():
    global _stationary_session
    if _stationary_session is not None:
        _stationary_session.close()
        _stationary_session = None
    for item in tuple(_registry.values()):
        if item.worker and item.worker.is_alive():
            with suppress(ValueError):
                item.control("stop")
            item.worker.join(timeout=3)
