"""LeLab adapter for Telegrip's shared episode recorder."""

import json
import re
import threading
import uuid
from contextlib import suppress
from pathlib import Path
from typing import Literal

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
_replay_preflights = {}
_lock = threading.RLock()
source_factory = None  # Offline tests inject fake camera, Mocopi and encoder sources.


class GripperDevice(BaseModel):
    model_config = ConfigDict(extra="forbid")
    port: str
    motor_calibration: str
    sensor_id: str
    mount_id: str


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
    ik_mode: str = "collision-aware"
    conversion: Literal["batch", "episode"] = "batch"
    reference_points: list[dict] = Field(default_factory=list, max_length=30)
    preview: bool = True
    raw_only: bool = False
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
    max_contact_mm: float = Field(5, gt=0, le=30)


class EpisodeJob(BaseModel):
    command: Literal["compare", "replay", "cube"]
    attempt: int = Field(ge=0)
    scene: str | None = None


class RebuildRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    repo_id: str
    attempts: list[int] = Field(min_length=1, max_length=1000)
    ik_mode: str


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


def active():
    return any(item.worker and item.worker.is_alive() for item in tuple(_registry.values())) or any(
        job.get("kind") == "camera-test" and job["status"] == "running" for job in tuple(_jobs.values())
    )


def _ensure_idle():
    from . import record, replay, rollout, scorpion_mapping, teleoperate
    from .calibrate import calibration_manager

    if (
        active()
        or any(job["status"] == "running" for job in tuple(_jobs.values()))
        or record.recording_active
        or replay.replay_active
        or scorpion_mapping.mapping_active
        or rollout.inference_active
        or teleoperate.teleoperation_busy()
        or calibration_manager.get_status().calibration_active
    ):
        raise ValueError("Stop the current recording or device session first")


@router.get("/serial-ports")
def serial_ports():
    from .utils.config import find_available_ports

    stable = [str(path) for path in Path("/dev/serial/by-id").glob("*") if path.is_char_device()]
    return {"ports": sorted(stable) + find_available_ports()}


@router.get("/sessions")
def sessions():
    result = []
    for path in sorted(STATE_DIR.glob("*/recording.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        row = json.loads(path.read_text())
        result.append(
            {
                "id": path.parent.name,
                "phase": row["phase"],
                "settings": row["settings"],
                "saved_episodes": sum(
                    item["status"] in ("accepted", "converted") for item in row["episodes"]
                ),
            }
        )
    return result


@router.get("/calibrations")
def calibrations():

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


@router.get("/cameras/devices")
def camera_devices():
    from telegrip.mocopi.config import load_config

    from lerobot.cameras.v4l2 import list_cameras

    cfg = load_config(WORKSPACE / "config/mocopi/tracking.yaml")
    return {
        "devices": list_cameras(include_unavailable=True),
        "defaults": {
            "head": cfg["camera"],
            **{f"wrist_{side}": spec for side, spec in cfg.get("wrist_cameras", {}).items()},
        },
    }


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
    id: str, action: Literal["next", "rerecord", "pause", "resume", "stop", "mark", "restart", "export"]
):
    try:
        item = _manager(id)
        if action in ("restart", "export"):
            with follower_lock, _lock:
                _ensure_idle()
                item.start(export_only=action == "export")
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


@router.post("/sessions/{id}/rebuild/dataset")
def rebuild_dataset(id: str, body: RebuildRequest):
    from telegrip.mocopi.dataset import episode_batch, gripper_pipeline

    manager = _manager(id)
    if active() or not manager.calibration:
        raise HTTPException(409, "Finish capture and select a HumanGripper recording")
    if not re.fullmatch(
        r"[A-Za-z0-9][A-Za-z0-9_.-]*/[A-Za-z0-9][A-Za-z0-9_.-]*", body.repo_id
    ) or body.ik_mode not in (*gripper_pipeline.IK_MODES, gripper_pipeline.COLLISION_IK):
        raise HTTPException(400, "Enter a new namespace/dataset Repo ID and select a valid IK mode")
    output = (HF_LEROBOT_HOME / body.repo_id).resolve()
    if not output.is_relative_to(HF_LEROBOT_HOME.resolve()) or output.exists():
        raise HTTPException(409, "Choose a new local Repo ID")
    rows = {
        item["attempt"]: item
        for item in manager.status()["episodes"]
        if item["status"] in ("converted", "accepted")
    }
    selected = sorted(set(body.attempts))
    if any(attempt not in rows for attempt in selected):
        raise HTTPException(400, "Select accepted or converted HumanGripper takes")

    def run(root):
        entries = []
        for attempt in selected:
            row = manager._make_plan(rows[attempt], mode=body.ik_mode, destination=root / f"take-{attempt}")
            entries.append({**row, "calibration": manager.settings.calibration})
        result = episode_batch.build(manager.config, entries, output, body.repo_id)
        result.pop("indices", None)
        return result

    return _job(run)


@router.post("/sessions/{id}/verify/dataset")
def verify_recorded_dataset(id: str):
    from telegrip.mocopi.dataset.verify import verify_dataset

    item = _manager(id)
    status = item.status()
    if status["recording_active"] or not status["dataset"]:
        raise HTTPException(409, "Wait for a finalized dataset")
    return _job(lambda _: verify_dataset(item.dataset_root, config=item.config))


def _write_table_recipe(root, body):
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
        "max_contact_m": body.max_contact_mm / 1000,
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

    def run(root):
        cfg = _config()
        if body.command == "cad":
            return table_wizard.cad_guide(
                cfg,
                root / "cad",
                side=body.side,
                closed=body.closed_cad_deg,
                support="edge",
                view_mapping=_path(body.view_mapping) if body.view_mapping else None,
            )
        if body.command == "pivot":
            return table_wizard.pivot_preview(
                cfg,
                _path(body.fit),
                _path(body.validation),
                body.side,
                body.max_contact_mm / 1000,
                output=root / "pivot",
            )
        if body.command == "calibrate":
            return bundle.build_calibration(
                cfg,
                _write_table_recipe(root, body) if body.measurements is not None else _path(body.recipe),
                root / "calibration.json",
                report_dir=root / "diagnostics",
            )
        calibration = bundle.load_calibration(_path(body.calibration), cfg)
        report = gripper_quality.rigid_check(cfg, calibration, _path(body.measurement))
        bundle.write_new_json(root / "rigidity.json", report)
        return {**report, "report_path": str(root / "rigidity.json"), "files": ["rigidity.json"]}

    return _job(run)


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
            result = manager._make_plan(row, compare=True, destination=destination)
            _save_ik_plot(result["metrics"], destination, manager.settings.side)
            return {
                **result,
                "attempt": row["attempt"],
                "plot": "comparison/summary.png",
                "files": [f"comparison/summary.{ext}" for ext in ("csv", "json", "png", "svg")],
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
            return _job(run)
    except ValueError as exc:
        raise _api_error(exc) from exc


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
            values = [results[mode]["arms"][side].get(key) or {} for mode in modes]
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


def stop_all():
    for item in tuple(_registry.values()):
        if item.worker and item.worker.is_alive():
            with suppress(ValueError):
                item.control("stop")
            item.worker.join(timeout=3)
