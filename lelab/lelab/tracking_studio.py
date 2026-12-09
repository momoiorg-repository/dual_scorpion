"""LeLab Tracking & Calibration Studio router (Phase 10-13 + LeLab First Architecture).

Shares 100% of detection, calibration, ESKF fusion, temporal 7-DoF IK, evaluation,
and MuJoCo rendering logic from `telegrip.mocopi.*` — zero duplicated math.
"""

from __future__ import annotations

import json
import re
import threading
import time
import uuid
from collections import Counter, deque
from collections.abc import Iterator, Sequence
from contextlib import ExitStack, closing
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, Literal

import cv2
import numpy as np
from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, ConfigDict, Field

from lerobot.utils.constants import HF_LEROBOT_HOME

from .camera_config import PhysicalCameraSettings
from .mocopi_recording import GripperDevice

router = APIRouter(prefix="/mocopi-recording/tracking")
WORKSPACE = Path(__file__).resolve().parents[2]
PROFILES_DIR = HF_LEROBOT_HOME / "tracking-profiles"
JOBS_DIR = HF_LEROBOT_HOME / "mocopi-recordings" / "tracking-jobs"

_intrinsics_sessions: dict[str, dict[str, Any]] = {}
_capture_sessions: dict[str, Any] = {}
_live_monitors: dict[str, Any] = {}
_conversion_jobs: dict[str, Any] = {}
_lock = threading.RLock()


def capture_hardware_busy():
    with _lock:
        return any(session.active and session.phase == "recording" for session in _capture_sessions.values()) or any(
            session.active for session in _live_monitors.values()
        )


def _profile_dir(kind: str) -> Path:
    d = PROFILES_DIR / kind
    d.mkdir(parents=True, exist_ok=True)
    return d


def _jobs_dir() -> Path:
    JOBS_DIR.mkdir(parents=True, exist_ok=True)
    return JOBS_DIR


def _config() -> dict[str, Any]:
    from telegrip.mocopi.config import load_config

    return load_config(WORKSPACE / "config/mocopi/tracking.yaml")


def _safe_path(value: str | None) -> Path | None:
    if not value:
        return None
    candidate = (WORKSPACE / value).resolve()
    allowed = (WORKSPACE.resolve(), HF_LEROBOT_HOME.resolve(), JOBS_DIR.resolve(), PROFILES_DIR.resolve())
    if not any(candidate.is_relative_to(root) for root in allowed):
        raise HTTPException(400, f"Path escapes allowed directories: {value}")
    if not candidate.exists():
        raise HTTPException(404, f"File does not exist: {value}")
    return candidate


def _resolve_raw_dir(
    session_id: str | None, attempt: int | None, raw_dir: str | None
) -> Path:
    if raw_dir:
        p = _safe_path(raw_dir)
        assert p is not None
        return p
    if session_id is not None and attempt is not None:
        if not re.fullmatch(r"[a-f0-9]{32}", session_id) or attempt < 0:
            raise HTTPException(400, "Invalid session_id or attempt")
        rec_file = HF_LEROBOT_HOME / "mocopi-recordings" / session_id / "recording.json"
        if rec_file.is_file():
            doc = json.loads(rec_file.read_text(encoding="utf-8"))
            eps = doc.get("episodes", [])
            if 0 <= attempt < len(eps) and eps[attempt].get("raw"):
                saved = Path(eps[attempt]["raw"])
                if saved.is_dir():
                    return _safe_path(str(saved))
        candidate = HF_LEROBOT_HOME / "mocopi-recordings" / session_id / f"attempt-{attempt:04d}" / "raw"
        if candidate.is_dir():
            return candidate
        raise HTTPException(404, f"Raw take directory not found for {session_id} attempt {attempt}")
    raise HTTPException(400, "Specify session_id + attempt or raw_dir")


def _load_single_camera_frame(camera: PhysicalCameraSettings | None) -> np.ndarray:
    return _load_camera_frames(camera, 1)[0]


def _load_camera_frames(camera: PhysicalCameraSettings | None, count: int, *,
                        spacing_s: float = 0.0) -> list[np.ndarray]:
    return [frame for _, frame in _iter_camera_frames(camera, count, spacing_s=spacing_s)]


def _iter_camera_frames(camera: PhysicalCameraSettings | None, count: int, *,
                        spacing_s: float) -> Iterator[tuple[float, np.ndarray]]:
    from telegrip.mocopi.camera import UvcCamera, output_camera_size

    from . import mocopi_recording

    if camera is None:
        raise HTTPException(400, "Specify an image path, saved take, or physical camera")
    spec = camera.model_dump()
    if str(spec.get("device", "")).strip() == "":
        raise HTTPException(400, "Select a physical camera device first")
    with mocopi_recording.follower_lock, mocopi_recording._lock:
        try:
            mocopi_recording._ensure_idle(ignore_offline_jobs=True)
        except ValueError as exc:
            raise HTTPException(409, str(exc)) from exc
        try:
            cap = UvcCamera(spec)
            try:
                expected_size = output_camera_size(spec)
                for index in range(count):
                    if index and spacing_s:
                        time.sleep(spacing_s)
                    stamp, frame = cap.read()
                    if frame is None or frame.shape[1::-1] != expected_size:
                        raise ValueError("Head Camera resolution differs from the selected mode")
                    yield stamp, frame
            finally:
                cap.close()
        except (ValueError, RuntimeError, OSError, cv2.error) as exc:
            raise HTTPException(400, f"Head カメラで撮影できません。接続と使用中のプレビューを確認してください。{exc}") from exc


def _uvc_calibration_id(camera: PhysicalCameraSettings) -> str:
    return f"uvc:{camera.device}/{camera.width}x{camera.height}/{camera.rotation}/{camera.fourcc}/{camera.fps:g}"


def _verify_uvc_calibration(intrinsics, camera: PhysicalCameraSettings | None) -> None:
    if (camera is not None and intrinsics.camera_device_id.startswith("uvc:")
            and intrinsics.camera_device_id != _uvc_calibration_id(camera)):
        raise ValueError("Head Camera device or mode changed. Select matching intrinsics or calibrate again")


def _load_board(board_path: str | None):
    from telegrip.mocopi.apriltag import MarkerBoardConfig, build_default_cad_marker_config

    if board_path:
        return MarkerBoardConfig.load(_safe_path(board_path))
    return build_default_cad_marker_config()


def _draw_apriltag_overlay(
    image_bgr: np.ndarray,
    detections: list[Any],
    body_estimates: dict[str, Any] | None = None,
    intrinsics: Any = None,
    cam_from_world: np.ndarray | None = None,
) -> np.ndarray:
    canvas = image_bgr.copy()
    for det in detections:
        pts = np.asarray(det.corners_px, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(canvas, [pts], True, (0, 230, 120), 2)
        c = np.asarray(det.center_px, dtype=np.int32)
        cv2.circle(canvas, (int(c[0]), int(c[1])), 4, (0, 180, 255), -1)
        cv2.putText(
            canvas,
            f"ID {det.marker_id}",
            (int(c[0]) + 6, int(c[1]) - 6),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )
    if body_estimates and intrinsics is not None and cam_from_world is not None:
        y_off = 24
        for side, est in body_estimates.items():
            if not getattr(est, "detected", False) or est.world_from_body is None:
                continue
            p_w = est.world_from_body[:3, 3]
            axis_len = 0.05
            world_pts = np.vstack(
                [
                    p_w,
                    p_w + est.world_from_body[:3, :3] @ np.array([axis_len, 0, 0]),
                    p_w + est.world_from_body[:3, :3] @ np.array([0, axis_len, 0]),
                    p_w + est.world_from_body[:3, :3] @ np.array([0, 0, axis_len]),
                ]
            )
            rvec, _ = cv2.Rodrigues(cam_from_world[:3, :3])
            tvec = cam_from_world[:3, 3].reshape(3, 1)
            proj, _ = cv2.projectPoints(
                world_pts, rvec, tvec, intrinsics.camera_matrix, intrinsics.distortion_coefficients
            )
            p2 = proj.reshape(-1, 2).astype(int)
            o = tuple(p2[0])
            cv2.line(canvas, o, tuple(p2[1]), (0, 0, 255), 2)
            cv2.line(canvas, o, tuple(p2[2]), (0, 255, 0), 2)
            cv2.line(canvas, o, tuple(p2[3]), (255, 100, 0), 2)
            rmse = getattr(est, "reprojection_rmse_px", None)
            cv2.putText(
                canvas,
                f"{side}: tags={est.visible_marker_ids} rmse={rmse:.2f}px" if rmse is not None else f"{side}",
                (10, y_off),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (120, 255, 180),
                2,
                cv2.LINE_AA,
            )
            y_off += 22
    return canvas


def _list_profiles(kind: str) -> list[dict[str, Any]]:
    from telegrip.mocopi.apriltag import MarkerBoardConfig

    d = _profile_dir(kind)
    items = []
    for p in sorted(d.glob("*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
        try:
            doc = json.loads(p.read_text(encoding="utf-8"))
            if kind == "boards":
                doc["table_sha256"] = MarkerBoardConfig.from_dict(doc).table_sha256()
        except (OSError, ValueError, KeyError, TypeError):
            continue
        items.append({"name": p.stem, "path": str(p), "meta": doc})
    return items


def _save_profile(kind: str, prefix: str, document: dict[str, Any]) -> Path:
    from telegrip.mocopi.dataset.gripper_bundle import write_new_json

    path = _profile_dir(kind) / f"{prefix}-{uuid.uuid4().hex[:12]}.json"
    write_new_json(path, document)
    return path


class BoardPathRequest(BaseModel):
    path: str | None = None


class BoardMountRequest(BaseModel):
    board_path: str | None = None
    top_id: int
    side_id: int
    fit: list[tuple[list[list[float]], list[list[float]]]] = Field(max_length=500)
    validation: list[tuple[list[list[float]], list[list[float]]]] = Field(max_length=500)


class BoardAnchorRequest(BaseModel):
    board_path: str | None = None
    side: Literal["left", "right"]
    marker_id: int
    size_mm: float | None = Field(default=None, gt=2.0, le=300.0)


class OpticalTcpRequest(BaseModel):
    side: Literal["left", "right"]
    board_path: str | None = None
    intrinsics_path: str
    extrinsics_path: str
    fit: list[list[list[float]]] = Field(max_length=500)
    validation: list[list[list[float]]] = Field(max_length=500)
    orientation_fit: list[tuple[list[list[float]], list[float]]] = Field(max_length=100)
    orientation_validation: list[tuple[list[list[float]], list[float]]] = Field(max_length=100)
    tcp_to_contact_m: list[float]
    fixture_description: str = Field(min_length=1, max_length=500)


class CadTcpRequest(BaseModel):
    side: Literal["left", "right"]
    board_path: str | None = None
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    fit: list[list[list[float]]] | None = Field(default=None, max_length=500)
    validation: list[list[list[float]]] | None = Field(default=None, max_length=500)
    tcp_to_contact_m: list[float] | None = None
    fixture_description: str = Field(
        default="CAD 既定座標（治具・XYZW 手入力なし）",
        min_length=1,
        max_length=500,
    )


class MeasuredTcpRequest(BaseModel):
    side: Literal["left", "right"]
    marker_id: int
    size_mm: float = Field(gt=2.0, le=300.0)
    face: Literal["outer_side", "top_camera", "inner_side", "bottom"] = "outer_side"
    sticker_rotation_deg: Literal[0, 90, 180, -90, 270] = 0
    tcp_in_marker_mm: list[float] = Field(min_length=3, max_length=3)
    board_path: str | None = None
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    measurement_note: str = Field(
        default="定規・ノギス実測 (タグ黒枠中心 → 可動指回転軸ピン中心)",
        min_length=1,
        max_length=500,
    )


class RigidPointPairs(BaseModel):
    fit_source_m: list[list[float]] = Field(max_length=500)
    fit_target_m: list[list[float]] = Field(max_length=500)
    validation_source_m: list[list[float]] = Field(max_length=500)
    validation_target_m: list[list[float]] = Field(max_length=500)


class MocopiRegistrationRequest(RigidPointPairs):
    reference_id: str = Field(min_length=1, max_length=128)
    board_path: str | None = None
    reference_description: str = Field(min_length=1, max_length=500)


class ImuMountRequest(BaseModel):
    side: Literal["left", "right"]
    fit_raw_dir: str
    validation_raw_dir: str
    stationary_profile_path: str
    board_path: str | None = None
    imu_lever_arm_m: list[float] = Field(min_length=3, max_length=3)


class ImuOrientationEvalRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    side: Literal["left", "right"] = "left"
    raw_dir: str
    imu_cal_path: str | None = None
    board_path: str | None = None
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    yaw_drift_threshold_deg: float = Field(5.0, ge=0.5, le=45.0)
    yaw_rmse_threshold_deg: float = Field(4.0, ge=0.5, le=45.0)


class TrackingProfileRequest(BaseModel):
    name: str = Field(min_length=1, max_length=80)
    files: dict[Literal["intrinsics_path", "extrinsics_path", "board_path", "base_registration_path",
                       "tcp_left_path", "tcp_right_path", "mocopi_registration_path", "imu_left_cal_path",
                       "imu_right_cal_path", "encoder_calibration_path"], str | None]


class EncoderProfileRequest(BaseModel):
    devices: dict[Literal["left", "right"], GripperDevice]
    view_mapping_path: str | None = None


_ENCODER_PROFILE_SCHEMA = "dual_scorpion.human_gripper.encoder_calibration.v1"


def _load_encoder_calibration(path: Path, config):
    from telegrip.mocopi.dataset.gripper_bundle import load_calibration, model_identity, signature

    doc = json.loads(path.read_text())
    if doc.get("schema") != _ENCODER_PROFILE_SCHEMA:
        return load_calibration(path, config)
    expected = doc.pop("calibration_id", None)
    if not expected or signature(doc) != expected or doc.get("robot") != model_identity(config):
        raise ValueError("Encoder profile was changed or uses a different With Camera model")
    return {**doc, "calibration_id": expected}


@router.post("/calibration/encoders/save")
def save_encoder_calibration(req: EncoderProfileRequest):
    from telegrip.mocopi.dataset.gripper_bundle import model_identity, signature
    from telegrip.mocopi.dataset.table_calibration import encoder_gripper

    if not req.devices:
        raise HTTPException(400, "Select a calibrated HumanGripper encoder in Hardware Setup first")
    cfg = _config()
    sides = {}
    try:
        for side, device in req.devices.items():
            if not device.sensor_id.strip() or not device.mount_id.strip():
                raise ValueError(f"Fill in the {side} encoder and mount identifiers")
            gripper, closed_count = encoder_gripper(cfg, side, _safe_path(device.motor_calibration),
                                                    _safe_path(req.view_mapping_path))
            sides[side] = {"sensor_id": device.sensor_id, "mount_id": device.mount_id, "gripper": gripper,
                           "nominal_closed_count": closed_count}
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(400, str(exc)) from exc
    doc = {"schema": _ENCODER_PROFILE_SCHEMA, "robot": model_identity(cfg), "sides": sides}
    doc["calibration_id"] = signature(doc)
    path = _save_profile("encoders", "encoders", doc)
    return {"path": str(path), "sides": list(sides), "calibration_id": doc["calibration_id"]}


@router.post("/calibration/profiles/save")
def save_tracking_profile(req: TrackingProfileRequest):
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        validate_vision_profile,
    )
    from telegrip.mocopi.dataset.gripper_bundle import digest, model_identity

    required = ("intrinsics_path", "extrinsics_path", "base_registration_path")
    if not all(req.files.get(key) for key in required):
        raise HTTPException(400, "Select calibrated camera intrinsics, Table World and Robot Base before saving")
    paths = {key: _safe_path(value) for key, value in req.files.items() if value}
    model = model_identity(_config())
    board = _load_board(req.files.get("board_path"))
    try:
        validate_vision_profile(CameraIntrinsics.load(paths["intrinsics_path"]),
                                HeadCameraExtrinsic.load(paths["extrinsics_path"]), board)
        base = json.loads(paths["base_registration_path"].read_text())
        if base.get("robot") != model or base.get("table_sha256") != board.table_sha256():
            raise ValueError("Robot Base registration has different model or table geometry")
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc
    document = {
        "schema": "dual_scorpion.tracking_profile.v1", "name": req.name.strip(),
        "robot": model, "board_sha256": board.content_sha256(), "table_sha256": board.table_sha256(),
        "files": {key: {"path": str(path), "sha256": digest(path)} for key, path in paths.items()},
        "imu_devices": _witmotion_settings().model_dump(), "created_at": datetime.now(UTC).isoformat(),
    }
    path = _save_profile("setups", "setup", document)
    return {"path": str(path), "profile": document}


@router.post("/calibration/profiles/load")
def load_tracking_profile(req: BoardPathRequest):
    from telegrip.mocopi.dataset.gripper_bundle import digest, model_identity

    if not req.path:
        raise HTTPException(400, "Select a calibration profile")
    doc = json.loads(_safe_path(req.path).read_text())
    if doc.get("schema") != "dual_scorpion.tracking_profile.v1" or doc.get("robot") != model_identity(_config()):
        raise HTTPException(400, "Calibration profile belongs to a different robot model")
    files = doc["files"]
    if any(digest(_safe_path(item["path"])) != item["sha256"] for item in files.values()):
        raise HTTPException(400, "Calibration profile files changed. Select current calibrations and save a new profile")
    if _load_board(files.get("board_path", {}).get("path")).content_sha256() != doc["board_sha256"]:
        raise HTTPException(400, "Default board size or layout changed. Select and calibrate the printed board")
    return {"files": {key: item["path"] for key, item in files.items()}}


class AprilTagGenerateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    board_path: str | None = None
    dpi: int = Field(300, ge=150, le=600)


class DetectFrameRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    session_id: str | None = None
    attempt: int | None = None
    frame_index: int = Field(0, ge=0)
    image_path: str | None = None
    camera: PhysicalCameraSettings | None = None
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    board_path: str | None = None
    calibration_side: Literal["left", "right"] | None = None
    calibration_step: Literal["anchor", "mount", "pose"] = "pose"
    fast: bool = False


class VisibilityCheckRequest(BaseModel):
    board_path: str | None = None
    intrinsics_path: str
    extrinsics_path: str
    camera: PhysicalCameraSettings
    active_sides: list[Literal["left", "right"]] = Field(min_length=1, max_length=2)


class IntrinsicsStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    name: str = Field("head_camera", pattern=r"^[\w.-]+$")
    board_type: Literal["charuco", "chessboard"] = "charuco"
    squares_x: int = Field(7, ge=3, le=20)
    squares_y: int = Field(5, ge=3, le=20)
    square_length_m: float = Field(0.030, gt=0.002, le=0.2)
    marker_length_m: float = Field(0.022, gt=0.001, le=0.18)
    camera_name: str = "head_camera"
    camera: PhysicalCameraSettings | None = None
    guided: bool = False


class IntrinsicsCaptureRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    image_path: str | None = None
    camera: PhysicalCameraSettings | None = None
    preview_only: bool = False


class IntrinsicsFinishRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    image_paths: list[str] | None = None
    max_reprojection_error_px: float = Field(1.5, gt=0.05, le=10.0)


class ExtrinsicsCalibrateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    name: str = Field("head_table_extrinsic", pattern=r"^[\w.-]+$")
    intrinsics_path: str
    board_path: str | None = None
    image_path: str | None = None
    session_id: str | None = None
    attempt: int | None = None
    frame_index: int = Field(0, ge=0)
    camera: PhysicalCameraSettings | None = None
    max_reprojection_error_px: float = Field(3.0, gt=0.1, le=20.0)


class VisibleTableLayoutRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    intrinsics_path: str
    board_path: str | None = None
    camera: PhysicalCameraSettings
    black_edge_mm: float | None = Field(None, ge=5.0, le=500.0)


class BaseRegistrationRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    name: str = Field("robot_base_table", pattern=r"^[\w.-]+$")
    table_origin_in_robot_base_m: list[float] | None = Field(None, min_length=3, max_length=3)
    table_yaw_deg: float = 0.0
    measurement_basis: str = Field(min_length=1, max_length=500)
    measured_points: RigidPointPairs | None = None
    board_path: str | None = None


class ImuProbeRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    source_type: Literal["udp", "serial", "jsonl", "wt901blecl"] = "udp"
    host: str = "0.0.0.0"
    port: int = Field(12360, ge=1024, le=65535)
    serial_port: str | None = None
    baudrate: int = Field(115200, ge=9600, le=2000000)
    jsonl_path: str | None = None
    duration_s: float = Field(1.0, ge=0.2, le=15.0)
    side: Literal["left", "right"] = "left"


class ConvertTakeRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    session_id: str | None = None
    attempt: int | None = None
    raw_dir: str | None = None
    tracking_mode: Literal[
        "mode_a_mocopi",
        "mode_b_mocopi_imu",
        "mode_c_apriltag",
        "mode_d_apriltag_imu",
        "mode_e_apriltag_imu_mocopi",
    ] = "mode_c_apriltag"
    ik_mode: Literal[
        "temporal-7dof",
        "trajectory-opt",
        "hand-6dof",
        "hand-6dof-upper-arm",
        "collision-aware",
        "position-only",
    ] = "trajectory-opt"
    tcp_offset_mode: Literal["existing_pivot", "optical_pivot", "cad", "marker", "manual", "zero_offset"] = "cad"
    filter_mode: Literal["raw", "eskf", "offline_smoother"] = "raw"
    manual_tcp_offset_m: list[float] | None = None
    active_sides: list[Literal["left", "right"]] = Field(default_factory=lambda: ["left", "right"])
    fps: int = Field(30, ge=1, le=60)
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    board_path: str | None = None
    base_registration_path: str | None = None
    tcp_left_path: str | None = None
    tcp_right_path: str | None = None
    mocopi_registration_path: str | None = None
    imu_left_cal_path: str | None = None
    imu_right_cal_path: str | None = None
    legacy_calibration_path: str | None = None
    encoder_calibration_path: str | None = None
    obstacles_path: str | None = None
    export_video: bool = True
    export_dataset_repo_id: str | None = None
    task: str = "Pick and place the cube"


class CompareModesRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    session_id: str | None = None
    attempt: int | None = None
    raw_dir: str | None = None
    tracking_modes: list[
        Literal[
            "mode_a_mocopi",
            "mode_b_mocopi_imu",
            "mode_c_apriltag",
            "mode_d_apriltag_imu",
            "mode_e_apriltag_imu_mocopi",
        ]
    ] = Field(default_factory=lambda: ["mode_a_mocopi", "mode_c_apriltag", "mode_d_apriltag_imu"])
    ik_modes: list[str] = Field(default_factory=lambda: ["hand-6dof", "temporal-7dof", "trajectory-opt"])
    tcp_offset_mode: Literal["existing_pivot", "optical_pivot", "cad", "marker", "manual", "zero_offset"] = "cad"
    filter_mode: Literal["raw", "eskf", "offline_smoother"] = "raw"
    manual_tcp_offset_m: list[float] | None = None
    active_sides: list[Literal["left", "right"]] = Field(default_factory=lambda: ["left", "right"])
    fps: int = Field(30, ge=1, le=60)
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    board_path: str | None = None
    base_registration_path: str | None = None
    tcp_left_path: str | None = None
    tcp_right_path: str | None = None
    mocopi_registration_path: str | None = None
    imu_left_cal_path: str | None = None
    imu_right_cal_path: str | None = None
    legacy_calibration_path: str | None = None
    encoder_calibration_path: str | None = None


class ExperimentEvalRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    experiment: Literal["A", "B", "C", "D", "E"]
    plan_path: str | None = None
    job_id: str | None = None
    side: Literal["left", "right"] = "left"
    axis: Literal["x", "y", "xy"] = "x"
    measured_distance_m: float | None = None
    tcp_to_fixed_point_m: list[float] | None = Field(None, min_length=3, max_length=3)


class ConversionJobRequest(BaseModel):
    options: ConvertTakeRequest
    all_saved_takes: bool = False
    capture_ids: list[str] = Field(default_factory=list, max_length=100)


class CaptureSelectionRequest(BaseModel):
    selection: Literal["accepted", "discarded", "pending"]


class CollectionTrial(BaseModel):
    attempt_id: str = Field(min_length=1, max_length=100)
    method: Literal["human_gripper", "leader"]
    picked: bool
    placed: bool
    valid_episode: bool
    duration_s: float = Field(gt=0, allow_inf_nan=False)


class CollectionEvalRequest(BaseModel):
    evidence: Literal["measured", "simulation"]
    trials: list[CollectionTrial] = Field(min_length=1, max_length=5000)
    setup_s: dict[Literal["human_gripper", "leader"], float] = Field(default_factory=dict)
    calibration_s: dict[Literal["human_gripper", "leader"], float] = Field(default_factory=dict)
    hardware_cost_jpy: dict[Literal["human_gripper", "leader"], float] = Field(default_factory=dict)


class MocopiCaptureSettings(BaseModel):
    host: str = "0.0.0.0"
    port: int = Field(12351, ge=1024, le=65535)
    source_ip: str | None = None
    reference_id: str = Field(min_length=1, max_length=128)


class DirectCaptureStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    repo_id: str = "local/apriltag-demo"
    task: str = "Pick and place the cube"
    tracking_mode: Literal["mode_c_apriltag", "mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi"] = "mode_c_apriltag"
    ik_mode: Literal["temporal-7dof", "trajectory-opt", "hand-6dof"] = "trajectory-opt"
    tcp_offset_mode: Literal["existing_pivot", "optical_pivot", "cad", "marker", "manual", "zero_offset"] = "optical_pivot"
    active_sides: list[Literal["left", "right"]] = Field(default_factory=lambda: ["left", "right"])
    fps: int = Field(30, ge=5, le=60)
    episode_time_s: float = Field(20.0, ge=1.0, le=600.0)
    camera: PhysicalCameraSettings
    intrinsics_path: str
    extrinsics_path: str
    board_path: str | None = None
    base_registration_path: str | None = None
    tcp_left_path: str | None = None
    tcp_right_path: str | None = None
    imu_source_type: Literal["none", "udp", "serial", "wt901blecl"] = "none"
    imu_host: str = "0.0.0.0"
    imu_port: int = 12360
    imu_serial_port: str | None = None
    imu_cal_path: str | None = None
    imu_left_cal_path: str | None = None
    imu_right_cal_path: str | None = None
    grippers: dict[Literal["left", "right"], GripperDevice] = Field(default_factory=dict)
    wrist_cameras: dict[Literal["left", "right"], PhysicalCameraSettings] = Field(default_factory=dict)
    encoder_calibration_path: str | None = None
    raw_only: bool = False
    export_dataset: bool = False
    mocopi: MocopiCaptureSettings | None = None
    mocopi_registration_path: str | None = None


class LiveMonitorStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    active_sides: list[Literal["left", "right"]] = Field(default_factory=lambda: ["left", "right"])
    camera: PhysicalCameraSettings | None = None
    wrist_cameras: dict[Literal["left", "right"], PhysicalCameraSettings] = Field(default_factory=dict)
    grippers: dict[Literal["left", "right"], GripperDevice] = Field(default_factory=dict)
    encoder_calibration_path: str | None = None
    intrinsics_path: str | None = None
    extrinsics_path: str | None = None
    board_path: str | None = None
    imu_source_type: Literal["none", "udp", "serial", "wt901blecl"] = "none"
    imu_host: str = "0.0.0.0"
    imu_port: int = Field(12360, ge=1024, le=65535)
    imu_serial_port: str | None = None
    mocopi: MocopiCaptureSettings | None = None


class WitMotionSettings(BaseModel):
    addresses: dict[Literal["left", "right"], str] = Field(default_factory=dict)
    rate_hz: Literal[10, 20, 50, 100, 200] = 100
    configure_rate: bool = False

    def validate_addresses(self):
        values = [value.strip().casefold() for value in self.addresses.values()]
        if any(not re.fullmatch(r"[0-9a-f:\-]{12,36}", value) for value in values):
            raise ValueError("Select BLE addresses or UUIDs from the scan results")
        if len(set(values)) != len(values):
            raise ValueError("Assign a different WT901BLECL to each side")


def _witmotion_settings() -> WitMotionSettings:
    path = PROFILES_DIR / "witmotion-devices.json"
    return WitMotionSettings.model_validate_json(path.read_text()) if path.is_file() else WitMotionSettings()


@router.get("/imu/witmotion/settings")
def get_witmotion_settings():
    return _witmotion_settings()


@router.post("/imu/witmotion/settings")
def save_witmotion_settings(req: WitMotionSettings):
    try:
        req.validate_addresses()
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    with _lock:
        PROFILES_DIR.mkdir(parents=True, exist_ok=True)
        temporary = PROFILES_DIR / f".witmotion-{uuid.uuid4().hex}.tmp"
        temporary.write_text(req.model_dump_json(indent=2) + "\n", encoding="utf-8")
        temporary.replace(PROFILES_DIR / "witmotion-devices.json")
    return req


@router.post("/imu/witmotion/scan")
async def scan_witmotion_devices():
    import importlib.util

    if importlib.util.find_spec("bleak") is None:
        raise HTTPException(
            503,
            "BLE ライブラリ bleak がインストールされていません。"
            " .venv で `uv pip install bleak==3.1.0` (または `uv sync --extra mocopi`) を実行してサーバーを再起動してください。",
        )
    from telegrip.mocopi.imu.witmotion import list_witmotion

    try:
        return {"devices": await list_witmotion()}
    except Exception as exc:
        raise HTTPException(
            503,
            f"WT901BLECL スキャン失敗: {exc}。PC の Bluetooth が ON か、センサーの青/赤 LED が点滅（他スマホと未接続）か確認してください。",
        ) from exc


def _open_witmotion(sides):
    import importlib.util

    if importlib.util.find_spec("bleak") is None:
        raise RuntimeError(
            "BLE ライブラリ bleak が見つかりません。.venv に bleak==3.1.0 をインストールして再起動してください。"
        )
    from telegrip.mocopi.imu.witmotion import WitMotionBleGroup

    settings = _witmotion_settings()
    if not sides or not set(sides) <= settings.addresses.keys():
        missing = [s for s in sides if s not in settings.addresses] or list(sides)
        raise ValueError(
            f"WT901BLECL の左右割り当てが未保存です（未設定: {', '.join(missing)}）。"
            "「3. 6軸 IMU」タブでスキャン→左右選択→「左右の割り当てを保存」を実行してください。"
        )
    return WitMotionBleGroup({side: settings.addresses[side] for side in sides}, rate_hz=settings.rate_hz,
                             configure_rate=settings.configure_rate)


@router.post("/imu/witmotion/test")
def test_witmotion_connections():
    sides = tuple(_witmotion_settings().addresses)
    try:
        source = _open_witmotion(sides)
    except (RuntimeError, ValueError) as exc:
        raise HTTPException(400, str(exc)) from exc
    try:
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            if all(row["received"] >= 50 for row in source.status().values()):
                break
            time.sleep(0.05)
        return {"sides": source.status(), "clock_source": "host_monotonic_receive"}
    finally:
        source.close()


@router.get("/state")
def get_tracking_state():
    import importlib.util

    from telegrip.mocopi.calibration_tcp import CAD_TCP_TO_CONTACT_M, CAD_TCP_TO_GRASP_BASE_M

    with _lock:
        active_monitor = next((m.id for m in _live_monitors.values() if m.active), None)
    return {
        "detector_backend": "opencv_aruco_tag36h11",
        "active_live_monitor_id": active_monitor,
        "witmotion_addresses": dict(_witmotion_settings().addresses),
        "bleak_available": importlib.util.find_spec("bleak") is not None,
        "cad_tcp_defaults": {
            side: {
                "tcp_to_contact_m": CAD_TCP_TO_CONTACT_M[side].tolist(),
                "tcp_to_grasp_m": CAD_TCP_TO_GRASP_BASE_M[side].tolist(),
            }
            for side in ("left", "right")
        },
        "profiles": {
            "intrinsics": _list_profiles("intrinsics"),
            "extrinsics": _list_profiles("extrinsics"),
            "imu": _list_profiles("imu"),
            "base": _list_profiles("base"),
            "boards": _list_profiles("boards"),
            "tcp": _list_profiles("tcp"),
            "mocopi_world": _list_profiles("mocopi-world"),
            "setups": _list_profiles("setups"),
            "encoders": _list_profiles("encoders"),
        },
        "tracking_modes": [
            {"id": "mode_a_mocopi", "label": "Mode A: Mocopi Only (Legacy Pivot)", "requires_mocopi": True},
            {"id": "mode_b_mocopi_imu", "label": "Mode B: Mocopi Position + IMU Orientation", "requires_mocopi": True},
            {"id": "mode_c_apriltag", "label": "Mode C: Head Camera + AprilTag (No Mocopi)", "requires_mocopi": False},
            {"id": "mode_d_apriltag_imu", "label": "Mode D: AprilTag + 6-axis IMU Fusion (No Mocopi)", "requires_mocopi": False},
            {"id": "mode_e_apriltag_imu_mocopi", "label": "Mode E: Hybrid (AprilTag + IMU + Mocopi Posture)", "requires_mocopi": True},
        ],
        "tcp_offset_modes": [
            {"id": "marker", "label": "Measured Tag-to-TCP (定規・ノギス実測 / 推奨)"},
            {"id": "cad", "label": "CAD Default (cad)"},
            {"id": "optical_pivot", "label": "Optical Pivot [開発中 / 実験用]"},
            {"id": "existing_pivot", "label": "Existing Pivot Calibration"},
            {"id": "zero_offset", "label": "Zero Offset (wrist origin)"},
            {"id": "manual", "label": "Manual Offset"},
        ],
        "ik_modes": [
            {"id": "trajectory-opt", "label": "trajectory-opt (7-DoF Min-Jerk + Collision Free · 推奨)"},
            {"id": "temporal-7dof", "label": "temporal-7dof (Temporal 7-DoF Continuity + Gimbal Guard)"},
            {"id": "hand-6dof", "label": "hand-6dof (Legacy Per-Frame)"},
            {"id": "hand-6dof-upper-arm", "label": "hand-6dof-upper-arm"},
            {"id": "collision-aware", "label": "collision-aware"},
            {"id": "position-only", "label": "position-only"},
        ],
    }


@router.post("/apriltag/generate")
def generate_apriltag_sheets(req: AprilTagGenerateRequest):
    from telegrip.mocopi.apriltag import generate_printable_pack

    job_id = uuid.uuid4().hex[:12]
    out_dir = _jobs_dir() / f"apriltags-{job_id}"
    board = _load_board(req.board_path)
    pack = generate_printable_pack(board, out_dir, dpi=req.dpi)
    rel_files = {}
    for k in ("board_config", "pdf"):
        v = pack.get(k)
        if isinstance(v, str) and Path(v).is_file():
            rel = Path(v).resolve().relative_to(out_dir.resolve())
            rel_files[k] = f"/mocopi-recording/tracking/artifacts/apriltags-{job_id}/{rel}"
    for k, v in (pack.get("charuco") or {}).items():
        if isinstance(v, str) and Path(v).is_file():
            rel = Path(v).resolve().relative_to(out_dir.resolve())
            rel_files[k] = f"/mocopi-recording/tracking/artifacts/apriltags-{job_id}/{rel}"
    if (out_dir / "manifest.json").is_file():
        rel_files["manifest"] = f"/mocopi-recording/tracking/artifacts/apriltags-{job_id}/manifest.json"
    marker_urls = []
    for row in pack.get("markers", []):
        png_rel = Path(row["png"]).resolve().relative_to(out_dir.resolve())
        svg_rel = Path(row["svg"]).resolve().relative_to(out_dir.resolve())
        marker_urls.append(
            {
                **row,
                "png_url": f"/mocopi-recording/tracking/artifacts/apriltags-{job_id}/{png_rel}",
                "svg_url": f"/mocopi-recording/tracking/artifacts/apriltags-{job_id}/{svg_rel}",
            }
        )
    return {
        "job_id": f"apriltags-{job_id}",
        "board_sha256": board.content_sha256(),
        "marker_count": len(marker_urls),
        "table_marker_ids": [m.marker_id for m in board.markers_for("world", only_enabled=True)],
        "files": pack,
        "urls": rel_files,
        "markers": marker_urls,
    }


@router.post("/apriltag/detect-frame")
def detect_apriltag_frame(req: DetectFrameRequest):
    from telegrip.mocopi.apriltag import AprilTagDetector, estimate_target_pose
    from telegrip.mocopi.apriltag.detector import solve_single_tag_pnp
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        monitor_camera_movement,
        validate_vision_profile,
    )
    from telegrip.mocopi.geometry import inverse

    if req.image_path:
        img = cv2.imread(str(_safe_path(req.image_path)))
        if img is None:
            raise HTTPException(400, f"Unreadable image: {req.image_path}")
        images = [img]
    elif req.session_id is not None and req.attempt is not None:
        raw = _resolve_raw_dir(req.session_id, req.attempt, None)
        cam_rows = [json.loads(line) for line in (raw / "camera.jsonl").read_text().splitlines() if line.strip()]
        idx = min(req.frame_index, len(cam_rows) - 1)
        img = cv2.imread(str(raw / cam_rows[idx]["file"]))
        if img is None:
            raise HTTPException(404, "Recorded camera frame missing")
        images = [img]
    elif req.calibration_side and not req.fast:
        images = _load_camera_frames(req.camera, 5, spacing_s=0.08)
    else:
        images = [_load_single_camera_frame(req.camera)]

    board = _load_board(req.board_path)
    detector = AprilTagDetector(family=board.family)
    specs = board.by_id(only_enabled=False)
    views = [(image, detector.detect(image)) for image in images]
    intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path)) if req.intrinsics_path else None
    ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path)) if req.extrinsics_path else None
    if intr is not None:
        try:
            _verify_uvc_calibration(intr, req.camera)
            intr.check_resolution(*images[0].shape[1::-1])
            if ext is not None:
                validate_vision_profile(intr, ext, board)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc

    def calibration_quality(view):
        _, detections = view
        matched = [d for d in detections
                   if d.marker_id in specs and specs[d.marker_id].target == req.calibration_side
                   and specs[d.marker_id].rigidity == "fixed_body"]
        usable = len(matched)
        table_ready = True
        if intr is not None and ext is not None and req.calibration_step != "mount":
            table = monitor_camera_movement(detections, ext, intr, board)
            table_ready = bool(table["table_markers_visible"] and not table["camera_moved"])
        if intr is not None and req.calibration_step == "mount":
            tags = (solve_single_tag_pnp(d, specs[d.marker_id].size_m, intr.camera_matrix,
                                          intr.distortion_coefficients) for d in matched)
            usable = sum(tag is not None and tag.ambiguity_ratio >= 1.8 and tag.reproj_rmse_px <= 1.0 for tag in tags)
        elif intr is not None and req.calibration_step == "pose":
            est = estimate_target_pose(req.calibration_side, detections, board, intr.camera_matrix,
                                       intr.distortion_coefficients)
            usable = int(est.detected and not est.single_marker_ambiguous
                         and est.reprojection_rmse_px is not None and est.reprojection_rmse_px <= 2.5)
        return table_ready and usable > 0, table_ready, usable, len(matched), max((d.min_edge_px for d in matched), default=0)

    img, dets = max(views, key=calibration_quality) if len(views) > 1 else views[0]
    body_ests = None
    est_payload = {}
    monitor = None
    cam_from_world = inverse(ext.world_from_cam) if ext is not None else None
    if intr is not None and ext is not None:
        monitor = monitor_camera_movement(dets, ext, intr, board)
        body_ests = {}
        for side in ("left", "right"):
            est = estimate_target_pose(
                side,
                dets,
                board,
                intr.camera_matrix,
                intr.distortion_coefficients,
                world_from_cam=ext.world_from_cam,
            )
            body_ests[side] = est
            est_payload[side] = {
                **est.to_dict(),
                "valid": est.detected and not monitor["camera_moved"],
                "world_xyz_m": est.world_from_body[:3, 3].tolist() if est.world_from_body is not None else None,
            }

    tag_rows = []
    detected_by_id: dict[int, dict[str, Any]] = {}
    for d in dets:
        spec = specs.get(d.marker_id)
        row: dict[str, Any] = {
            "marker_id": d.marker_id,
            "family": d.family,
            "center_px": d.center_px.tolist(),
            "min_edge_px": float(d.min_edge_px),
            "area_px2": float(d.area_px2),
            "detected": True,
            "target": spec.target if spec is not None else "unregistered",
            "rigidity": spec.rigidity if spec is not None else None,
            "enabled": bool(spec.enabled) if spec is not None else False,
            "size_mm": round(float(spec.size_m) * 1000.0, 1) if spec is not None else None,
            "pose_confidence": None,
        }
        if spec is not None and body_ests and spec.target in body_ests:
            est_target = body_ests[spec.target]
            if d.marker_id in est_target.visible_marker_ids:
                row["pose_confidence"] = round(float(est_target.confidence), 3)
            if d.marker_id in est_target.per_marker_reproj_px:
                row["body_reprojection_rmse_px"] = round(float(est_target.per_marker_reproj_px[d.marker_id]), 3)
        elif spec is not None and spec.target == "world" and monitor is not None:
            row["pose_confidence"] = 1.0 if not monitor["camera_moved"] else 0.0
        if spec is not None and intr is not None:
            tag = solve_single_tag_pnp(d, spec.size_m, intr.camera_matrix, intr.distortion_coefficients)
            if tag is not None:
                tf = tag.cam_from_marker
                cosine = -np.dot(tf[:3, 2], tf[:3, 3]) / np.linalg.norm(tf[:3, 3])
                row.update(
                    cam_from_marker=tf.tolist(),
                    reprojection_rmse_px=round(float(tag.reproj_rmse_px), 3),
                    ambiguity=tag.ambiguity_ratio < 1.8,
                    incidence_deg=round(float(np.rad2deg(np.arccos(np.clip(cosine, -1.0, 1.0)))), 2),
                )
        tag_rows.append(row)
        detected_by_id.setdefault(d.marker_id, row)

    marker_diagnostics = []
    for spec in sorted(board.markers, key=lambda item: (item.target, item.marker_id)):
        det_row = detected_by_id.get(spec.marker_id)
        marker_diagnostics.append({
            "marker_id": spec.marker_id,
            "target": spec.target,
            "rigidity": spec.rigidity,
            "enabled": bool(spec.enabled),
            "size_mm": round(float(spec.size_m) * 1000.0, 1),
            "detected": det_row is not None,
            "min_edge_px": round(float(det_row["min_edge_px"]), 1) if det_row is not None else None,
            "area_px2": round(float(det_row["area_px2"]), 1) if det_row is not None else None,
            "incidence_deg": det_row.get("incidence_deg") if det_row is not None else None,
            "reprojection_rmse_px": (
                det_row.get("body_reprojection_rmse_px", det_row.get("reprojection_rmse_px"))
                if det_row is not None
                else None
            ),
            "ambiguity": det_row.get("ambiguity") if det_row is not None else None,
            "pose_confidence": det_row.get("pose_confidence") if det_row is not None else None,
        })

    annotated = _draw_apriltag_overlay(img, dets, body_ests, intr, cam_from_world)
    job_id = f"detect-{uuid.uuid4().hex[:12]}"
    out_dir = _jobs_dir() / job_id
    out_dir.mkdir(parents=True, exist_ok=True)
    out_img = out_dir / "annotated.jpg"
    cv2.imwrite(str(out_img), annotated)

    housing_markers = {}
    housing_marker_sizes_mm = {}
    for side in ("left", "right"):
        # Configured housing tags can be selected even when excluded from the current tracking profile.
        fixed = [marker for marker in board.markers_for(side, only_enabled=False) if marker.rigidity == "fixed_body"]
        # In the housing frame the top face has the stronger upward normal.
        ordered = sorted(fixed, key=lambda marker: marker.body_from_marker[2, 2], reverse=True)
        housing_markers[side] = [marker.marker_id for marker in ordered]
        housing_marker_sizes_mm[side] = {str(marker.marker_id): round(float(marker.size_m) * 1000.0, 1) for marker in ordered}
    return {
        "backend": "opencv_aruco",
        "count": len(dets),
        "detections": tag_rows,
        "marker_diagnostics": marker_diagnostics,
        "housing_markers": housing_markers,
        "housing_marker_sizes_mm": housing_marker_sizes_mm,
        "body_estimates": est_payload,
        "camera_monitor": monitor,
        "annotated_url": f"/mocopi-recording/tracking/artifacts/{job_id}/annotated.jpg",
    }


@router.post("/apriltag/check-visibility")
def check_apriltag_visibility(req: VisibilityCheckRequest):
    from telegrip.mocopi.apriltag import AprilTagDetector, estimate_target_pose
    from telegrip.mocopi.apriltag.detector import solve_single_tag_pnp
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        monitor_camera_movement,
        validate_vision_profile,
    )

    board = _load_board(req.board_path)
    intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
    ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path))
    try:
        _verify_uvc_calibration(intr, req.camera)
        validate_vision_profile(intr, ext, board)
        detector = AprilTagDetector(family=board.family)
        sides = dict.fromkeys(req.active_sides)
        table_tags = board.markers_for("world", only_enabled=False)
        housing_tags = [m for side in sides for m in board.markers_for(side, only_enabled=False)
                        if m.rigidity == "fixed_body"]
        specs = {m.marker_id: m for m in [*table_tags, *housing_tags]}
        widths: dict[int, list[float]] = {mid: [] for mid in specs}
        incidences: dict[int, list[float]] = {mid: [] for mid in specs}
        reprojs: dict[int, list[float]] = {mid: [] for mid in specs}
        marker_confs: dict[int, list[float]] = {mid: [] for mid in specs}
        valid = {side: [] for side in sides}
        side_confs = {side: [] for side in sides}
        side_reprojs = {side: [] for side in sides}
        stamps = []
        table_verified_frames = 0
        camera_moved = False
        with closing(_iter_camera_frames(req.camera, 40, spacing_s=0.12)) as samples:
            for stamp, frame in samples:
                intr.check_resolution(*frame.shape[1::-1])
                detections = detector.detect(frame, allowed_ids=set(widths))
                occurrences = Counter(d.marker_id for d in detections)
                unique = [d for d in detections if occurrences[d.marker_id] == 1]
                single_reprojs: dict[int, float] = {}
                for det in unique:
                    widths[det.marker_id].append(det.min_edge_px)
                    spec = specs.get(det.marker_id)
                    if spec is not None:
                        tag = solve_single_tag_pnp(det, spec.size_m, intr.camera_matrix, intr.distortion_coefficients)
                        if tag is not None:
                            tf = tag.cam_from_marker
                            dist = float(np.linalg.norm(tf[:3, 3]))
                            if dist > 1e-6:
                                cosine = -float(np.dot(tf[:3, 2], tf[:3, 3])) / dist
                                incidences[det.marker_id].append(
                                    float(np.rad2deg(np.arccos(np.clip(cosine, -1.0, 1.0))))
                                )
                            single_reprojs[det.marker_id] = float(tag.reproj_rmse_px)
                monitor = monitor_camera_movement(unique, ext, intr, board)
                camera_moved |= monitor["camera_moved"]
                table_verified_frames += int(monitor["table_markers_visible"] > 0 and not camera_moved)
                for m in table_tags:
                    if m.marker_id in single_reprojs:
                        reprojs[m.marker_id].append(single_reprojs[m.marker_id])
                        marker_confs[m.marker_id].append(0.0 if camera_moved else 1.0)
                for side in sides:
                    est = estimate_target_pose(side, unique, board, intr.camera_matrix, intr.distortion_coefficients)
                    valid[side].append(est.detected and not camera_moved and
                                       not est.single_marker_ambiguous and est.confidence >= 0.45)
                    side_confs[side].append(float(est.confidence) if est.detected else 0.0)
                    if est.reprojection_rmse_px is not None:
                        side_reprojs[side].append(float(est.reprojection_rmse_px))
                    for m_id in est.visible_marker_ids:
                        if m_id in marker_confs:
                            marker_confs[m_id].append(float(est.confidence))
                        if m_id in est.per_marker_reproj_px:
                            reprojs[m_id].append(float(est.per_marker_reproj_px[m_id]))
                    for m in housing_tags:
                        if m.target == side and m.marker_id in single_reprojs and m.marker_id not in est.per_marker_reproj_px:
                            reprojs[m.marker_id].append(single_reprojs[m.marker_id])
                stamps.append(stamp)
    except (ValueError, cv2.error) as exc:
        raise HTTPException(400, str(exc)) from exc

    total_frames = len(stamps)

    def tag_row(m):
        values = widths[m.marker_id]
        incs = incidences[m.marker_id]
        reps = reprojs[m.marker_id]
        confs = marker_confs[m.marker_id]
        return {
            "id": m.marker_id,
            "target": m.target,
            "rigidity": m.rigidity,
            "size_mm": round(float(m.size_m) * 1000.0, 1),
            "enabled": m.enabled,
            "frames": len(values),
            "detection_rate": round(len(values) / total_frames, 4) if total_frames else 0.0,
            "median_short_edge_px": float(np.median(values)) if values else None,
            "median_incidence_deg": round(float(np.median(incs)), 2) if incs else None,
            "median_reprojection_rmse_px": round(float(np.median(reps)), 3) if reps else None,
            "mean_pose_confidence": round(float(np.mean(confs)), 3) if confs else None,
        }

    def side_row(side):
        elapsed_gaps = np.diff(stamps) if total_frames >= 2 else np.zeros(0, dtype=float)
        sample_interval = float(np.median(elapsed_gaps)) if len(elapsed_gaps) else 0.0
        longest = missing = 0.0
        for detected, duration in zip(valid[side], [*elapsed_gaps, sample_interval], strict=True):
            missing = 0.0 if detected else missing + duration
            longest = max(longest, missing)
        return {
            "valid_frames": sum(valid[side]),
            "detection_rate": round(sum(valid[side]) / total_frames, 4) if total_frames else 0.0,
            "longest_untracked_ms": round(longest * 1000),
            "mean_pose_confidence": round(float(np.mean(side_confs[side])), 3) if side_confs[side] else 0.0,
            "median_reprojection_rmse_px": round(float(np.median(side_reprojs[side])), 3) if side_reprojs[side] else None,
            "markers": [tag_row(m) for m in housing_tags if m.target == side],
        }

    duration_s = round(stamps[-1] - stamps[0], 2) if total_frames >= 2 else 0.0
    return {"frames": total_frames, "duration_s": duration_s,
            "table_verified_frames": table_verified_frames, "camera_moved": camera_moved,
            "table_markers": [tag_row(m) for m in table_tags],
            "sides": {side: side_row(side) for side in sides}}


@router.get("/calibration/boards/default")
def default_marker_board():
    return _load_board(None).to_dict()


@router.post("/calibration/boards/edit")
def load_marker_board(req: BoardPathRequest):
    return _load_board(req.path).to_dict()


@router.post("/calibration/boards/save")
def save_marker_board(document: dict[str, Any]):
    from telegrip.mocopi.apriltag import MarkerBoardConfig

    try:
        board = MarkerBoardConfig.from_dict(document)
    except (ValueError, TypeError, KeyError) as exc:
        raise HTTPException(400, f"Invalid marker board: {exc}") from exc
    path = _save_profile("boards", "layout", board.to_dict())
    return {"path": str(path), "board_sha256": board.content_sha256()}


@router.post("/calibration/boards/fit")
def calibrate_board_mount(req: BoardMountRequest):
    from telegrip.mocopi.calibration_vision import fit_board_mount

    board = _load_board(req.board_path)
    top, side = (board.by_id(only_enabled=False).get(marker_id) for marker_id in (req.top_id, req.side_id))
    if (not top or not side or top is side or top.target != side.target or
            top.rigidity != "fixed_body" or side.rigidity != "fixed_body"):
        raise HTTPException(400, "Select two different fixed housing markers on the same gripper")
    try:
        relative, metrics = fit_board_mount(req.fit, req.validation)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    side.body_from_marker = top.body_from_marker @ relative
    side.marker_from_tcp = None
    top.enabled = True
    side.enabled = True
    path = _save_profile("boards", f"{side.target}-mount", {**board.to_dict(), "mount_fit": metrics})
    return {"path": str(path), "metrics": metrics}


@router.post("/calibration/boards/use-anchor")
def select_housing_anchor(req: BoardAnchorRequest):
    board = _load_board(req.board_path)
    marker = board.by_id(only_enabled=False).get(req.marker_id)
    if marker is None or marker.target != req.side or marker.rigidity != "fixed_body":
        raise HTTPException(400, "選んだグリッパーの固定筐体タグを映してください。")
    # A single tag defines the repeatable body frame used to measure the TCP offset.
    if req.size_mm is not None:
        marker.size_m = float(req.size_mm) / 1000.0
    for candidate in board.markers_for(req.side, only_enabled=False):
        if candidate.rigidity == "fixed_body":
            candidate.enabled = candidate is marker
    path = _save_profile("boards", f"{req.side}-tag-{marker.marker_id}", board.to_dict())
    return {"path": str(path), "size_mm": round(float(marker.size_m) * 1000.0, 1)}


@router.post("/calibration/tcp/optical")
def calibrate_optical_tcp(req: OpticalTcpRequest):
    from telegrip.mocopi.calibration_tcp import build_tcp_tree
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        validate_vision_profile,
    )
    from telegrip.mocopi.dataset.gripper_bundle import model_identity
    from telegrip.mocopi.geometry import pose

    board = _load_board(req.board_path)
    intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
    ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path))
    if not req.fixture_description.strip():
        raise HTTPException(400, "Describe the physical orientation and contact reference")
    try:
        validate_vision_profile(intr, ext, board)
        orientation_pairs = tuple(np.asarray(values) for sweep in (req.orientation_fit, req.orientation_validation)
                                  for values in ([a for a, _ in sweep], [pose([0, 0, 0], q) for _, q in sweep]))
        tree = build_tcp_tree(req.side, "optical_pivot", board=board,
                              pivot_fit_poses=req.fit, pivot_val_poses=req.validation,
                              orientation_pairs=orientation_pairs, measured_tcp_to_contact_m=req.tcp_to_contact_m)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    document = {**tree.to_dict(), "board_sha256": board.gripper_sha256(req.side), "intrinsics_id": intr.calibration_id,
                "robot": model_identity(_config()), "fixture_description": req.fixture_description}
    path = _save_profile("tcp", req.side, document)
    return {"path": str(path), "metrics": tree.pivot_evaluation, "body_from_tcp": tree.body_from_tcp.tolist()}


@router.post("/calibration/tcp/cad")
def calibrate_cad_tcp(req: CadTcpRequest):
    from telegrip.mocopi.calibration_tcp import build_tcp_tree
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        validate_vision_profile,
    )
    from telegrip.mocopi.dataset.gripper_bundle import model_identity

    board = _load_board(req.board_path)
    intr = None
    if req.intrinsics_path and req.extrinsics_path:
        intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
        ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path))
        try:
            validate_vision_profile(intr, ext, board)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc
    elif req.intrinsics_path:
        intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))

    use_pivot = req.fit is not None or req.validation is not None
    if use_pivot and (not req.fit or not req.validation):
        raise HTTPException(400, "Pivot 計測を使う場合は推定用・検証用の両方のサンプルが必要です")
    try:
        tree = build_tcp_tree(
            req.side,
            "pivot" if use_pivot else "cad",
            board=board,
            pivot_fit_poses=req.fit if use_pivot else None,
            pivot_val_poses=req.validation if use_pivot else None,
            measured_tcp_to_contact_m=req.tcp_to_contact_m,
        )
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    document = {
        **tree.to_dict(),
        "board_sha256": board.gripper_sha256(req.side),
        "intrinsics_id": intr.calibration_id if intr is not None else None,
        "robot": model_identity(_config()),
        "fixture_description": req.fixture_description.strip(),
    }
    path = _save_profile("tcp", f"{req.side}-{tree.mode}", document)
    return {
        "path": str(path),
        "mode": tree.mode,
        "metrics": tree.pivot_evaluation,
        "body_from_tcp": tree.body_from_tcp.tolist(),
    }


@router.post("/calibration/tcp/measured")
def calibrate_measured_tcp(req: MeasuredTcpRequest):
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.apriltag.board_config import marker_frame_from_normal
    from telegrip.mocopi.calibration_tcp import build_tcp_tree
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        validate_vision_profile,
    )
    from telegrip.mocopi.dataset.gripper_bundle import model_identity
    from telegrip.mocopi.geometry import inverse, validate_pose

    board = _load_board(req.board_path)
    spec = board.by_id(only_enabled=False).get(req.marker_id)
    if spec is None or spec.target != req.side or spec.rigidity != "fixed_body":
        raise HTTPException(400, f"ID {req.marker_id} は {req.side} 側の固定筐体タグではありません")
    intr = None
    if req.intrinsics_path and req.extrinsics_path:
        intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
        ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path))
        try:
            validate_vision_profile(intr, ext, board)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc
    elif req.intrinsics_path:
        intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))

    vec_mm = np.asarray(req.tcp_in_marker_mm, dtype=float)
    if vec_mm.shape != (3,) or not np.isfinite(vec_mm).all():
        raise HTTPException(400, "タグ中心から TCP までの X, Y, Z (mm) を有限数値で入力してください")

    sign_x = 1.0 if req.side == "left" else -1.0
    if req.face == "outer_side":
        t_tcp_m0 = marker_frame_from_normal([0.0, 0.0, 0.0], [sign_x, 0.0, 0.0], [0.0, 0.0, 1.0])
    elif req.face == "inner_side":
        t_tcp_m0 = marker_frame_from_normal([0.0, 0.0, 0.0], [-sign_x, 0.0, 0.0], [0.0, 0.0, 1.0])
    elif req.face == "top_camera":
        t_tcp_m0 = marker_frame_from_normal([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0])
    else:
        t_tcp_m0 = marker_frame_from_normal([0.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0])

    # Clockwise rotation of the sticker viewed face-on (+Z_tag out) is -deg around +Z_tag.
    rz = np.eye(4, dtype=float)
    rz[:3, :3] = Rotation.from_euler("z", -float(req.sticker_rotation_deg), degrees=True).as_matrix()
    t_tcp_m_rot = validate_pose(t_tcp_m0 @ rz)

    marker_from_tcp = np.eye(4, dtype=float)
    marker_from_tcp[:3, :3] = t_tcp_m_rot[:3, :3].T
    marker_from_tcp[:3, 3] = vec_mm / 1000.0
    marker_from_tcp = validate_pose(marker_from_tcp)

    spec.size_m = float(req.size_mm) / 1000.0
    spec.marker_from_tcp = marker_from_tcp
    spec.body_from_marker = validate_pose(board.body_from_tcp[req.side] @ inverse(marker_from_tcp))
    for candidate in board.markers_for(req.side, only_enabled=False):
        if candidate.rigidity == "fixed_body":
            candidate.enabled = candidate is spec

    board_path = _save_profile("boards", f"{req.side}-measured-{req.marker_id}", board.to_dict())
    tree = build_tcp_tree(
        req.side,
        "marker",
        board=board,
        marker_id=req.marker_id,
        marker_from_tcp=marker_from_tcp,
    )
    metrics = {
        "mode": "marker_ruler_measured",
        "marker_id": req.marker_id,
        "size_mm": float(req.size_mm),
        "face": req.face,
        "sticker_rotation_deg": int(req.sticker_rotation_deg),
        "tcp_in_marker_mm": [float(v) for v in vec_mm.tolist()],
        "board_path": str(board_path),
    }
    document = {
        **tree.to_dict(),
        "marker_id": req.marker_id,
        "size_mm": float(req.size_mm),
        "face": req.face,
        "sticker_rotation_deg": int(req.sticker_rotation_deg),
        "tcp_in_marker_mm": [float(v) for v in vec_mm.tolist()],
        "board_path": str(board_path),
        "board_sha256": board.gripper_sha256(req.side),
        "intrinsics_id": intr.calibration_id if intr is not None else None,
        "robot": model_identity(_config()),
        "measurement_note": req.measurement_note.strip(),
        "metrics": metrics,
    }
    tcp_path = _save_profile("tcp", f"{req.side}-marker", document)
    return {
        "path": str(tcp_path),
        "board_path": str(board_path),
        "mode": "marker",
        "marker_id": req.marker_id,
        "size_mm": float(req.size_mm),
        "metrics": metrics,
        "body_from_tcp": tree.body_from_tcp.tolist(),
        "marker_from_tcp": marker_from_tcp.tolist(),
    }


@router.post("/calibration/mocopi/register")
def register_mocopi_world(req: MocopiRegistrationRequest):
    from telegrip.mocopi.dataset.gripper_calibration import fit_registration

    if not req.reference_description.strip() or not req.reference_id.strip():
        raise HTTPException(400, "Specify the mocopi World epoch and common physical point reference")
    try:
        transform, metrics = fit_registration(req.fit_source_m, req.fit_target_m, req.validation_source_m,
                                              req.validation_target_m, max_error_m=0.015)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    path = _save_profile("mocopi-world", "registration", {
        "schema": "dual_scorpion.table_from_mocopi.v1", "reference_id": req.reference_id.strip(),
        "reference_description": req.reference_description.strip(), "table_sha256": _load_board(req.board_path).table_sha256(),
        "table_from_mocopi": transform.tolist(), "metrics": metrics,
    })
    return {"path": str(path), "metrics": metrics}


@router.post("/calibration/intrinsics/start")
def start_intrinsics_calibration(req: IntrinsicsStartRequest):
    if req.board_type == "charuco" and req.marker_length_m >= req.square_length_m:
        raise HTTPException(400, "ChArUco marker size must be smaller than the checker square")
    if req.guided and (
        req.board_type != "charuco" or req.camera is None or not str(req.camera.device).strip()
        or (req.squares_x, req.squares_y, req.square_length_m, req.marker_length_m) != (7, 5, 0.030, 0.022)
    ):
        raise HTTPException(400, "Select a Head Camera to calibrate with the printed ChArUco sheet")
    sid = uuid.uuid4().hex[:16]
    save_dir = _jobs_dir() / f"intrinsics-{sid}"
    save_dir.mkdir(parents=True, exist_ok=True)
    with _lock:
        _intrinsics_sessions[sid] = {
            "id": sid,
            "req": req,
            "dir": save_dir,
            "images": [],
            "next_frame": 0,
            "views": [],
            "lock": threading.Lock(),
        }
    return {"session_id": sid, "captured": 0}


def _guided_intrinsics_ready(views) -> bool:
    from telegrip.mocopi.calibration_vision import MIN_CHARUCO_COVERAGE

    if len(views) < 6:
        return False
    centres = np.array([points.mean(axis=0) for _, points in views])
    return bool(np.linalg.norm(np.ptp(centres, axis=0)) >= MIN_CHARUCO_COVERAGE)


def _get_intrinsics_session(sid: str):
    with _lock:
        sess = _intrinsics_sessions.get(sid)
    if sess is None:
        raise HTTPException(404, "Unknown intrinsics calibration session")
    return sess


@router.post("/calibration/intrinsics/{sid}/capture")
def capture_intrinsics_frame(sid: str, req: IntrinsicsCaptureRequest):
    sess = _get_intrinsics_session(sid)
    with sess["lock"]:
        if req.image_path:
            img = cv2.imread(str(_safe_path(req.image_path)))
            if img is None:
                raise HTTPException(400, "Unreadable image")
        else:
            original = sess["req"].camera
            camera = req.camera or original
            if original is not None and _uvc_calibration_id(camera) != _uvc_calibration_id(original):
                raise HTTPException(400, "Head カメラの設定が変わりました。新しい校正を始めてください。")
            img = _load_single_camera_frame(camera)
            sess["req"].camera = camera
        return _record_intrinsics_frame(sess, img, req.preview_only)


@router.post("/calibration/intrinsics/{sid}/retake-last")
def retake_last_intrinsics_frame(sid: str):
    sess = _get_intrinsics_session(sid)
    with sess["lock"]:
        if not sess["req"].guided or not sess["images"]:
            raise HTTPException(409, "取り直せる写真がありません。")
        sess["images"].pop()
        sess["views"].pop()
        return {"captured": len(sess["images"])}


def _record_intrinsics_frame(sess, img, preview_only):
    from telegrip.mocopi.calibration_vision import MIN_CHARUCO_CORNERS, detect_charuco_board

    r = sess["req"]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    corners_found = 0
    vis = img.copy()
    view = None
    reason = None
    if r.board_type == "charuco":
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        board = cv2.aruco.CharucoBoard((r.squares_x, r.squares_y), r.square_length_m, r.marker_length_m, dictionary)
        det = cv2.aruco.CharucoDetector(board)
        c_corners, c_ids, m_corners, m_ids = detect_charuco_board(gray, board, det)
        corners_found = 0 if c_ids is None else len(c_ids)
        if m_ids is not None:
            cv2.aruco.drawDetectedMarkers(vis, m_corners, m_ids)
        if c_corners is not None and c_ids is not None:
            cv2.aruco.drawDetectedCornersCharuco(vis, c_corners, c_ids)
        if r.guided and corners_found >= MIN_CHARUCO_CORNERS:
            ids = c_ids.ravel()
            points = c_corners.reshape(-1, 2) / np.array(img.shape[1::-1])
            view = ids, points
            for old_ids, old_points in sess["views"]:
                common, current_idx, old_idx = np.intersect1d(ids, old_ids, return_indices=True)
                if len(common) >= MIN_CHARUCO_CORNERS:
                    distance = np.linalg.norm(points[current_idx] - old_points[old_idx], axis=1)
                    if np.sqrt(np.mean(distance**2)) < 0.025:
                        reason = "similar_view"
                        break
    else:
        ok, corners = cv2.findChessboardCorners(gray, (r.squares_x - 1, r.squares_y - 1))
        corners_found = len(corners) if ok and corners is not None else 0
        if ok:
            cv2.drawChessboardCorners(vis, (r.squares_x - 1, r.squares_y - 1), corners, ok)

    if corners_found < (MIN_CHARUCO_CORNERS if r.guided else 4):
        reason = "board_not_found" if corners_found == 0 else "too_few_corners"
    vis_path = sess["dir"] / f"vis-{uuid.uuid4().hex[:12]}.jpg"
    if not cv2.imwrite(str(vis_path), vis):
        raise HTTPException(500, "Could not save the camera preview")
    accepted = reason is None and not preview_only
    if accepted:
        raw_path = sess["dir"] / f"frame_{sess['next_frame']:03d}.png"
        if not cv2.imwrite(str(raw_path), img):
            raise HTTPException(500, "Could not save the calibration frame")
        sess["images"].append(str(raw_path))
        sess["next_frame"] += 1
        if view is not None:
            sess["views"].append(view)
    return {
        "session_id": sess["id"],
        "accepted": accepted,
        "corners_found": int(corners_found),
        "captured": len(sess["images"]),
        "reason": reason,
        "ready_to_finish": _guided_intrinsics_ready(sess["views"]) if r.guided else len(sess["images"]) >= 5,
        "preview_url": f"/mocopi-recording/tracking/artifacts/intrinsics-{sess['id']}/{vis_path.name}",
    }


@router.post("/calibration/intrinsics/{sid}/finish")
def finish_intrinsics_calibration(sid: str, req: IntrinsicsFinishRequest):
    from telegrip.mocopi.calibration_vision import calibrate_charuco_images, calibrate_checkerboard_images

    sess = _get_intrinsics_session(sid)
    with sess["lock"]:
        r = sess["req"]
        if r.guided and (req.image_paths or not _guided_intrinsics_ready(sess["views"])):
            raise HTTPException(400, "中央と端を含む、位置と角度の異なる写真を6枚以上撮影してください。")
        paths = [_safe_path(p) for p in req.image_paths] if req.image_paths else list(sess["images"])
    min_views = 6 if r.guided else 5
    if len(paths) < min_views:
        raise HTTPException(400, f"Need at least {min_views} valid calibration captures, have {len(paths)}")
    imgs = [cv2.imread(str(p)) for p in paths]
    if any(im is None for im in imgs):
        raise HTTPException(400, "One or more calibration images could not be read")
    try:
        camera_id = _uvc_calibration_id(r.camera) if r.camera else r.camera_name
        if r.board_type == "charuco":
            intr = calibrate_charuco_images(
                imgs,
                squares_x=r.squares_x,
                squares_y=r.squares_y,
                square_length_m=r.square_length_m,
                marker_length_m=r.marker_length_m,
                camera_device_id=camera_id,
                max_rms_px=min(req.max_reprojection_error_px, 1.0) if r.guided else req.max_reprojection_error_px,
                min_views=min_views,
            )
        else:
            intr = calibrate_checkerboard_images(
                imgs,
                board_inner_corners=(r.squares_x - 1, r.squares_y - 1),
                square_m=r.square_length_m,
                camera_device_id=camera_id,
                max_rms_px=req.max_reprojection_error_px,
                min_views=min(len(imgs), 5),
            )
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    if r.board_type == "charuco" and not req.image_paths:
        intr.board_spec["calibration_capture_id"] = sid
        intr.board_spec["calibration_frames"] = [Path(path).name for path in paths]
    out_path = _profile_dir("intrinsics") / f"{r.name}_{intr.calibration_id}.json"
    intr.save(out_path)
    return {
        "path": str(out_path),
        "calibration_id": intr.calibration_id,
        "reprojection_error_px": intr.reprojection_error_px,
        "image_size_wh": list(intr.resolution),
        "camera_matrix": intr.camera_matrix.tolist(),
        "distortion_coefficients": intr.distortion_coefficients.tolist(),
    }


def _save_head_extrinsic_result(img, intr, board, ext, name, *, anchor_id=None):
    from telegrip.mocopi.apriltag import AprilTagDetector

    annotated = _draw_apriltag_overlay(img, AprilTagDetector(family=board.family).detect(img))
    if anchor_id is not None:
        rvec = cv2.Rodrigues(ext.cam_from_world[:3, :3])[0]
        cv2.drawFrameAxes(annotated, intr.camera_matrix, intr.distortion_coefficients, rvec,
                          ext.cam_from_world[:3, 3], 0.05)
    job_id = f"ext-{uuid.uuid4().hex[:10]}"
    out_dir = _jobs_dir() / job_id
    out_dir.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(out_dir / "extrinsic_check.jpg"), annotated):
        raise HTTPException(500, "机タグのプレビュー画像を保存できませんでした。")

    result = {
        "path": str(_save_profile("extrinsics", name, ext.to_dict())),
        "reprojection_error_px": ext.reprojection_rmse_px,
        "detected_table_markers": ext.visible_table_marker_ids,
        "camera_world_xyz_m": ext.world_from_cam[:3, 3].tolist(),
        "cam_from_world": ext.cam_from_world.tolist(),
        "preview_url": f"/mocopi-recording/tracking/artifacts/{job_id}/extrinsic_check.jpg",
    }
    if anchor_id is not None:
        result["board_path"] = str(_save_profile("boards", "optical-table", board.to_dict()))
        result["reference_marker_id"] = anchor_id
    return result


def _find_camera_calibration_images(intrinsics):
    from telegrip.mocopi.calibration_vision import calibrate_charuco_images

    spec = intrinsics.board_spec
    count = spec.get("accepted_views")
    if spec.get("type") != "charuco" or not isinstance(count, int) or count < 6:
        return None
    capture_id = spec.get("calibration_capture_id")
    frame_names = spec.get("calibration_frames")
    if frame_names is not None and (
        not isinstance(frame_names, list) or len(frame_names) < count or any(
            not isinstance(name, str) or not re.fullmatch(r"frame_\d{3,}\.png", name) for name in frame_names
        )
    ):
        return None
    if isinstance(capture_id, str) and re.fullmatch(r"[a-f0-9]{16}", capture_id):
        directories = [_jobs_dir() / f"intrinsics-{capture_id}"]
    else:
        capture_id = None
        directories = sorted(_jobs_dir().glob("intrinsics-*"), key=lambda path: path.stat().st_mtime, reverse=True)

    for directory in directories:
        paths = ([directory / name for name in frame_names] if capture_id and frame_names is not None
                 else sorted(directory.glob("frame_*.png"))[:count])
        if len(paths) < count:
            continue
        images = [cv2.imread(str(path)) for path in paths]
        if any(image is None or image.shape[1::-1] != intrinsics.resolution for image in images):
            continue
        if capture_id:
            return images, capture_id

        # Profiles recorded by older LeLab versions are matched by replaying their calibration.
        try:
            reference = calibrate_charuco_images(
                images, squares_x=spec["squares"][0], squares_y=spec["squares"][1],
                square_length_m=spec["square_length_m"], marker_length_m=spec["marker_length_m"],
                family=spec["family"], camera_device_id=intrinsics.camera_device_id,
                min_views=count,
            )
        except (KeyError, ValueError, cv2.error):
            continue
        if np.allclose(reference.camera_matrix, intrinsics.camera_matrix, rtol=1e-6, atol=1e-6) and np.allclose(
            reference.distortion_coefficients, intrinsics.distortion_coefficients, rtol=1e-6, atol=1e-6
        ):
            return images, directory.name.removeprefix("intrinsics-")
    return None


@router.post("/calibration/extrinsics/fit-visible-table")
def calibrate_visible_table_layout(req: VisibleTableLayoutRequest):
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        TableProjectionError,
        fit_visible_table_layout,
    )

    intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
    board = _load_board(req.board_path)
    refined_path = None
    try:
        _verify_uvc_calibration(intr, req.camera)
        frames = _load_camera_frames(req.camera, 10, spacing_s=0.10)
        black_edge_m = req.black_edge_mm / 1000 if req.black_edge_mm is not None else None
        options = (frames, intr, board, black_edge_m)
        try:
            layout, ext, anchor_id, fit_index, validated_intr = fit_visible_table_layout(*options)
        except TableProjectionError:
            paper = _find_camera_calibration_images(intr)
            if paper is None:
                raise
            paper_images, capture_id = paper
            layout, ext, anchor_id, fit_index, validated_intr = fit_visible_table_layout(*options, paper_images=paper_images)
            validated_intr.board_spec["calibration_capture_id"] = capture_id
            refined_path = _save_profile("intrinsics", "head_camera_table", validated_intr.to_dict())
    except (ValueError, cv2.error) as exc:
        raise HTTPException(400, str(exc)) from exc
    result = _save_head_extrinsic_result(
        frames[fit_index], validated_intr, layout, ext, "head_table_measured", anchor_id=anchor_id
    )
    result["black_edge_sizes_mm"] = sorted({round(marker.size_m * 1000, 3) for marker in layout.markers_for("world")})
    if refined_path:
        result["intrinsics_path"] = str(refined_path)
    return result


@router.post("/calibration/extrinsics/calibrate")
def calibrate_head_extrinsic(req: ExtrinsicsCalibrateRequest):
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        calibrate_head_camera_extrinsic,
    )
    intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
    board = _load_board(req.board_path)
    try:
        _verify_uvc_calibration(intr, req.camera)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    if req.image_path:
        img = cv2.imread(str(_safe_path(req.image_path)))
        if img is None:
            raise HTTPException(400, "Unreadable image")
    elif req.session_id is not None and req.attempt is not None:
        raw = _resolve_raw_dir(req.session_id, req.attempt, None)
        cam_rows = [json.loads(line) for line in (raw / "camera.jsonl").read_text().splitlines() if line.strip()]
        idx = min(req.frame_index, len(cam_rows) - 1)
        img = cv2.imread(str(raw / cam_rows[idx]["file"]))
    else:
        img = _load_single_camera_frame(req.camera)

    try:
        ext = calibrate_head_camera_extrinsic(
            [img],
            intr,
            board,
            max_reproj_px=req.max_reprojection_error_px,
        )
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc

    return _save_head_extrinsic_result(img, intr, board, ext, req.name)


@router.post("/calibration/base/register")
def register_robot_base_api(req: BaseRegistrationRequest):
    from telegrip.mocopi.calibration_vision import (
        register_robot_base_from_points,
        register_robot_base_from_table_layout,
    )
    from telegrip.mocopi.dataset.gripper_bundle import model_identity

    try:
        if req.measured_points is not None:
            points = req.measured_points
            reg = register_robot_base_from_points(points.fit_source_m, points.fit_target_m,
                                                  points.validation_source_m, points.validation_target_m)
        elif req.table_origin_in_robot_base_m is not None:
            reg = register_robot_base_from_table_layout(table_origin_in_robot_base_m=req.table_origin_in_robot_base_m,
                                                       table_yaw_deg=req.table_yaw_deg,
                                                       measurement_basis=req.measurement_basis)
        else:
            raise ValueError("Enter measured Robot Base coordinates or fit and validation reference points")
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    out = _save_profile("base", req.name, {
        **reg.to_dict(), "robot": model_identity(_config()), "table_sha256": _load_board(req.board_path).table_sha256(),
        "measurement_basis": req.measurement_basis,
    })
    return {
        "path": str(out),
        "method": reg.method,
        "robot_from_world": reg.robot_from_world.tolist(),
        "metrics": reg.metrics,
    }


def _read_imu_samples(req: ImuProbeRequest, min_duration_s: float | None = None):
    from telegrip.mocopi.imu import GripperImuSample, RecordedImuAdapter, SerialImuAdapter, UdpImuAdapter

    dur = req.duration_s if min_duration_s is None else max(req.duration_s, min_duration_s)
    if req.source_type == "jsonl":
        p = _safe_path(req.jsonl_path)
        adapter = RecordedImuAdapter(p, req.side)
        samples = adapter.read_batch()
        adapter.close()
        return samples
    if req.source_type == "wt901blecl":
        try:
            adapter = _open_witmotion((req.side,))
        except (RuntimeError, ValueError) as exc:
            raise HTTPException(400, str(exc)) from exc
        startup_deadline = time.monotonic() + 12.0
        while time.monotonic() < startup_deadline and not adapter.status()[req.side]["received"]:
            time.sleep(0.05)
        adapter.read_batch()
    elif req.source_type == "serial":
        if not req.serial_port:
            raise HTTPException(400, "Specify serial_port")
        adapter = SerialImuAdapter(req.side, port=req.serial_port, baudrate=req.baudrate)
    else:
        adapter = UdpImuAdapter(req.side, host=req.host, port=req.port)
    samples: list[GripperImuSample] = []
    end = time.monotonic() + dur
    try:
        while time.monotonic() < end:
            samples.extend(adapter.read_batch())
            time.sleep(0.01)
    finally:
        adapter.close()
    return samples


@router.post("/imu/probe")
def probe_imu(req: ImuProbeRequest):
    samples = _read_imu_samples(req)
    if not samples:
        return {"connected": False, "count": 0, "hz": 0.0, "latest": None}
    dur = max(samples[-1].timestamp_s - samples[0].timestamp_s, 1e-3)
    last = samples[-1]
    return {
        "connected": True,
        "count": len(samples),
        "hz": round((len(samples) - 1) / dur, 1),
        "latest": {
            "timestamp_s": last.timestamp_s,
            "accel_mps2": last.accel_mps2.tolist() if last.accel_mps2 is not None else None,
            "gyro_rads": last.gyro_rads.tolist() if last.gyro_rads is not None else None,
            "quat_xyzw": last.orientation_xyzw.tolist() if last.orientation_xyzw is not None else None,
        },
    }


@router.post("/imu/calibrate-stationary")
def calibrate_imu_stationary_api(req: ImuProbeRequest):
    from telegrip.mocopi.imu import ImuCalibration, calibrate_stationary_imu

    samples = _read_imu_samples(req, min_duration_s=2.0)
    try:
        st = calibrate_stationary_imu(samples)
    except ValueError as exc:
        raise HTTPException(400, str(exc)) from exc
    cal = ImuCalibration(
        side=req.side,
        gyro_bias_rads=st["gyro_bias_rads"],
        accel_bias_mps2=st["accel_bias_mps2"],
        gravity_aligned_from_imu=st["gravity_aligned_from_imu"],
        body_from_imu=np.eye(4, dtype=float),
        camera_to_imu_offset_s=0.0,
        metrics={
            "gyro_noise_std_rads": st["gyro_noise_std_rads"],
            "accel_norm_mps2": st["accel_norm_mps2"],
            "samples": st["samples"],
            "device_address": _witmotion_settings().addresses.get(req.side) if req.source_type == "wt901blecl" else None,
        },
        calibrated_at=datetime.now(UTC).isoformat(),
        valid=False,
    )
    out = _save_profile("imu", f"imu-{req.side}-bias", cal.to_dict())
    return {
        "path": str(out),
        "side": req.side,
        "sample_count": int(st["samples"]),
        "gyro_bias_rads": st["gyro_bias_rads"].tolist(),
        "gravity_norm_mps2": float(st["accel_norm_mps2"]),
        "gyro_noise_std_rads": float(st["gyro_noise_std_rads"]),
    }


@router.post("/imu/calibrate-mount")
def calibrate_imu_mount(req: ImuMountRequest):
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.dataset.session import _read_rows
    from telegrip.mocopi.imu import ImuCalibration, RecordedImuAdapter, calibrate_imu_extrinsic_and_clock
    from telegrip.mocopi.sync import validate_camera_imu_sync

    fit, check = _safe_path(req.fit_raw_dir), _safe_path(req.validation_raw_dir)
    if fit == check:
        raise HTTPException(400, "Use two distinct raw captures with different dynamic rotation sweeps")
    board_hash = _load_board(req.board_path).content_sha256()
    stationary = ImuCalibration.load(_safe_path(req.stationary_profile_path))
    if stationary.side != req.side or stationary.metrics.get("samples", 0) < 20:
        raise HTTPException(400, "Select the stationary bias profile for this gripper")
    expected_device = stationary.metrics.get("device_address")
    bias = {key: getattr(stationary, key) for key in ("gyro_bias_rads", "accel_bias_mps2", "gravity_aligned_from_imu")}

    def solve(directory):
        meta = json.loads((directory / "session.json").read_text())
        address = meta.get("imu_devices", {}).get(req.side, {}).get("address")
        if meta.get("status") != "complete" or meta.get("board_sha256") != board_hash or address != expected_device:
            raise ValueError("Dynamic capture must match the selected gripper board and stationary IMU device")
        rows, _ = _read_rows(directory / "apriltag.jsonl")
        if any(row["camera_monitor"]["camera_moved"] for row in rows):
            raise ValueError("Head Camera moved during IMU calibration")
        evidence = [(row["timestamp_s"], row["poses"][req.side]["world_from_body"]) for row in rows
                    if row["poses"][req.side]["detected"] and not row["poses"][req.side]["single_marker_ambiguous"]
                    and row["poses"][req.side]["reprojection_rmse_px"] <= 1.0]
        if not evidence:
            raise ValueError("No reliable optical poses. Rotate both housing markers through the camera view")
        times, poses = zip(*evidence, strict=True)
        imu_path = directory / f"imu_{req.side}.jsonl"
        if not imu_path.is_file():
            imu_path = directory / "imu.jsonl"
        samples = RecordedImuAdapter(imu_path, req.side).read_batch()
        cal = calibrate_imu_extrinsic_and_clock(req.side, bias, samples, np.asarray(times), list(map(np.asarray, poses)),
                                                imu_lever_arm_in_body_m=req.imu_lever_arm_m)
        sync = validate_camera_imu_sync(np.asarray(times), samples, clock_offset_s=cal.camera_to_imu_offset_s)
        if not sync["passes"] or (cal.metrics.get("sync_correlation") or 0.0) < 0.5:
            raise ValueError("Camera and IMU timing is ambiguous. Vary rotation speed and repeat the capture")
        return cal

    try:
        calibration, validation = solve(fit), solve(check)
        angle = float(np.rad2deg(Rotation.from_matrix(
            calibration.body_from_imu[:3, :3].T @ validation.body_from_imu[:3, :3]).magnitude()))
        delta = abs(calibration.camera_to_imu_offset_s - validation.camera_to_imu_offset_s)
        if angle > 5.0 or delta > 0.03:
            raise ValueError(f"Independent IMU calibration differs by {angle:.1f}° / {delta * 1000:.1f} ms")
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(400, str(exc)) from exc
    calibration.metrics.update(board_sha256=board_hash, device_address=expected_device,
                               repeat_angle_deg=angle, repeat_time_s=delta, lever_arm_source="measured")
    path = _save_profile("imu", f"imu-{req.side}-mount", calibration.to_dict())
    return {"path": str(path), "metrics": calibration.metrics}


@router.post("/imu/compare-orientations")
def compare_imu_orientations_api(req: ImuOrientationEvalRequest):
    from telegrip.mocopi.apriltag import AprilTagDetector, estimate_target_pose
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        monitor_camera_movement,
        validate_vision_profile,
    )
    from telegrip.mocopi.dataset.gripper_bundle import write_new_json
    from telegrip.mocopi.dataset.session import _read_rows
    from telegrip.mocopi.imu import (
        ImuCalibration,
        RecordedImuAdapter,
        evaluate_imu_orientation_and_magnetic_interference,
    )

    directory = _safe_path(req.raw_dir)
    assert directory is not None
    try:
        manifest_path = directory / "session.json"
        if not manifest_path.is_file():
            raise ValueError("Missing session.json in selected raw directory")
        meta = json.loads(manifest_path.read_text(encoding="utf-8"))
        if meta.get("status") != "complete":
            raise ValueError("Select a completed raw take before comparing IMU orientations")

        imu_cal = ImuCalibration.load(_safe_path(req.imu_cal_path)) if req.imu_cal_path else None
        if imu_cal is not None and imu_cal.side != req.side:
            raise ValueError(f"Selected IMU calibration is for {imu_cal.side}, expected {req.side}")

        imu_path = directory / f"imu_{req.side}.jsonl"
        if not imu_path.is_file():
            imu_path = directory / "imu.jsonl"
        if not imu_path.is_file():
            raise ValueError(f"No recorded IMU stream found in {directory}")
        samples = RecordedImuAdapter(imu_path, req.side).read_batch()

        evidence: list[tuple[float, Any]] = []
        board = _load_board(req.board_path) if req.board_path else None
        use_stored_tags = (
            (directory / "apriltag.jsonl").is_file()
            and req.intrinsics_path is None
            and req.extrinsics_path is None
            and (board is None or board.content_sha256() == meta.get("board_sha256"))
        )
        if use_stored_tags:
            rows, _ = _read_rows(directory / "apriltag.jsonl")
            if any(row.get("camera_monitor", {}).get("camera_moved") for row in rows):
                raise ValueError("Head Camera moved during this raw capture")
            evidence = [
                (row["timestamp_s"], row["poses"][req.side]["world_from_body"])
                for row in rows
                if row.get("poses", {}).get(req.side, {}).get("detected")
                and not row["poses"][req.side].get("single_marker_ambiguous")
                and row["poses"][req.side].get("world_from_body") is not None
            ]
        elif (directory / "camera.jsonl").is_file() and req.intrinsics_path and req.extrinsics_path:
            board_eval = board or _load_board(None)
            intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
            ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path))
            validate_vision_profile(intr, ext, board_eval)
            detector = AprilTagDetector(family=board_eval.family)
            cam_rows, _ = _read_rows(directory / "camera.jsonl")
            for idx, cam_row in enumerate(cam_rows):
                img = cv2.imread(str(directory / cam_row["file"]))
                if img is None:
                    continue
                if idx == 0:
                    intr.check_resolution(*img.shape[1::-1])
                dets = detector.detect(img)
                mon = monitor_camera_movement(dets, ext, intr, board_eval)
                if mon["camera_moved"]:
                    raise ValueError("Head Camera moved during this raw capture")
                est = estimate_target_pose(
                    req.side,
                    dets,
                    board_eval,
                    intr.camera_matrix,
                    intr.distortion_coefficients,
                    world_from_cam=ext.world_from_cam,
                )
                if est.detected and not est.single_marker_ambiguous and est.world_from_body is not None:
                    evidence.append((float(cam_row["timestamp_s"]), est.world_from_body))
        elif (directory / "apriltag.jsonl").is_file():
            rows, _ = _read_rows(directory / "apriltag.jsonl")
            evidence = [
                (row["timestamp_s"], row["poses"][req.side]["world_from_body"])
                for row in rows
                if row.get("poses", {}).get(req.side, {}).get("detected")
                and not row["poses"][req.side].get("single_marker_ambiguous")
                and row["poses"][req.side].get("world_from_body") is not None
            ]
        else:
            raise ValueError("Provide intrinsics + extrinsics or capture apriltag.jsonl first")

        if len(evidence) < 2:
            raise ValueError(f"Insufficient reliable AprilTag poses for {req.side} gripper in this take")
        times, poses = zip(*evidence, strict=True)
        report = evaluate_imu_orientation_and_magnetic_interference(
            req.side,
            samples,
            np.asarray(times, dtype=float),
            np.asarray(poses, dtype=float),
            imu_calibration=imu_cal,
            yaw_drift_threshold_deg=req.yaw_drift_threshold_deg,
            yaw_rmse_threshold_deg=req.yaw_rmse_threshold_deg,
        )
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(400, str(exc)) from exc

    job_id = f"imueval-{uuid.uuid4().hex[:12]}"
    report["raw_dir"] = str(directory)
    report["report_url"] = f"/mocopi-recording/tracking/artifacts/{job_id}/orientation_eval.json"
    write_new_json(_jobs_dir() / job_id / "orientation_eval.json", report)
    return report


class _CameraFrames(Sequence):
    def __init__(self, raw_dir, rows):
        self.raw_dir, self.rows = raw_dir.resolve(), rows

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, index):
        row = self.rows[index]
        path = (self.raw_dir / row["file"]).resolve()
        if not path.is_relative_to(self.raw_dir) or not path.is_file():
            raise ValueError(f"Missing or invalid camera frame {row['file']}")
        frame = cv2.imread(str(path))
        if frame is None:
            raise ValueError(f"Unreadable camera frame {row['file']}")
        return frame


def _load_raw_take_inputs(raw_dir: Path, active_sides: tuple[str, ...], encoder_calibration=None):
    from telegrip.mocopi.dataset.gripper_calibration import interpolate_pose, interval, map_gripper
    from telegrip.mocopi.dataset.session import _read_rows
    from telegrip.mocopi.imu import RecordedImuAdapter

    meta = json.loads((raw_dir / "session.json").read_text(encoding="utf-8"))
    if meta.get("status") != "complete" or meta.get("source") not in ("real", "fake"):
        raise ValueError("Select a completed take that declares its raw sensor source")
    usable_end_s = meta.get("usable_end_s") if meta.get("trim_end_s", 0) else None
    cam_rows, cam_times = _read_rows(raw_dir / "camera.jsonl", usable_end_s)
    images = _CameraFrames(raw_dir, cam_rows)
    gap = float(_config()["tracking"]["max_pair_dt_s"])

    # Optional mocopi bones synced per camera frame
    mocopi_per_frame = None
    if (raw_dir / "mocopi.jsonl").is_file():
        m_rows, m_times = _read_rows(raw_dir / "mocopi.jsonl")
        mocopi_per_frame = []
        for t in cam_times:
            try:
                a, b, alpha = interval(m_times, t, gap)
            except ValueError:
                mocopi_per_frame.append({})
                continue
            one, two = m_rows[a]["bones"], m_rows[b]["bones"]
            mocopi_per_frame.append({key: interpolate_pose(one[key], two[key], alpha) for key in one.keys() & two.keys()})

    # Optional IMU stream
    imu_samples = {}
    for s in active_sides:
        imu_file = raw_dir / f"imu_{s}.jsonl"
        if imu_file.is_file():
            ad = RecordedImuAdapter(imu_file, s)
            imu_samples[s] = ad.read_batch()
            ad.close()
        elif (raw_dir / "imu.jsonl").is_file():
            ad = RecordedImuAdapter(raw_dir / "imu.jsonl", s)
            imu_samples[s] = ad.read_batch()
            ad.close()

    jaw_deg = {}
    if encoder_calibration is not None:
        for s in active_sides:
            profile = encoder_calibration.get("sides", {}).get(s)
            name = f"gripper_{s}"
            g_file = raw_dir / f"{name}.jsonl"
            if profile is None or not g_file.is_file():
                continue
            stream = meta.get("accessories", {}).get(name, {})
            if (any(stream.get(key) != profile[key] for key in ("sensor_id", "mount_id"))
                    or stream.get("calibration_sha256") != profile["gripper"]["human_calibration_sha256"]):
                raise ValueError(f"The {s} encoder/mount does not match the selected calibration")
            mapping = profile["gripper"]
            # Use the same calibrated count conversion as the existing HumanGripper pipeline.
            from telegrip.mocopi.dataset.gripper_calibration import nominal_gripper_inverted

            invert = stream.get("invert", "working_closed_count" in mapping and nominal_gripper_inverted(mapping))
            if type(invert) is not bool:
                raise ValueError(f"Invalid {s} recording encoder inversion metadata")
            rows, times = _read_rows(g_file)
            jaw_deg[s] = angles = []
            for stamp in cam_times:
                try:
                    a, b, alpha = interval(times, stamp, gap)
                    if max(rows[k].get("read_duration_s", 0) for k in (a, b)) > gap:
                        raise ValueError("Encoder read latency exceeds synchronization tolerance")
                    for k in {a, b}:
                        map_gripper(mapping, rows[k]["count"], invert=invert)
                    count = (1 - alpha) * rows[a]["count"] + alpha * rows[b]["count"]
                    angles.append(map_gripper(mapping, count, invert=invert)[1])
                except ValueError:
                    angles.append(None)

    return meta, cam_times, images, mocopi_per_frame, imu_samples, jaw_deg


def _track_take(req, mode, config, inputs, legacy_cal):
    from telegrip.mocopi.calibration_tcp import GripperFrameTree, build_tcp_tree
    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        RobotBaseRegistration,
    )
    from telegrip.mocopi.dataset.gripper_bundle import model_identity
    from telegrip.mocopi.geometry import pose
    from telegrip.mocopi.imu import ImuCalibration
    from telegrip.mocopi.tracking_modes import resample_tracking, run_tracking_pipeline

    meta, stamps, images, mocopi_bones, imu_samples, jaw_deg = inputs
    sides = tuple(req.active_sides)
    optical = mode in ("mode_c_apriltag", "mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi")
    if optical and meta.get("camera_role", "head") != "head":
        raise ValueError("Optical tracking requires the fixed Head Camera as the primary recording stream")
    intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path)) if req.intrinsics_path else None
    camera_id = meta.get("camera_calibration_device_id")
    if (optical and camera_id and intr is not None
            and intr.camera_device_id.startswith("uvc:") and intr.camera_device_id != camera_id):
        raise ValueError("The recorded Head Camera device or mode differs from the intrinsics")
    ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path)) if req.extrinsics_path else None
    board = _load_board(req.board_path)
    model = model_identity(config)
    base = None
    if req.base_registration_path:
        raw = json.loads(_safe_path(req.base_registration_path).read_text())
        if raw.get("robot") != model or raw.get("table_sha256") != board.table_sha256():
            raise ValueError("Robot Base registration does not match the current model or Table World layout")
        base = RobotBaseRegistration.from_dict(raw)
    if optical and base is None:
        raise ValueError("Select a measured Table World → Robot Base registration")

    tcp_trees = {}
    if req.tcp_offset_mode == "optical_pivot" and optical:
        for s in sides:
            path = getattr(req, f"tcp_{s}_path")
            if not path:
                raise ValueError(f"Select an Optical Pivot and orientation calibration for {s}")
            doc = json.loads(_safe_path(path).read_text())
            tree = GripperFrameTree.from_dict(doc)
            if (tree.side != s or tree.mode != "optical_pivot" or not tree.pivot_evaluation
                    or not tree.pivot_evaluation.get("orientation") or doc.get("robot") != model
                    or doc.get("board_sha256") != board.gripper_sha256(s)
                    or intr is None or doc.get("intrinsics_id") != intr.calibration_id):
                raise ValueError(f"The {s} TCP calibration does not match the selected board, camera or robot model")
            tcp_trees[s] = tree
    elif req.tcp_offset_mode == "cad" and optical:
        for s in sides:
            path = getattr(req, f"tcp_{s}_path")
            if path:
                doc = json.loads(_safe_path(path).read_text())
                tree = GripperFrameTree.from_dict(doc)
                if tree.side == s and tree.mode in ("cad", "pivot") and doc.get("board_sha256") == board.gripper_sha256(s):
                    tcp_trees[s] = tree
    elif req.tcp_offset_mode == "marker" and optical:
        for s in sides:
            path = getattr(req, f"tcp_{s}_path")
            if path:
                doc = json.loads(_safe_path(path).read_text())
                tree = GripperFrameTree.from_dict(doc)
                if tree.side == s and tree.mode == "marker" and doc.get("board_sha256") == board.gripper_sha256(s):
                    tcp_trees[s] = tree
            if s not in tcp_trees:
                enabled = [m for m in board.markers_for(s) if m.rigidity == "fixed_body" and m.marker_from_tcp is not None]
                if enabled:
                    tcp_trees[s] = build_tcp_tree(s, "marker", board=board, marker_id=enabled[0].marker_id,
                                                  marker_from_tcp=enabled[0].marker_from_tcp)
                else:
                    raise ValueError(f"Select or measure a Marker-to-TCP profile for {s}")
    elif req.tcp_offset_mode == "manual" and optical:
        offset = getattr(req, "manual_tcp_offset_m", None)
        if offset is None:
            raise ValueError("Enter a manual TCP XYZ offset in metres, using board axes")
        transform = pose(offset, [0, 0, 0, 1])
        tcp_trees = {s: build_tcp_tree(s, "manual", manual_body_from_tcp=transform) for s in sides}

    table_from_mocopi = None
    if req.mocopi_registration_path and mode in ("mode_b_mocopi_imu", "mode_e_apriltag_imu_mocopi"):
        raw = json.loads(_safe_path(req.mocopi_registration_path).read_text())
        if (raw.get("schema") != "dual_scorpion.table_from_mocopi.v1"
                or raw.get("reference_id") != meta.get("mocopi", {}).get("reference_id")
                or raw.get("table_sha256") != board.table_sha256()):
            raise ValueError("mocopi registration does not match the recording's World epoch and Table layout")
        table_from_mocopi = np.asarray(raw["table_from_mocopi"], dtype=float)

    imu_cals = {}
    for s, path in (("left", req.imu_left_cal_path), ("right", req.imu_right_cal_path)):
        if path and mode in ("mode_b_mocopi_imu", "mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi"):
            calibration = ImuCalibration.load(_safe_path(path))
            if calibration.metrics.get("board_sha256") != board.content_sha256():
                raise ValueError(f"The {s} IMU extrinsic uses a different board layout")
            device_id = calibration.metrics.get("device_address")
            if device_id and device_id != meta.get("imu_devices", {}).get(s, {}).get("address"):
                raise ValueError(f"The {s} recording uses a different BLE device than its calibration")
            imu_cals[s] = calibration
    observations = run_tracking_pipeline(
        mode, stamps, active_sides=sides, tcp_offset_mode=req.tcp_offset_mode,
        filter_mode=getattr(req, "filter_mode", "eskf" if mode in ("mode_d_apriltag_imu", "mode_e_apriltag_imu_mocopi") else "raw"),
        tcp_trees=tcp_trees, head_images=images, intrinsics=intr, extrinsic=ext, board=board,
        base_registration=base, imu_samples_by_side=imu_samples, imu_calibrations=imu_cals,
        mocopi_bones_series=mocopi_bones, mocopi_calibration=legacy_cal, table_from_mocopi=table_from_mocopi,
        jaw_cad_deg_series=jaw_deg,
    )
    aligned, indices = resample_tracking(observations, req.fps, float(config["tracking"]["max_pair_dt_s"]))
    if len(aligned) < 2:
        raise ValueError("Need at least two synchronized frames for conversion")
    return aligned, _CameraFrames(images.raw_dir, [images.rows[idx] for idx in indices])


@router.post("/convert-take")
def convert_take(req: ConvertTakeRequest):
    return _convert_take(req)


class ConversionCancelledError(Exception):
    """A requested conversion ended before its next stage."""


def _convert_take(req: ConvertTakeRequest, cancel: threading.Event | None = None):
    from shutil import copyfile

    from telegrip.mocopi.dataset.gripper_bundle import digest, load_calibration, signature
    from telegrip.mocopi.dataset.gripper_calibration import errors
    from telegrip.mocopi.dataset.pipeline_v2 import (
        export_plan_artifacts,
        export_synchronized_comparison_video,
        export_unified_dataset,
        solve_ik_for_tracking,
    )
    from telegrip.mocopi.dataset.session import _read_rows, nearest_index
    from telegrip.mocopi.dataset.with_camera_cad import require_model
    from telegrip.mocopi.ik_temporal import cad_joint_limits_from_mapping

    raw_dir = _resolve_raw_dir(req.session_id, req.attempt, req.raw_dir)
    cfg = _config()
    sides = tuple(req.active_sides)
    joint_limits_by_side = None
    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION
    from . import scorpion_view

    hw_mappings = scorpion_view.list_view_mappings()
    if len(hw_mappings) == 1:
        joint_limits_by_side = cad_joint_limits_from_mapping(
            scorpion_view.SCORPION_MAPPING_DIR / hw_mappings[0],
            calibration_dir=HF_LEROBOT_CALIBRATION / "robots" / "dual_scorpion_follower",
            margin_deg=1.5,
        )
    try:
        legacy_cal = load_calibration(_safe_path(req.legacy_calibration_path), cfg) if req.legacy_calibration_path else None
        encoder_cal = _load_encoder_calibration(_safe_path(req.encoder_calibration_path), cfg) if req.encoder_calibration_path else legacy_cal
        inputs = _load_raw_take_inputs(raw_dir, sides, encoder_cal)
        meta = inputs[0]
        obs, images = _track_take(req, req.tracking_mode, cfg, inputs, legacy_cal)
        if cancel is not None and cancel.is_set():
            raise ConversionCancelledError()
        plan = solve_ik_for_tracking(
            cfg,
            obs,
            fps=req.fps,
            ik_mode=req.ik_mode,
            tracking_mode=req.tracking_mode,
            active_sides=sides,
            obstacles=_safe_path(req.obstacles_path) if req.obstacles_path else None,
            joint_limits_by_side=joint_limits_by_side,
        )
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(400, str(exc)) from exc
    if cancel is not None and cancel.is_set():
        raise ConversionCancelledError()

    plan["tcp_calibration_mode"] = req.tcp_offset_mode
    plan["filter_mode"] = req.filter_mode
    plan["model_provenance"] = require_model(cfg)
    profile_files = {
        key: {"path": value, "sha256": digest(_safe_path(value))} for key, value in req.model_dump().items()
        if key in ("intrinsics_path", "extrinsics_path", "board_path", "base_registration_path", "tcp_left_path",
                   "tcp_right_path", "mocopi_registration_path", "imu_left_cal_path", "imu_right_cal_path",
                   "legacy_calibration_path", "encoder_calibration_path") and value
    }
    plan["calibration_id"] = signature(profile_files)
    plan["calibration_files"] = profile_files
    plan["head_sync_error_s"] = errors([abs(frame.timestamp_s - float(row["timestamp_s"]))
                                         for frame, row in zip(obs, images.rows, strict=True)])
    plan["source"] = {"raw_dir": str(raw_dir), "evidence": meta["source"], "camera_role": meta.get("camera_role", "head")}
    if req.base_registration_path:
        plan["robot_from_table"] = json.loads(_safe_path(req.base_registration_path).read_text())["robot_from_world"]
        table_transform = np.asarray(plan["robot_from_table"])
        corners = [marker.body_from_marker[:3, 3] for marker in _load_board(req.board_path).markers_for("world")]
        if corners:
            centre = np.mean(corners, axis=0)
            ordered = sorted(corners, key=lambda p: np.arctan2(p[1] - centre[1], p[0] - centre[0]))
            plan["table_region_robot_m"] = [(table_transform[:3, :3] @ p + table_transform[:3, 3]).tolist() for p in ordered]
    for frame, row in zip(plan["frames"], images.rows, strict=True):
        frame["camera_sync_error_ms"] = 1000 * abs(frame["source_time_s"] - float(row["timestamp_s"]))
    if req.tcp_offset_mode == "optical_pivot":
        plan["tcp_to_fixed_point_m"] = {
            side: json.loads(_safe_path(getattr(req, f"tcp_{side}_path")).read_text())["tcp_from_fixed_contact_m"]
            for side in sides
        }

    job_id = f"conv-{uuid.uuid4().hex[:12]}"
    out_dir = _jobs_dir() / job_id
    artifacts = export_plan_artifacts(plan, out_dir)
    video_url = None
    if req.export_video:
        vid_path = export_synchronized_comparison_video(
            cfg, plan, out_dir / "side_by_side.mp4", human_images=images, cancel=(cancel.is_set if cancel else None),
        )
        if cancel is not None and cancel.is_set():
            raise ConversionCancelledError()
        artifacts["video_mp4"] = str(vid_path)
        video_url = f"/mocopi-recording/tracking/artifacts/{job_id}/side_by_side.mp4"

    dataset_manifest = None
    dataset_error = None
    if req.export_dataset_repo_id:
        if not re.fullmatch(
            r"[A-Za-z0-9][A-Za-z0-9_.-]*/[A-Za-z0-9][A-Za-z0-9_.-]*", req.export_dataset_repo_id
        ):
            raise HTTPException(400, "Invalid dataset Repo ID")
        ds_dir = (HF_LEROBOT_HOME / req.export_dataset_repo_id).resolve()
        if not ds_dir.is_relative_to(HF_LEROBOT_HOME.resolve()):
            raise HTTPException(400, "Dataset path must remain inside the LeRobot data directory")
        try:
            cameras = {meta.get("camera_role", "head"): images}
            for role, stream in meta.get("accessories", {}).items():
                if not role.startswith("wrist_"):
                    continue
                rows, times = _read_rows(raw_dir / stream["file"])
                indices = [nearest_index(times, row.timestamp_s) for row in obs]
                gap = max(abs(times[idx] - row.timestamp_s) for row, idx in zip(obs, indices, strict=True))
                if gap > cfg["tracking"]["max_pair_dt_s"]:
                    raise ValueError(f"{role} camera is out of sync by {gap * 1000:.1f} ms")
                cameras[role] = _CameraFrames(raw_dir, [rows[idx] for idx in indices])
            dataset_manifest = export_unified_dataset(
                cfg, plan, obs, output_dir=ds_dir, repo_id=req.export_dataset_repo_id,
                task=req.task, camera_images=cameras, calibration_id=plan["calibration_id"], raw_session_meta=meta,
            )
            copyfile(ds_dir / "meta/tracking_dataset_fk.json", out_dir / "dataset_fk.json")
        except (ValueError, OSError) as exc:
            dataset_error = str(exc)

    # Compute immediate quantitative summary for UI
    summary: dict[str, Any] = {"frames": len(plan["frames"]), "sides": {}}
    col_frames = sum(fr["collision"]["count"] > 0 for fr in plan["frames"])
    summary["collision_frames"] = col_frames
    summary["collision_rate"] = col_frames / max(len(plan["frames"]), 1)
    for s in sides:
        pe = [fr["arms"][s]["position_error_m"] * 1000.0 for fr in plan["frames"]]
        oe = [fr["arms"][s]["orientation_error_deg"] for fr in plan["frames"]]
        pts = np.asarray([fr["arms"][s]["target_pose"][:3] for fr in plan["frames"]], dtype=float)
        joints = np.asarray([fr["arms"][s]["joint_deg"][:7] for fr in plan["frames"]], dtype=float)
        vel = np.diff(joints, axis=0) * req.fps if len(joints) > 1 else np.zeros((1, 7))
        jerk = np.diff(joints, n=3, axis=0) * (req.fps**3) if len(joints) > 3 else np.zeros((1, 7))
        valid_rate = sum(fr["tracking"]["valid"].get(s, False) for fr in plan["frames"]) / max(len(plan["frames"]), 1)
        summary["sides"][s] = {
            "tracking_availability": round(valid_rate, 4),
            "horizontal_span_xy_mm": round(float(np.linalg.norm(np.ptp(pts[:, :2], axis=0)) * 1000.0), 2),
            "ik_pos_rmse_mm": round(float(np.sqrt(np.mean(np.square(pe)))), 3),
            "ik_ori_rmse_deg": round(float(np.sqrt(np.mean(np.square(oe)))), 3),
            "max_joint_vel_deg_s": round(float(np.abs(vel).max()), 2),
            "rms_joint_jerk_deg_s3": round(float(np.sqrt(np.mean(np.square(jerk)))), 2),
        }

    return {
        "job_id": job_id,
        "tracking_mode": req.tracking_mode,
        "ik_mode": req.ik_mode,
        "tcp_offset_mode": req.tcp_offset_mode,
        "summary": summary,
        "video_url": video_url,
        "plan_path": artifacts["replay_plan_json"],
        "csv_url": f"/mocopi-recording/tracking/artifacts/{job_id}/frames.csv",
        "plan_url": f"/mocopi-recording/tracking/artifacts/{job_id}/replay_plan.json",
        "review_url": f"/mocopi-recording/tracking/review/{job_id}",
        "dataset_manifest": dataset_manifest,
        "dataset_error": dataset_error,
    }


@router.get("/review/{job_id}")
def tracking_review(job_id: str, side: Literal["left", "right"] = "left"):
    from telegrip.mocopi.dataset.pipeline_v2 import trajectory_review

    if not re.fullmatch(r"conv-[a-f0-9]{12}", job_id):
        raise HTTPException(400, "Invalid conversion job")
    path = _jobs_dir() / job_id / "replay_plan.json"
    if not path.is_file():
        raise HTTPException(404, "Tracking plan is missing")
    plan = json.loads(path.read_text())
    if side not in plan["active_sides"]:
        raise HTTPException(400, "Select an active arm in this recording")
    fk_path = path.with_name("dataset_fk.json")
    dataset_fk = json.loads(fk_path.read_text()) if fk_path.is_file() else None
    return trajectory_review(plan, side, dataset_fk)


@router.post("/conversion-jobs")
def start_conversion_job(req: ConversionJobRequest):
    options = req.options
    requests = [(options.attempt, options)]
    if req.capture_ids:
        if req.all_saved_takes or len(req.capture_ids) != len(set(req.capture_ids)):
            raise HTTPException(400, "Select each accepted optical take once")
        requests = []
        for capture_id in req.capture_ids:
            take = _stored_optical_take(capture_id)
            if take["status"] != "complete" or take["selection"] != "accepted":
                raise HTTPException(400, f"{capture_id} must be a completed, accepted optical take")
            repo = f"{options.export_dataset_repo_id}-{capture_id}" if options.export_dataset_repo_id else None
            requests.append((capture_id, options.model_copy(update={
                "raw_dir": take["raw_dir"], "session_id": None, "attempt": None, "export_dataset_repo_id": repo,
            })))
    elif req.all_saved_takes:
        if options.raw_dir or not options.session_id or not re.fullmatch(r"[a-f0-9]{32}", options.session_id):
            raise HTTPException(400, "Select a saved recording session for batch conversion")
        recording_file = HF_LEROBOT_HOME / "mocopi-recordings" / options.session_id / "recording.json"
        if not recording_file.is_file():
            raise HTTPException(404, "Recording session has no saved takes")
        summary = json.loads(recording_file.read_text())
        attempts = [row["attempt"] for row in summary["episodes"] if row["status"] in ("accepted", "converted")]
        if not attempts:
            raise HTTPException(400, "The session has no accepted takes")
        requests = []
        for attempt in attempts:
            repo = f"{options.export_dataset_repo_id}-take-{attempt:04d}" if options.export_dataset_repo_id else None
            requests.append((attempt, options.model_copy(update={"attempt": attempt, "export_dataset_repo_id": repo})))

    job_id = f"batch-{uuid.uuid4().hex[:12]}"
    cancel = threading.Event()
    status = {"job_id": job_id, "status": "running", "total": len(requests), "results": []}
    with _lock:
        _conversion_jobs[job_id] = (cancel, status)

    def run():
        for attempt, request in requests:
            if cancel.is_set():
                break
            try:
                result = _convert_take(request, cancel)
                row = {"attempt": attempt, "result": result, "error": result["dataset_error"]}
            except ConversionCancelledError:
                break
            except Exception as exc:
                detail = exc.detail if isinstance(exc, HTTPException) else str(exc)
                row = {"attempt": attempt, "result": None, "error": detail}
            with _lock:
                status["results"].append(row)
        with _lock:
            if cancel.is_set():
                status["status"] = "cancelled"
            else:
                status["status"] = "completed_with_errors" if any(row["error"] for row in status["results"]) else "completed"
            from telegrip.mocopi.dataset.gripper_bundle import write_new_json

            write_new_json(_jobs_dir() / job_id / "result.json", status)

    threading.Thread(target=run, name=job_id, daemon=True).start()
    return status


@router.get("/conversion-jobs/{job_id}")
def tracking_conversion_job(job_id: str):
    with _lock:
        if job_id not in _conversion_jobs:
            raise HTTPException(404, "Unknown tracking conversion")
        _, status = _conversion_jobs[job_id]
        return {**status, "results": list(status["results"])}


@router.post("/conversion-jobs/{job_id}/cancel")
def cancel_tracking_conversion_job(job_id: str):
    with _lock:
        if job_id not in _conversion_jobs:
            raise HTTPException(404, "Unknown tracking conversion")
        cancel, status = _conversion_jobs[job_id]
        if status["status"] == "running":
            cancel.set()
            status["status"] = "cancelling"
    return tracking_conversion_job(job_id)


@router.post("/compare-modes")
def compare_modes(req: CompareModesRequest):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from telegrip.mocopi.dataset.evaluation_experiments import summarize_mode_comparison
    from telegrip.mocopi.dataset.gripper_bundle import load_calibration
    from telegrip.mocopi.dataset.pipeline_v2 import solve_ik_for_tracking
    from telegrip.mocopi.geometry import pose

    raw_dir = _resolve_raw_dir(req.session_id, req.attempt, req.raw_dir)
    cfg = _config()
    sides = tuple(req.active_sides)
    try:
        legacy_cal = load_calibration(_safe_path(req.legacy_calibration_path), cfg) if req.legacy_calibration_path else None
        encoder_cal = _load_encoder_calibration(_safe_path(req.encoder_calibration_path), cfg) if req.encoder_calibration_path else legacy_cal
        inputs = _load_raw_take_inputs(raw_dir, sides, encoder_cal)
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(400, str(exc)) from exc

    mode_runs: dict[str, dict[str, Any]] = {}
    skipped: dict[str, str] = {}
    for tm in req.tracking_modes:
        try:
            mode_req = req
            if tm == "mode_a_mocopi" and req.tcp_offset_mode != "zero_offset":
                mode_req = req.model_copy(update={"tcp_offset_mode": "existing_pivot"})
            obs, _ = _track_take(mode_req, tm, cfg, inputs, legacy_cal)
        except ValueError as exc:
            skipped[tm] = str(exc)
            continue
        for im in req.ik_modes:
            label = f"{tm}+{im}"
            try:
                plan = solve_ik_for_tracking(
                    cfg, obs, fps=req.fps, ik_mode=im, tracking_mode=tm, active_sides=sides
                )
            except ValueError as exc:
                skipped[label] = str(exc)
                continue
            sides_payload = {}
            for s in sides:
                sides_payload[s] = {
                    "target_tcp_mats": [pose(fr["arms"][s]["target_pose"][:3], fr["arms"][s]["target_pose"][3:]) for fr in plan["frames"]],
                    "fk_tcp_mats": [pose(fr["arms"][s]["fk_pose"][:3], fr["arms"][s]["fk_pose"][3:]) for fr in plan["frames"]],
                    "joints_deg": [fr["arms"][s]["joint_deg"] for fr in plan["frames"]],
                    "valid_flags": [fr["tracking"]["valid"].get(s, False) for fr in plan["frames"]],
                }
            col_rate = sum(fr["collision"]["count"] > 0 for fr in plan["frames"]) / max(len(plan["frames"]), 1)
            mode_runs[label] = {"fps": req.fps, "collision_rate": col_rate, "sides": sides_payload}

    if not mode_runs:
        raise HTTPException(400, f"No mode pairs succeeded: {skipped}")

    job_id = f"cmp-{uuid.uuid4().hex[:12]}"
    out_dir = _jobs_dir() / job_id
    summary = summarize_mode_comparison(mode_runs=mode_runs, output_dir=out_dir)

    # Render comparison chart
    labels = list(summary["modes"].keys())
    fig = Figure(figsize=(10, 6.5), layout="constrained")
    FigureCanvasAgg(fig)
    axes = fig.subplots(2, 2).ravel()
    primary = sides[0]
    axes[0].bar(labels, [summary["modes"][m]["sides"][primary]["horizontal_span_xy_mm"] for m in labels])
    axes[0].set_title(f"{primary} Horizontal XY Span (mm)")
    axes[1].bar(labels, [summary["modes"][m]["sides"][primary]["ik_tcp_position_error_m"]["rmse"] * 1000.0 for m in labels])
    axes[1].set_title(f"{primary} IK Pos RMSE (mm)")
    axes[2].bar(labels, [summary["modes"][m]["sides"][primary]["rms_joint_jerk_deg_s3"] for m in labels])
    axes[2].set_title(f"{primary} RMS Joint Jerk (deg/s^3)")
    axes[3].bar(labels, [summary["modes"][m]["collision_rate"] * 100.0 for m in labels])
    axes[3].set_title("Collision Frame Rate (%)")
    for ax in axes:
        ax.tick_params(axis="x", labelrotation=25, labelsize=8)
    fig.savefig(out_dir / "comparison_plot.png", dpi=140)
    fig.savefig(out_dir / "comparison_plot.svg")

    return {
        "job_id": job_id,
        "summary": summary,
        "skipped": skipped,
        "plot_url": f"/mocopi-recording/tracking/artifacts/{job_id}/comparison_plot.png",
        "csv_url": f"/mocopi-recording/tracking/artifacts/{job_id}/comparison_summary.csv",
        "json_url": f"/mocopi-recording/tracking/artifacts/{job_id}/comparison_summary.json",
    }


@router.post("/evaluate-experiment")
def run_experiment_evaluation(req: ExperimentEvalRequest):
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.dataset.evaluation_experiments import (
        evaluate_fixed_point_rotation,
        evaluate_horizontal_translation,
        evaluate_static_stability,
    )
    from telegrip.mocopi.dataset.gripper_bundle import write_new_json
    from telegrip.mocopi.dataset.gripper_calibration import errors
    from telegrip.mocopi.geometry import inverse, pose

    if req.plan_path:
        plan_file = _safe_path(req.plan_path)
    elif req.job_id:
        if not re.fullmatch(r"conv-[a-f0-9]{12}", req.job_id):
            raise HTTPException(400, "Invalid conversion job ID")
        plan_file = _jobs_dir() / req.job_id / "replay_plan.json"
        if not plan_file.is_file():
            raise HTTPException(404, f"Plan not found for job {req.job_id}")
    else:
        raise HTTPException(400, "Provide plan_path or job_id")

    plan = json.loads(plan_file.read_text(encoding="utf-8"))
    frames = plan["frames"]
    if req.side not in plan["active_sides"]:
        raise HTTPException(400, "Select an active gripper from the converted take")
    base_to_world = inverse(np.asarray(plan["robot_from_table"])) if "robot_from_table" in plan else np.eye(4)
    tgt_mats = [base_to_world @ pose(fr["arms"][req.side]["target_pose"][:3], fr["arms"][req.side]["target_pose"][3:]) for fr in frames]
    fk_mats = [base_to_world @ pose(fr["arms"][req.side]["fk_pose"][:3], fr["arms"][req.side]["fk_pose"][3:]) for fr in frames]
    label = f"{plan.get('tracking_mode', 'unknown')}+{plan.get('ik_mode', 'unknown')}"
    complete = all(frame["tracking"]["valid"].get(req.side, False) for frame in frames)
    tracks = {}
    for key, name in (("apriltag_body", "AprilTag body"), ("world_from_body", "Tracked body"),
                      ("imu_prediction_body", "IMU prediction"), ("table_from_mocopi_wrist", "Registered mocopi wrist")):
        values = [frame["tracking"].get(key, {}).get(req.side) for frame in frames]
        if values and all(value is not None for value in values):
            tracks[name] = [np.asarray(value) if np.asarray(value).shape == (4, 4) else pose(value[:3], value[3:])
                            for value in values]

    if req.experiment == "A":
        res = evaluate_horizontal_translation(
            axis=req.axis,
            measured_distance_m=req.measured_distance_m,
            mode_trajectories_m={name: np.asarray([m[:3, 3] for m in poses])
                                 for name, poses in {**tracks, label: tgt_mats}.items()},
            fk_trajectories_m={label: np.asarray([m[:3, 3] for m in fk_mats])},
        )
    elif req.experiment == "B":
        contact = req.tcp_to_fixed_point_m or plan.get("tcp_to_fixed_point_m", {}).get(req.side)
        if contact is None:
            raise HTTPException(400, "Select an Optical Pivot profile or provide the measured contact point in TCP XYZ metres")
        res = evaluate_fixed_point_rotation(
            mode_tcp_poses={label: tgt_mats, "FK TCP": fk_mats},
            tcp_to_fixed_point_m=contact,
        )
    elif req.experiment == "C":
        stamps = np.asarray([float(fr["time_s"]) for fr in frames], dtype=float)
        res = evaluate_static_stability(timestamps_s=stamps, mode_poses={**tracks, label: tgt_mats})
    elif req.experiment == "D":
        # Experiment D summary from tracking state validity / occlusion intervals in the take
        stamps = np.asarray([float(fr["time_s"]) for fr in frames], dtype=float)
        states = [fr.get("tracking", {}).get("state", {}).get(req.side, "lost") for fr in frames]
        valid = [bool(fr.get("tracking", {}).get("valid", {}).get(req.side, False)) for fr in frames]
        optical = [fr["tracking"].get("apriltag_body", {}).get(req.side) for fr in frames]
        missing = np.asarray([value is None for value in optical])
        edges = np.flatnonzero(np.diff(np.r_[False, missing, False]))
        intervals = [{"start_s": float(stamps[a]), "duration_s": (b - a) / plan["fps"], "recovered": b < len(stamps)}
                     for a, b in zip(edges[::2], edges[1::2], strict=True)]
        res = {
            "experiment": "D_occlusion_telemetry",
            "side": req.side,
            "frames": len(frames),
            "duration_s": float(stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0,
            "valid_fraction": float(np.mean(valid)),
            "state_counts": {st: states.count(st) for st in sorted(set(states))},
            "optical_gaps": intervals,
            "reference": "tracking telemetry",
        }
    else:
        vectors = [frame["tracking"].get("wrist_from_tcp", {}).get(req.side) for frame in frames]
        vectors = np.asarray([row for row in vectors if row is not None])
        if len(vectors) < 2:
            raise HTTPException(400, "This take has no synchronized registered wrist and tracked TCP pair")
        positions = vectors[:, :3]
        rotations = Rotation.from_quat(vectors[:, 3:])
        res = {"experiment": "E_dynamic_wrist_to_tcp", "paired_frames": len(vectors), "total_frames": len(frames),
               "center_offset_m": positions.mean(axis=0).tolist(), "xyz_spread_m": np.ptp(positions, axis=0).tolist(),
               "offset_variation_m": errors(np.linalg.norm(positions - positions.mean(axis=0), axis=1)),
               "rotation_variation_deg": errors(np.rad2deg((rotations.mean().inv() * rotations).magnitude()))}
    res["source_evidence"] = plan.get("source", {}).get("evidence", "unknown")
    if res.get("ground_truth_status") == "measured" and res["source_evidence"] != "real":
        res["ground_truth_status"] = "nominal_synthetic_reference"
    res["target_tracking_complete"] = complete
    if not complete:
        res["interpretation"] = "Held IK targets are included at missing frames. Use a continuously tracked take for accuracy claims."
    job_id = f"eval-{uuid.uuid4().hex[:12]}"
    res["report_url"] = f"/mocopi-recording/tracking/artifacts/{job_id}/evaluation.json"
    write_new_json(_jobs_dir() / job_id / "evaluation.json", res)
    return res


@router.get("/artifacts/{job_id}/{name:path}")
def get_tracking_artifact(job_id: str, name: str):
    if not re.fullmatch(r"[a-z]+-[a-f0-9]+", job_id):
        raise HTTPException(404, "Unknown tracking job")
    root = (_jobs_dir() / job_id).resolve()
    target = (root / name).resolve()
    if not target.is_relative_to(root) or not target.is_file():
        raise HTTPException(404, "Artifact not found")
    return FileResponse(target)


@router.post("/evaluate-collection")
def evaluate_collection(req: CollectionEvalRequest):
    from telegrip.mocopi.dataset.gripper_bundle import write_new_json

    identities = {(trial.method, trial.attempt_id) for trial in req.trials}
    if len(identities) != len(req.trials) or any(trial.placed and not trial.picked for trial in req.trials):
        raise HTTPException(400, "Use unique attempt IDs and record a pick before a successful place")
    for key in ("setup_s", "calibration_s", "hardware_cost_jpy"):
        if any(not np.isfinite(value) or value < 0 for value in getattr(req, key).values()):
            raise HTTPException(400, f"{key} must use finite nonnegative measurements")
    methods = {}
    for method in ("human_gripper", "leader"):
        rows = [trial for trial in req.trials if trial.method == method]
        if not rows:
            continue
        methods[method] = {
            "attempts": len(rows), "picked": sum(row.picked for row in rows),
            "placed": sum(row.placed for row in rows), "valid_episodes": sum(row.valid_episode for row in rows),
            "pick_success_rate": float(np.mean([row.picked for row in rows])),
            "place_success_rate_all_attempts": float(np.mean([row.placed for row in rows])),
            "overall_task_success_rate": float(np.mean([row.picked and row.placed for row in rows])),
            "valid_episode_rate": float(np.mean([row.valid_episode for row in rows])),
            "mean_recording_time_s": float(np.mean([row.duration_s for row in rows])),
            "setup_s": req.setup_s.get(method), "calibration_s": req.calibration_s.get(method),
            "hardware_cost_jpy": req.hardware_cost_jpy.get(method),
        }
    job_id = f"collection-{uuid.uuid4().hex[:12]}"
    report = {"evidence": req.evidence, "methods": methods, "trials": [item.model_dump() for item in req.trials],
              "report_url": f"/mocopi-recording/tracking/artifacts/{job_id}/collection.json"}
    write_new_json(_jobs_dir() / job_id / "collection.json", report)
    return report


# Optional offline test override for camera capture & live monitor
capture_source_factory = None
live_monitor_source_factory = None


def _encode_preview_jpg(image: np.ndarray, *, max_width: int = 640, quality: int = 72) -> bytes | None:
    view = image
    h, w = image.shape[:2]
    if max_width > 0 and w > max_width:
        new_h = max(1, int(round(h * (max_width / w))))
        view = cv2.resize(image, (max_width, new_h), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return bytes(buf) if ok else None


def _resolve_encoder_mappings(
    encoder_cal_path: str | None, active_sides: list[str] | tuple[str, ...]
) -> dict[str, tuple[dict[str, Any], bool]]:
    if not encoder_cal_path:
        return {}
    try:
        from telegrip.mocopi.dataset.gripper_calibration import nominal_gripper_inverted

        cal = _load_encoder_calibration(_safe_path(encoder_cal_path), _config())
        mappings: dict[str, tuple[dict[str, Any], bool]] = {}
        for side in active_sides:
            profile = cal.get("sides", {}).get(side)
            if not profile or "gripper" not in profile:
                continue
            mapping = profile["gripper"]
            invert = "working_closed_count" in mapping and nominal_gripper_inverted(mapping)
            mappings[side] = (mapping, bool(invert))
        return mappings
    except (ValueError, OSError, KeyError, HTTPException):
        return {}


def _decode_gripper_reading(
    mapping_entry: tuple[dict[str, Any], bool] | None, count: int
) -> tuple[float | None, float | None]:
    if mapping_entry is None:
        return None, None
    from telegrip.mocopi.dataset.gripper_calibration import map_gripper

    mapping, invert = mapping_entry
    try:
        physical_deg, joint_deg = map_gripper(mapping, count, invert=invert)
        return float(physical_deg), float(joint_deg)
    except ValueError:
        return None, None


def _imu_sample_point(sample, t_origin: float) -> dict[str, Any]:
    euler_deg: list[float] | None = None
    if sample.orientation_xyzw is not None:
        from scipy.spatial.transform import Rotation

        euler_deg = Rotation.from_quat(sample.orientation_xyzw).as_euler("xyz", degrees=True).tolist()
    return {
        "t": round(float(sample.timestamp_s - t_origin), 3),
        "ax": round(float(sample.accel_mps2[0]), 3) if sample.accel_mps2 is not None else None,
        "ay": round(float(sample.accel_mps2[1]), 3) if sample.accel_mps2 is not None else None,
        "az": round(float(sample.accel_mps2[2]), 3) if sample.accel_mps2 is not None else None,
        "gx": round(float(np.rad2deg(sample.gyro_rads[0])), 2) if sample.gyro_rads is not None else None,
        "gy": round(float(np.rad2deg(sample.gyro_rads[1])), 2) if sample.gyro_rads is not None else None,
        "gz": round(float(np.rad2deg(sample.gyro_rads[2])), 2) if sample.gyro_rads is not None else None,
        "roll": round(float(euler_deg[0]), 2) if euler_deg is not None else None,
        "pitch": round(float(euler_deg[1]), 2) if euler_deg is not None else None,
        "yaw": round(float(euler_deg[2]), 2) if euler_deg is not None else None,
    }


class _LiveImuTracker:
    """Bounded rolling IMU telemetry for live waveform and rate/jitter inspection."""

    def __init__(self, sides: list[str] | tuple[str, ...]):
        self.sides = tuple(dict.fromkeys(sides))
        self.buffers: dict[str, deque[dict[str, Any]]] = {side: deque(maxlen=120) for side in self.sides}
        self.stamps: dict[str, deque[float]] = {side: deque(maxlen=120) for side in self.sides}
        self.counts: dict[str, int] = dict.fromkeys(self.sides, 0)

    def extend(self, samples: list[Any], *, origin: float) -> None:
        for sample in samples:
            side = sample.side
            if side not in self.buffers:
                self.buffers[side] = deque(maxlen=120)
                self.stamps[side] = deque(maxlen=120)
                self.counts[side] = 0
            self.counts[side] += 1
            self.stamps[side].append(float(sample.timestamp_s))
            self.buffers[side].append(_imu_sample_point(sample, origin))

    def snapshot(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for side, buf in self.buffers.items():
            ts = list(self.stamps[side])
            hz = 0.0
            jitter_ms = None
            if len(ts) >= 2:
                diffs = np.diff(np.asarray(ts, dtype=float))
                pos = diffs[diffs > 0]
                span = ts[-1] - ts[0]
                if span > 1e-4:
                    hz = round((len(ts) - 1) / span, 1)
                if len(pos):
                    jitter_ms = round(float(np.max(pos) - np.median(pos)) * 1000.0, 2)
            out[side] = {
                "samples": self.counts[side],
                "hz": hz,
                "jitter_ms": jitter_ms,
                "latest": buf[-1] if buf else None,
                "series": list(buf)[-80:],
            }
        return out


class _DirectAprilTagCaptureSession:
    """Capture the fixed camera, gripper sensors and optional native mocopi UDP."""

    def __init__(self, req: DirectCaptureStartRequest):
        from telegrip.mocopi.apriltag import AprilTagDetector
        from telegrip.mocopi.calibration_vision import (
            CameraIntrinsics,
            HeadCameraExtrinsic,
            validate_vision_profile,
        )
        from telegrip.mocopi.dataset.capture import SCHEMA
        from telegrip.mocopi.geometry import inverse

        self.id = f"cap-{uuid.uuid4().hex[:12]}"
        self.req = req
        self.raw_dir = HF_LEROBOT_HOME / "mocopi-recordings" / self.id / "attempt-0000" / "raw"
        self.intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path))
        _verify_uvc_calibration(self.intr, req.camera)
        self.ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path))
        self.cam_from_world = inverse(self.ext.world_from_cam)
        self.board = _load_board(req.board_path)
        validate_vision_profile(self.intr, self.ext, self.board)
        (self.raw_dir / "images").mkdir(parents=True)
        self.detector = AprilTagDetector(family=self.board.family)
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.active = True
        self.phase = "recording"
        self.error: str | None = None
        self.frames_saved = 0
        self.imu_saved = 0
        self.latest_hud: dict[str, Any] = {}
        self.latest_preview_jpg: bytes | None = None
        self.wrist_jpegs: dict[str, bytes] = {}
        self.wrist_meta: dict[str, dict[str, Any]] = {}
        self._wrist_last_encode: dict[str, float] = {}
        self.encoder_mappings = _resolve_encoder_mappings(req.encoder_calibration_path, req.active_sides)
        self.encoder_state: dict[str, dict[str, Any]] = {}
        self.imu_tracker = _LiveImuTracker(req.active_sides)
        self.mocopi_telemetry: dict[str, Any] = {"connected": req.mocopi is not None, "frames": 0}
        self.start_mono = time.monotonic()
        self.recorded_at = datetime.now(UTC).isoformat()
        self.schema = SCHEMA
        self.convert_result: dict[str, Any] | None = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _on_accessory_sample(self, name: str, rel_stamp: float, payload: Any) -> None:
        if name.startswith("wrist_"):
            side = name.removeprefix("wrist_")
            row, image = payload
            now = time.monotonic()
            with self.lock:
                self.wrist_meta[side] = {
                    "connected": True,
                    "frames": int(row.get("frame_id", 0)) + 1,
                    "timestamp_s": round(float(rel_stamp), 3),
                }
                if now - self._wrist_last_encode.get(side, 0.0) >= 0.08:
                    jpg = _encode_preview_jpg(image, max_width=480, quality=72)
                    if jpg is not None:
                        self.wrist_jpegs[side] = jpg
                        self._wrist_last_encode[side] = now
                if self.latest_hud:
                    self.latest_hud["wrist_cameras"] = {k: dict(v) for k, v in self.wrist_meta.items()}
        elif name.startswith("gripper_"):
            side = name.removeprefix("gripper_")
            count = int(payload["count"])
            phys_deg, joint_deg = _decode_gripper_reading(self.encoder_mappings.get(side), count)
            with self.lock:
                self.encoder_state[side] = {
                    "connected": True,
                    "timestamp_s": round(float(rel_stamp), 3),
                    "count": count,
                    "physical_deg": round(phys_deg, 2) if phys_deg is not None else None,
                    "robot_joint_deg": round(joint_deg, 2) if joint_deg is not None else None,
                }
                if self.latest_hud:
                    self.latest_hud["encoders"] = {k: dict(v) for k, v in self.encoder_state.items()}

    def _open_sources(self, resources):
        from telegrip.mocopi.camera import UvcCamera, recording_camera_specs
        from telegrip.mocopi.dataset.gripper_capture import open_gripper_sources
        from telegrip.mocopi.imu import SerialImuAdapter, UdpImuAdapter

        if capture_source_factory is not None:
            cap, imu_reader, *injected_accessories = capture_source_factory(self.req)
            resources.callback(cap.release)
            if imu_reader is not None:
                resources.callback(imu_reader.close)
            return cap, imu_reader, injected_accessories[0] if injected_accessories else {}
        cameras = recording_camera_specs(self.req.camera.model_dump(), {
            side: spec.model_dump() for side, spec in self.req.wrist_cameras.items()
        })
        if "head" not in cameras:
            raise ValueError("Select an enabled fixed Head Camera")
        cap = UvcCamera(cameras.pop("head"))
        resources.callback(cap.close)
        accessories = {}
        for name, settings in cameras.items():
            source = UvcCamera(settings)
            resources.callback(source.close)
            accessories[name] = (source, 0, dict(source.metadata))
        if self.req.grippers:
            calibration = _load_encoder_calibration(_safe_path(self.req.encoder_calibration_path), _config()) if (
                self.req.encoder_calibration_path and not self.req.raw_only
            ) else None
            specs = {side: device.model_dump() for side, device in self.req.grippers.items()}
            for values in specs.values():
                values["motor_calibration"] = str(_safe_path(values["motor_calibration"]))
            accessories.update(open_gripper_sources(specs, self.raw_dir / "devices.json", resources,
                                                    sides=tuple(self.req.active_sides), calibration=calibration))
        imu_reader = None
        if self.req.imu_source_type == "wt901blecl":
            imu_reader = _open_witmotion(self.req.active_sides)
        elif self.req.imu_source_type == "udp":
            imu_reader = UdpImuAdapter(self.req.active_sides[0], host=self.req.imu_host, port=self.req.imu_port)
        elif self.req.imu_source_type == "serial" and self.req.imu_serial_port:
            imu_reader = SerialImuAdapter(self.req.active_sides[0], port=self.req.imu_serial_port)
        if imu_reader is not None:
            resources.callback(imu_reader.close)
        return cap, imu_reader, accessories

    def _update_preview(self, row, image, tag_rows, imu_status, mocopi_frames):
        from telegrip.mocopi.apriltag import estimate_target_pose
        from telegrip.mocopi.calibration_vision import monitor_camera_movement

        detections = self.detector.detect(image)
        monitor = monitor_camera_movement(detections, self.ext, self.intr, self.board)
        estimates = {
            side: estimate_target_pose(
                side, detections, self.board, self.intr.camera_matrix, self.intr.distortion_coefficients,
                world_from_cam=self.ext.world_from_cam,
            )
            for side in self.req.active_sides
        }
        tag_rows.append({
            "timestamp_s": row["timestamp_s"], "frame_id": row["frame_id"],
            "tags": [{"id": tag.marker_id, "corners_px": tag.corners_px.tolist(),
                      "min_edge_px": tag.min_edge_px} for tag in detections],
            "camera_monitor": monitor, "poses": {side: est.to_dict() for side, est in estimates.items()},
        })
        overlay = _draw_apriltag_overlay(image, detections, estimates, self.intr, self.cam_from_world)
        encoded, buffer = cv2.imencode(".jpg", overlay, [cv2.IMWRITE_JPEG_QUALITY, 75])
        with self.lock:
            camera_moved = self.latest_hud.get("camera_moved", False) or monitor["camera_moved"]
            if encoded:
                self.latest_preview_jpg = bytes(buffer)
            self.latest_hud = {
                "elapsed_s": round(row["timestamp_s"], 2),
                "frames": self.frames_saved,
                "imu_samples": self.imu_saved,
                "imu_devices": imu_status,
                "imu_streams": self.imu_tracker.snapshot(),
                "wrist_cameras": {k: dict(v) for k, v in self.wrist_meta.items()},
                "encoders": {k: dict(v) for k, v in self.encoder_state.items()},
                "mocopi_frames": mocopi_frames,
                "mocopi": dict(self.mocopi_telemetry),
                "camera_moved": camera_moved,
                "detected_tags": [tag.marker_id for tag in detections],
                "sides": {
                    side: {
                        "valid": estimate.detected and not camera_moved,
                        "status": estimate.status,
                        "confidence": estimate.confidence,
                        "reprojection_rmse_px": estimate.reprojection_rmse_px,
                        "world_xyz_m": estimate.world_from_body[:3, 3].tolist()
                        if estimate.world_from_body is not None else None,
                    }
                    for side, estimate in estimates.items()
                },
            }

    def _run(self):
        from concurrent.futures import ThreadPoolExecutor
        from contextlib import ExitStack

        from telegrip.mocopi.dataset.camera_writer import CameraWriter
        from telegrip.mocopi.dataset.gripper_capture import AccessoryRecorder

        imu_reader = None
        imu_rows = []
        notifications = []
        tag_rows = []
        capture_errors = []
        imu_status = {}
        camera_stats = {}
        camera_metadata = {}
        resources = ExitStack()
        accessory_recorder = None
        mocopi_worker = None
        mocopi_frames = 0
        try:
            cap, imu_reader, accessories = self._open_sources(resources)
            camera_metadata = getattr(cap, "metadata", {})
            if self.req.imu_source_type == "wt901blecl":
                deadline = time.monotonic() + 14
                while not self.stop_event.wait(0.05):
                    imu_status = imu_reader.status()
                    if all(item["received"] > 0 and item["connected"] for item in imu_status.values()):
                        break
                    if time.monotonic() >= deadline:
                        raise ValueError(f"Assigned WT901BLECL devices did not start streaming: {imu_status}")
                imu_reader.read_batch()
                imu_reader.read_notifications()
            self.start_mono = time.monotonic()
            if self.req.mocopi is not None:
                from telegrip.mocopi.receiver import MocopiReceiver

                cfg = self.req.mocopi
                receiver = MocopiReceiver(cfg.host, cfg.port, cfg.source_ip,
                                          _config()["mocopi"]["timestamp_offset_s"])
                resources.callback(receiver.close)

                def record_mocopi():
                    nonlocal mocopi_frames
                    try:
                        epoch = None
                        with (self.raw_dir / "mocopi.jsonl").open("x", encoding="utf-8") as file:
                            while not self.stop_event.is_set():
                                for sample in receiver.poll():
                                    if not sample.valid:
                                        continue
                                    if epoch is not None and sample.stream_epoch != epoch:
                                        raise ValueError("mocopi calibration epoch changed during the take")
                                    epoch = sample.stream_epoch
                                    row = {"timestamp_s": sample.timestamp - self.start_mono, "frame_id": sample.frame_id,
                                           "bones": {str(key): value.tolist() for key, value in sample.bones.items()}}
                                    file.write(json.dumps(row, allow_nan=False) + "\n")
                                    mocopi_frames += 1
                                    with self.lock:
                                        self.mocopi_telemetry = {
                                            "connected": True,
                                            "frames": mocopi_frames,
                                            "stream_epoch": epoch,
                                            "last_timestamp_s": round(sample.timestamp - self.start_mono, 3),
                                        }
                                self.stop_event.wait(0.004)
                    except (ValueError, OSError) as exc:
                        capture_errors.append(exc)
                        self.stop_event.set()

                mocopi_worker = threading.Thread(target=record_mocopi, name="tracking-mocopi", daemon=True)
                mocopi_worker.start()
            accessory_recorder = AccessoryRecorder(
                self.raw_dir, self.start_mono, self.stop_event, capture_errors, on_sample=self._on_accessory_sample
            )
            accessory_recorder.start(accessories, self.start_mono)
            width, height = self.intr.resolution
            deadline = self.start_mono + self.req.episode_time_s
            with (self.raw_dir / "camera.jsonl").open("x", encoding="utf-8") as file:
                writer = CameraWriter(self.raw_dir, file, "Head Camera")
                try:
                    with writer, ThreadPoolExecutor(max_workers=1, thread_name_prefix="apriltag-preview") as preview:
                        preview_job = None
                        while not self.stop_event.is_set() and time.monotonic() < deadline:
                            camera_frame = writer.record_frame(
                                cap, origin=self.start_mono, earliest=self.start_mono, directory="images",
                                shape=(height, width, 3), stop=self.stop_event,
                            )
                            if camera_frame is None:
                                continue
                            if imu_reader is not None:
                                batch = imu_reader.read_batch()
                                if batch:
                                    with self.lock:
                                        self.imu_tracker.extend(batch, origin=self.start_mono)
                                    imu_rows.extend({**s.to_dict(), "timestamp_s": s.timestamp_s - self.start_mono,
                                                     "host_monotonic_s": s.timestamp_s} for s in batch)
                                if self.req.imu_source_type == "wt901blecl":
                                    notifications.extend(imu_reader.read_notifications())
                                    imu_status = imu_reader.status()
                            with self.lock:
                                self.frames_saved = writer.frames
                                self.imu_saved = len(imu_rows)
                            # A slow preview can leave a gap between observations. The recorded JPEGs
                            # keep every accepted camera frame for the offline detector.
                            if preview_job is None or preview_job.done():
                                if preview_job is not None:
                                    preview_job.result()
                                preview_job = preview.submit(
                                    self._update_preview, *camera_frame, tag_rows, imu_status, mocopi_frames
                                )
                        if preview_job is not None:
                            preview_job.result()
                finally:
                    camera_stats = writer.stats()
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
        finally:
            self.stop_event.set()
            if mocopi_worker is not None:
                mocopi_worker.join(timeout=1)
                if mocopi_frames < 2 and not self.error:
                    self.error = "No synchronized mocopi skeleton stream was received"
            if accessory_recorder is not None:
                accessory_recorder.close()
            if imu_reader is not None:
                imu_rows.extend({**s.to_dict(), "timestamp_s": s.timestamp_s - self.start_mono,
                                 "host_monotonic_s": s.timestamp_s} for s in imu_reader.read_batch())
                if self.req.imu_source_type == "wt901blecl":
                    notifications.extend(imu_reader.read_notifications())
            resources.close()
            if capture_errors and not self.error:
                self.error = str(capture_errors[0])
            if self.frames_saved < 2 and not self.error:
                self.error = "The fixed Head Camera delivered fewer than two recorded frames"
            if imu_rows:
                with (self.raw_dir / "imu.jsonl").open("w", encoding="utf-8") as f:
                    for row in imu_rows:
                        f.write(json.dumps(row) + "\n")
                for imu_side in ("left", "right"):
                    side_rows = [row for row in imu_rows if row.get("side") == imu_side]
                    if side_rows:
                        with (self.raw_dir / f"imu_{imu_side}.jsonl").open("w", encoding="utf-8") as sf:
                            for row in side_rows:
                                sf.write(json.dumps(row) + "\n")
            for name, rows in (("apriltag", tag_rows), ("imu_notifications", notifications)):
                if rows:
                    with (self.raw_dir / f"{name}.jsonl").open("w", encoding="utf-8") as f:
                        for row in rows:
                            f.write(json.dumps(row, allow_nan=False) + "\n")
            meta = {
                "schema": self.schema,
                "status": "error" if self.error else "complete",
                "source": "real" if capture_source_factory is None else "fake",
                "task": self.req.task,
                "repo_id": self.req.repo_id,
                "recorded_at": self.recorded_at,
                "active_sides": self.req.active_sides,
                "camera_frames": self.frames_saved,
                "camera": camera_metadata,
                "camera_calibration_device_id": _uvc_calibration_id(self.req.camera),
                "camera_writer": camera_stats,
                "apriltag_preview_frames": len(tag_rows),
                "mocopi_frames": mocopi_frames,
                "mocopi": {"reference_id": self.req.mocopi.reference_id, "bone_space": "mocopi_global",
                           "coordinate_axes": "x_forward_y_left_z_up", "position_unit": "metre"}
                if self.req.mocopi is not None else {},
                "camera_role": "head",
                "tracking_mode": self.req.tracking_mode,
                "board_sha256": self.board.content_sha256(),
                "imu_devices": imu_status,
                "accessories": accessory_recorder.streams if accessory_recorder else {},
                "clock_origin_monotonic_s": self.start_mono,
                "timestamp_basis": "seconds_since_common_host_monotonic_origin",
            }
            (self.raw_dir / "session.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
            with self.lock:
                self.phase = "failed" if self.error else "recorded"
            if not self.error and not self.req.raw_only:
                with self.lock:
                    self.phase = "converting"
                try:
                    conv_req = ConvertTakeRequest(
                        raw_dir=str(self.raw_dir),
                        tracking_mode=self.req.tracking_mode,
                        ik_mode=self.req.ik_mode,
                        tcp_offset_mode=self.req.tcp_offset_mode,
                        active_sides=self.req.active_sides,
                        fps=self.req.fps,
                        intrinsics_path=self.req.intrinsics_path,
                        extrinsics_path=self.req.extrinsics_path,
                        board_path=self.req.board_path,
                        base_registration_path=self.req.base_registration_path,
                        tcp_left_path=self.req.tcp_left_path, tcp_right_path=self.req.tcp_right_path,
                        mocopi_registration_path=self.req.mocopi_registration_path,
                        imu_left_cal_path=self.req.imu_left_cal_path or self.req.imu_cal_path,
                        imu_right_cal_path=self.req.imu_right_cal_path,
                        encoder_calibration_path=self.req.encoder_calibration_path,
                        export_video=True,
                        export_dataset_repo_id=self.req.repo_id if self.req.export_dataset else None,
                        task=self.req.task,
                    )
                    res = convert_take(conv_req)
                    with self.lock:
                        self.convert_result = res
                        self.error = res["dataset_error"]
                        self.phase = "dataset_rejected" if self.error else "completed"
                except Exception as exc:
                    with self.lock:
                        self.error = str(exc)
                        self.phase = "failed"
            with self.lock:
                self.active = False

    def stop(self):
        self.stop_event.set()

    def status(self):
        with self.lock:
            return {
                "capture_id": self.id,
                "active": self.active,
                "phase": self.phase,
                "raw_dir": str(self.raw_dir),
                "hud": self.latest_hud,
                "error": self.error,
                "convert_result": self.convert_result,
            }


@router.post("/capture/start")
def start_direct_capture(req: DirectCaptureStartRequest):
    from . import mocopi_recording

    if not req.raw_only and not req.base_registration_path:
        raise HTTPException(400, "Select a measured Robot Base registration before task capture")
    if req.tracking_mode == "mode_e_apriltag_imu_mocopi" and (not req.mocopi or not req.mocopi_registration_path):
        raise HTTPException(400, "Mode E needs mocopi UDP settings and a measured World registration")
    if req.tracking_mode != "mode_c_apriltag" and len(req.active_sides) > 1 and req.imu_source_type != "wt901blecl":
        raise HTTPException(400, "Dual-arm Mode D uses one assigned WT901BLECL per gripper")
    if req.export_dataset and (not req.encoder_calibration_path or not set(req.active_sides) <= req.grippers.keys()):
        raise HTTPException(400, "Select the calibrated encoder for each active gripper before dataset export")
    if req.export_dataset and (req.raw_only or req.tcp_offset_mode == "zero_offset" or req.fps != 30):
        raise HTTPException(400, "Dataset export needs a calibrated TCP conversion at 30 FPS")
    try:
        with mocopi_recording.follower_lock, mocopi_recording._lock, _lock:
            mocopi_recording._ensure_idle()
            if any(session.active for session in _capture_sessions.values()):
                raise ValueError("Finish the current Tracking Studio capture first")
            sess = _DirectAprilTagCaptureSession(req)
            _capture_sessions[sess.id] = sess
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc
    return sess.status()


@router.get("/capture/{cid}")
def get_direct_capture(cid: str):
    with _lock:
        sess = _capture_sessions.get(cid)
        if not sess:
            raise HTTPException(404, "Unknown capture session")
    return sess.status()


@router.get("/capture/{cid}/preview.jpg")
def get_direct_capture_preview(cid: str):
    from fastapi.responses import Response

    with _lock:
        sess = _capture_sessions.get(cid)
        if not sess:
            raise HTTPException(404, "Unknown capture session")
        data = sess.latest_preview_jpg
    if data is None:
        raise HTTPException(404, "Preview not ready yet")
    return Response(content=data, media_type="image/jpeg")


@router.get("/capture/{cid}/wrist/{side}.jpg")
def get_direct_capture_wrist(cid: str, side: Literal["left", "right"]):
    from fastapi.responses import Response

    with _lock:
        sess = _capture_sessions.get(cid)
        if not sess:
            raise HTTPException(404, "Unknown capture session")
    with sess.lock:
        data = sess.wrist_jpegs.get(side)
    if data is None:
        raise HTTPException(404, f"{side} wrist camera preview not ready yet")
    return Response(content=data, media_type="image/jpeg")


class _LiveMonitorSession:
    """Stream live Head AprilTag, Wrist cameras, Gripper encoders, IMU, and Mocopi without saving."""

    def __init__(self, req: LiveMonitorStartRequest):
        from telegrip.mocopi.apriltag import AprilTagDetector
        from telegrip.mocopi.calibration_vision import (
            CameraIntrinsics,
            HeadCameraExtrinsic,
            validate_vision_profile,
        )
        from telegrip.mocopi.geometry import inverse

        self.id = f"mon-{uuid.uuid4().hex[:12]}"
        self.req = req
        self.board = _load_board(req.board_path) if req.board_path else _load_board(None)
        self.intr = CameraIntrinsics.load(_safe_path(req.intrinsics_path)) if req.intrinsics_path else None
        self.ext = HeadCameraExtrinsic.load(_safe_path(req.extrinsics_path)) if req.extrinsics_path else None
        if self.intr is not None and req.camera is not None:
            _verify_uvc_calibration(self.intr, req.camera)
            if self.ext is not None:
                validate_vision_profile(self.intr, self.ext, self.board)
        self.cam_from_world = inverse(self.ext.world_from_cam) if self.ext is not None else None
        self.detector = AprilTagDetector(family=self.board.family)
        self.encoder_mappings = _resolve_encoder_mappings(req.encoder_calibration_path, req.active_sides)
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.active = True
        self.error: str | None = None
        self.start_mono = time.monotonic()
        self.jpegs: dict[str, bytes] = {}
        self.head_info: dict[str, Any] = {"connected": False, "frames": 0, "detected_tags": [], "sides": {}}
        self.wrist_info: dict[str, dict[str, Any]] = {}
        self.encoder_state: dict[str, dict[str, Any]] = {}
        self.sensor_status: dict[str, dict[str, Any]] = {}
        self.imu_tracker = _LiveImuTracker(req.active_sides)
        self.imu_devices: dict[str, Any] = {}
        self.mocopi_telemetry: dict[str, Any] = {"connected": req.mocopi is not None, "frames": 0}
        self.thread = threading.Thread(target=self._run, name=f"live-monitor-{self.id}", daemon=True)
        self.thread.start()

    def _poll_head(self, cap) -> None:
        from telegrip.mocopi.apriltag import estimate_target_pose
        from telegrip.mocopi.calibration_vision import monitor_camera_movement

        frames = 0
        while not self.stop_event.is_set():
            try:
                stamp, image = cap.read()
                frames += 1
                detections = self.detector.detect(image)
                estimates = None
                monitor = None
                camera_moved = False
                if self.intr is not None and self.ext is not None:
                    self.intr.check_resolution(*image.shape[1::-1])
                    monitor = monitor_camera_movement(detections, self.ext, self.intr, self.board)
                    camera_moved = bool(monitor["camera_moved"])
                    estimates = {
                        side: estimate_target_pose(
                            side,
                            detections,
                            self.board,
                            self.intr.camera_matrix,
                            self.intr.distortion_coefficients,
                            world_from_cam=self.ext.world_from_cam,
                        )
                        for side in self.req.active_sides
                    }
                overlay = _draw_apriltag_overlay(image, detections, estimates, self.intr, self.cam_from_world)
                jpg = _encode_preview_jpg(overlay, max_width=720, quality=72)
                with self.lock:
                    if jpg is not None:
                        self.jpegs["head"] = jpg
                    prev_moved = bool(self.head_info.get("camera_moved", False))
                    self.head_info = {
                        "connected": True,
                        "frames": frames,
                        "timestamp_s": round(float(stamp - self.start_mono), 3),
                        "camera_moved": prev_moved or camera_moved,
                        "detected_tags": [tag.marker_id for tag in detections],
                        "camera_monitor": monitor,
                        "sides": {
                            side: {
                                "valid": est.detected and not (prev_moved or camera_moved),
                                "status": est.status,
                                "confidence": est.confidence,
                                "reprojection_rmse_px": est.reprojection_rmse_px,
                                "visible_marker_ids": list(est.visible_marker_ids),
                                "world_xyz_m": est.world_from_body[:3, 3].tolist()
                                if est.world_from_body is not None else None,
                            }
                            for side, est in (estimates or {}).items()
                        },
                    }
                    self.sensor_status["head"] = {"connected": True, "frames": frames, "error": None}
            except (ValueError, RuntimeError, OSError, cv2.error) as exc:
                with self.lock:
                    self.sensor_status["head"] = {"connected": False, "frames": frames, "error": str(exc)}
                break

    def _poll_wrist(self, side: str, source) -> None:
        frames = 0
        while not self.stop_event.is_set():
            try:
                stamp, image = source.read()
                frames += 1
                jpg = _encode_preview_jpg(image, max_width=480, quality=72)
                with self.lock:
                    if jpg is not None:
                        self.jpegs[f"wrist_{side}"] = jpg
                    self.wrist_info[side] = {
                        "connected": True,
                        "frames": frames,
                        "timestamp_s": round(float(stamp - self.start_mono), 3),
                    }
                    self.sensor_status[f"wrist_{side}"] = {"connected": True, "frames": frames, "error": None}
            except (ValueError, RuntimeError, OSError, cv2.error) as exc:
                with self.lock:
                    self.sensor_status[f"wrist_{side}"] = {"connected": False, "frames": frames, "error": str(exc)}
                break

    def _open_hardware(self, resources: ExitStack):
        from telegrip.mocopi.camera import UvcCamera, recording_camera_specs
        from telegrip.mocopi.dataset.gripper_capture import GripperEncoder
        from telegrip.mocopi.imu import SerialImuAdapter, UdpImuAdapter
        from telegrip.mocopi.receiver import MocopiReceiver

        if live_monitor_source_factory is not None:
            bundle = live_monitor_source_factory(self.req)
            head = bundle.get("head")
            if head is not None:
                resources.callback(getattr(head, "close", getattr(head, "release", lambda: None)))
            wrist_cams = dict(bundle.get("wrist_cameras", {}))
            for cam in wrist_cams.values():
                resources.callback(getattr(cam, "close", getattr(cam, "release", lambda: None)))
            encoders = dict(bundle.get("grippers", {}))
            for enc in encoders.values():
                resources.callback(enc.close)
            imu_reader = bundle.get("imu")
            if imu_reader is not None:
                resources.callback(imu_reader.close)
            mocopi_rx = bundle.get("mocopi")
            if mocopi_rx is not None:
                resources.callback(mocopi_rx.close)
            return head, wrist_cams, encoders, imu_reader, mocopi_rx

        head = None
        wrist_cams: dict[str, Any] = {}
        try:
            head_spec = self.req.camera.model_dump() if self.req.camera is not None else {"enabled": False}
            wrist_specs = {side: spec.model_dump() for side, spec in self.req.wrist_cameras.items()}
            cameras = recording_camera_specs(head_spec, wrist_specs)
            if "head" in cameras:
                head = UvcCamera(cameras.pop("head"))
                resources.callback(head.close)
            for name, settings in cameras.items():
                side = name.removeprefix("wrist_")
                try:
                    cam = UvcCamera(settings)
                    resources.callback(cam.close)
                    wrist_cams[side] = cam
                except (ValueError, RuntimeError, OSError, cv2.error) as exc:
                    with self.lock:
                        self.sensor_status[name] = {"connected": False, "frames": 0, "error": str(exc)}
        except (ValueError, RuntimeError, OSError, cv2.error) as exc:
            with self.lock:
                self.sensor_status["head"] = {"connected": False, "frames": 0, "error": str(exc)}

        encoders: dict[str, Any] = {}
        used_ports: set[Path] = set()
        for side in self.req.active_sides:
            dev = self.req.grippers.get(side)
            if dev is None or not str(dev.port).strip():
                continue
            try:
                resolved_port = Path(dev.port).resolve()
                if resolved_port in used_ports:
                    raise ValueError(f"{side} encoder shares serial port {dev.port}")
                used_ports.add(resolved_port)
                cfg = dev.model_dump()
                cal_path = _safe_path(cfg["motor_calibration"])
                enc = GripperEncoder(side, cfg, cal_path)
                resources.callback(enc.close)
                encoders[side] = enc
            except (ValueError, RuntimeError, OSError, HTTPException) as exc:
                with self.lock:
                    self.sensor_status[f"gripper_{side}"] = {"connected": False, "error": str(exc)}

        imu_reader = None
        try:
            if self.req.imu_source_type == "wt901blecl":
                settings = _witmotion_settings()
                sides = tuple(s for s in self.req.active_sides if s in settings.addresses)
                if not sides:
                    raise ValueError("No WT901BLECL address assigned for active sides")
                imu_reader = _open_witmotion(sides)
            elif self.req.imu_source_type == "udp":
                imu_reader = UdpImuAdapter(self.req.active_sides[0], host=self.req.imu_host, port=self.req.imu_port)
            elif self.req.imu_source_type == "serial" and self.req.imu_serial_port:
                imu_reader = SerialImuAdapter(self.req.active_sides[0], port=self.req.imu_serial_port)
            if imu_reader is not None:
                resources.callback(imu_reader.close)
        except (ValueError, RuntimeError, OSError) as exc:
            with self.lock:
                self.sensor_status["imu"] = {"connected": False, "error": str(exc)}

        mocopi_rx = None
        if self.req.mocopi is not None:
            try:
                cfg = self.req.mocopi
                mocopi_rx = MocopiReceiver(
                    cfg.host, cfg.port, cfg.source_ip, _config()["mocopi"]["timestamp_offset_s"]
                )
                resources.callback(mocopi_rx.close)
            except (ValueError, RuntimeError, OSError) as exc:
                with self.lock:
                    self.sensor_status["mocopi"] = {"connected": False, "error": str(exc)}

        return head, wrist_cams, encoders, imu_reader, mocopi_rx

    def _run(self) -> None:
        workers: list[threading.Thread] = []
        resources = ExitStack()
        mocopi_frames = 0
        try:
            head, wrist_cams, encoders, imu_reader, mocopi_rx = self._open_hardware(resources)
            if head is not None:
                workers.append(threading.Thread(target=self._poll_head, args=(head,), daemon=True))
            for side, cam in wrist_cams.items():
                workers.append(threading.Thread(target=self._poll_wrist, args=(side, cam), daemon=True))
            for worker in workers:
                worker.start()

            while not self.stop_event.is_set():
                loop_start = time.monotonic()
                for side, enc in list(encoders.items()):
                    try:
                        stamp, data = enc.read()
                        count = int(data["count"])
                        phys_deg, joint_deg = _decode_gripper_reading(self.encoder_mappings.get(side), count)
                        with self.lock:
                            self.encoder_state[side] = {
                                "connected": True,
                                "timestamp_s": round(float(stamp - self.start_mono), 3),
                                "count": count,
                                "physical_deg": round(phys_deg, 2) if phys_deg is not None else None,
                                "robot_joint_deg": round(joint_deg, 2) if joint_deg is not None else None,
                            }
                            self.sensor_status[f"gripper_{side}"] = {"connected": True, "error": None}
                    except (ValueError, RuntimeError, OSError) as exc:
                        with self.lock:
                            self.sensor_status[f"gripper_{side}"] = {"connected": False, "error": str(exc)}
                        encoders.pop(side, None)

                if imu_reader is not None:
                    try:
                        batch = imu_reader.read_batch()
                        status_map = imu_reader.status() if hasattr(imu_reader, "status") else {}
                        with self.lock:
                            if batch:
                                self.imu_tracker.extend(batch, origin=self.start_mono)
                            if status_map:
                                self.imu_devices = status_map
                    except (ValueError, RuntimeError, OSError) as exc:
                        with self.lock:
                            self.sensor_status["imu"] = {"connected": False, "error": str(exc)}
                        imu_reader = None

                if mocopi_rx is not None:
                    try:
                        for sample in mocopi_rx.poll():
                            if not sample.valid:
                                continue
                            mocopi_frames += 1
                            with self.lock:
                                self.mocopi_telemetry = {
                                    "connected": True,
                                    "frames": mocopi_frames,
                                    "stream_epoch": sample.stream_epoch,
                                    "last_timestamp_s": round(float(sample.timestamp - self.start_mono), 3),
                                    "bone_count": len(sample.bones),
                                }
                                self.sensor_status["mocopi"] = {"connected": True, "frames": mocopi_frames, "error": None}
                    except (ValueError, RuntimeError, OSError) as exc:
                        with self.lock:
                            self.sensor_status["mocopi"] = {"connected": False, "error": str(exc)}
                        mocopi_rx = None

                elapsed = time.monotonic() - loop_start
                self.stop_event.wait(max(0.005, 0.025 - elapsed))
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
        finally:
            self.stop_event.set()
            for worker in workers:
                worker.join(timeout=1.5)
            resources.close()
            with self.lock:
                self.active = False

    def stop(self, *, wait_timeout_s: float = 3.0) -> None:
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=wait_timeout_s)

    def status(self) -> dict[str, Any]:
        with self.lock:
            return {
                "monitor_id": self.id,
                "active": self.active,
                "elapsed_s": round(time.monotonic() - self.start_mono, 2),
                "error": self.error,
                "head": dict(self.head_info),
                "wrist_cameras": {k: dict(v) for k, v in self.wrist_info.items()},
                "encoders": {k: dict(v) for k, v in self.encoder_state.items()},
                "imu_devices": dict(self.imu_devices),
                "imu_streams": self.imu_tracker.snapshot(),
                "mocopi": dict(self.mocopi_telemetry),
                "sensors": {k: dict(v) for k, v in self.sensor_status.items()},
            }


@router.post("/live-monitor/start")
def start_live_monitor(req: LiveMonitorStartRequest):
    from . import mocopi_recording

    try:
        with mocopi_recording.follower_lock, mocopi_recording._lock, _lock:
            mocopi_recording._ensure_idle()
            if any(session.active for session in _capture_sessions.values()):
                raise ValueError("Finish the current Tracking Studio capture first")
            if any(mon.active for mon in _live_monitors.values()):
                raise ValueError("Stop the current live sensor monitor first")
            sess = _LiveMonitorSession(req)
            _live_monitors[sess.id] = sess
    except (ValueError, OSError) as exc:
        raise HTTPException(400, str(exc)) from exc
    return sess.status()


@router.get("/live-monitor/{mid}")
def get_live_monitor(mid: str):
    with _lock:
        sess = _live_monitors.get(mid)
        if not sess:
            raise HTTPException(404, "Unknown live monitor session")
    return sess.status()


@router.get("/live-monitor/{mid}/frame/{role}.jpg")
def get_live_monitor_frame(mid: str, role: Literal["head", "wrist_left", "wrist_right"]):
    from fastapi.responses import Response

    with _lock:
        sess = _live_monitors.get(mid)
        if not sess:
            raise HTTPException(404, "Unknown live monitor session")
    with sess.lock:
        data = sess.jpegs.get(role)
    if data is None:
        raise HTTPException(404, f"{role} preview not ready yet")
    return Response(content=data, media_type="image/jpeg")


@router.post("/live-monitor/{mid}/stop")
def stop_live_monitor(mid: str):
    with _lock:
        sess = _live_monitors.get(mid)
        if not sess:
            raise HTTPException(404, "Unknown live monitor session")
    sess.stop()
    return sess.status()


@router.post("/capture/{cid}/stop")
def stop_direct_capture(cid: str):
    with _lock:
        sess = _capture_sessions.get(cid)
        if not sess:
            raise HTTPException(404, "Unknown capture session")
    sess.stop()
    return sess.status()


def _stored_optical_take(capture_id: str) -> dict[str, Any]:
    if not re.fullmatch(r"cap-[a-f0-9]{12}", capture_id):
        raise HTTPException(404, "Unknown optical take")
    raw = HF_LEROBOT_HOME / "mocopi-recordings" / capture_id / "attempt-0000" / "raw"
    manifest = raw / "session.json"
    if not manifest.is_file():
        raise HTTPException(404, "Optical take has no saved raw data")
    meta = json.loads(manifest.read_text(encoding="utf-8"))
    review_path = raw.parent / "optical_review.json"
    review = json.loads(review_path.read_text(encoding="utf-8")) if review_path.is_file() else {}
    return {
        "capture_id": capture_id,
        "raw_dir": str(raw),
        "repo_id": meta.get("repo_id"),
        "task": meta["task"],
        "recorded_at": meta.get("recorded_at", datetime.fromtimestamp(manifest.stat().st_mtime, UTC).isoformat()),
        "tracking_mode": meta["tracking_mode"],
        "active_sides": meta.get("active_sides", []),
        "status": meta["status"],
        "frames": meta["camera_frames"],
        "selection": review.get("selection", "pending"),
    }


@router.get("/captures")
def list_optical_takes():
    root = HF_LEROBOT_HOME / "mocopi-recordings"
    takes = [_stored_optical_take(path.parents[2].name)
             for path in root.glob("cap-????????????/attempt-0000/raw/session.json")
             if re.fullmatch(r"cap-[a-f0-9]{12}", path.parents[2].name)]
    return sorted(takes, key=lambda take: take["recorded_at"], reverse=True)


@router.post("/captures/{capture_id}/selection")
def select_optical_take(capture_id: str, req: CaptureSelectionRequest):
    with _lock:
        take = _stored_optical_take(capture_id)
        if req.selection == "accepted" and take["status"] != "complete":
            raise HTTPException(400, "Only a completed optical take can be accepted")
        path = Path(take["raw_dir"]).parent
        temp = path / f".optical_review-{uuid.uuid4().hex}.json"
        temp.write_text(req.model_dump_json() + "\n", encoding="utf-8")
        temp.replace(path / "optical_review.json")
    return {**take, "selection": req.selection}
