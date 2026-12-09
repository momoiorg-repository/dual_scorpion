"""Camera intrinsic calibration, shared Table World, Head extrinsic, and Robot Base registration."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field, replace
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .apriltag.board_config import MarkerBoardConfig, marker_corners_local
from .apriltag.detector import AprilTagDetector, TagDetection, reprojection_rmse, solve_single_tag_pnp
from .apriltag.pose_estimator import MultiMarkerEstimate, estimate_target_pose
from .dataset.gripper_calibration import errors, fit_registration
from .geometry import inverse, pose, validate_pose

INTRINSICS_SCHEMA = "dual_scorpion.camera_intrinsics.v1"
EXTRINSIC_SCHEMA = "dual_scorpion.head_camera_extrinsic.v1"
BASE_REG_SCHEMA = "dual_scorpion.robot_base_registration.v1"
MIN_CHARUCO_CORNERS = 6
MIN_CHARUCO_COVERAGE = 0.20


class TableProjectionError(ValueError):
    """The observed tags could not be verified within the table's pixel tolerance."""


@dataclass
class CameraIntrinsics:
    camera_matrix: np.ndarray  # (3, 3)
    distortion_coefficients: np.ndarray  # (N,)
    resolution: tuple[int, int]  # (width, height)
    fps: float
    calibration_date: str
    camera_device_id: str
    reprojection_error_px: float
    method: str  # "charuco" | "checkerboard" | "imported"
    board_spec: dict[str, Any] = field(default_factory=dict)
    calibration_id: str = ""

    def __post_init__(self) -> None:
        self.camera_matrix = np.asarray(self.camera_matrix, dtype=float)
        self.distortion_coefficients = np.asarray(self.distortion_coefficients, dtype=float).ravel()
        if self.camera_matrix.shape != (3, 3) or not np.isfinite(self.camera_matrix).all():
            raise ValueError("Invalid 3x3 camera_matrix")
        if self.camera_matrix[0, 0] <= 0 or self.camera_matrix[1, 1] <= 0:
            raise ValueError("Focal lengths fx/fy must be positive")
        if len(self.distortion_coefficients) not in (4, 5, 8, 12, 14) or not np.isfinite(self.distortion_coefficients).all():
            raise ValueError("Invalid distortion coefficients length")
        w, h = int(self.resolution[0]), int(self.resolution[1])
        if w <= 0 or h <= 0:
            raise ValueError("Resolution must be positive")
        self.resolution = (w, h)
        if not self.calibration_id:
            self.calibration_id = self.compute_id()

    def compute_id(self) -> str:
        payload = {
            "camera_matrix": self.camera_matrix.tolist(),
            "distortion_coefficients": self.distortion_coefficients.tolist(),
            "resolution": list(self.resolution),
            "camera_device_id": self.camera_device_id,
            "reprojection_error_px": float(self.reprojection_error_px),
        }
        return hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()[:16]

    def check_resolution(self, width: int, height: int) -> None:
        if (int(width), int(height)) != self.resolution:
            raise ValueError(
                f"Intrinsic resolution {self.resolution} does not match capture ({width}, {height}); recalibrate"
            )

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": INTRINSICS_SCHEMA,
            "calibration_id": self.calibration_id,
            "camera_matrix": self.camera_matrix.tolist(),
            "fx": float(self.camera_matrix[0, 0]),
            "fy": float(self.camera_matrix[1, 1]),
            "cx": float(self.camera_matrix[0, 2]),
            "cy": float(self.camera_matrix[1, 2]),
            "distortion": self.distortion_coefficients.tolist(),
            "distortion_coefficients": self.distortion_coefficients.tolist(),
            "resolution": list(self.resolution),
            "fps": float(self.fps),
            "calibration_date": self.calibration_date,
            "camera_device_id": self.camera_device_id,
            "reprojection_error_px": float(self.reprojection_error_px),
            "rms_px": float(self.reprojection_error_px),
            "method": self.method,
            "board_spec": dict(self.board_spec),
        }

    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        if p.suffix.lower() == ".json":
            p.write_text(json.dumps(self.to_dict(), indent=2) + "\n", encoding="utf-8")
        else:
            p.write_text(yaml.safe_dump(self.to_dict(), sort_keys=False), encoding="utf-8")
        return p

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> CameraIntrinsics:
        if "camera_matrix" in raw:
            k = np.asarray(raw["camera_matrix"], dtype=float)
        else:
            k = np.array(
                [[raw["fx"], 0.0, raw["cx"]], [0.0, raw["fy"], raw["cy"]], [0.0, 0.0, 1.0]],
                dtype=float,
            )
        dist = raw.get("distortion_coefficients", raw.get("distortion"))
        return cls(
            camera_matrix=k,
            distortion_coefficients=np.asarray(dist, dtype=float),
            resolution=(int(raw["resolution"][0]), int(raw["resolution"][1])),
            fps=float(raw.get("fps", 30.0)),
            calibration_date=str(raw.get("calibration_date", "unknown")),
            camera_device_id=str(raw.get("camera_device_id", "unknown")),
            reprojection_error_px=float(raw.get("reprojection_error_px", raw.get("rms_px", 0.0))),
            method=str(raw.get("method", "imported")),
            board_spec=dict(raw.get("board_spec", {})),
            calibration_id=str(raw.get("calibration_id", "")),
        )

    @classmethod
    def load(cls, path: str | Path) -> CameraIntrinsics:
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)


def detect_charuco_board(gray, board, detector):
    """Interpolate corners from the printed board, including in scenes with duplicate AprilTag IDs."""
    corners, ids, marker_corners, marker_ids = detector.detectBoard(gray)
    if marker_ids is None:
        return corners, ids, marker_corners, marker_ids
    board_points_by_id = {
        int(marker_id): obj[:, :2]
        for marker_id, obj in zip(board.getIds().ravel(), board.getObjPoints(), strict=True)
    }
    indices = [i for i, marker_id in enumerate(marker_ids.ravel()) if int(marker_id) in board_points_by_id]
    known_ids = marker_ids[indices].ravel()
    if len(set(known_ids)) == len(known_ids):
        return corners, ids, marker_corners, marker_ids

    # Gripper tags can have the same IDs as markers on the sheet. Pick the markers
    # whose four corners are consistent with a single projection of the board.
    source = np.vstack([board_points_by_id[int(marker_id)] for marker_id in known_ids])
    target = np.vstack([marker_corners[i].reshape(4, 2) for i in indices])
    _, mask = cv2.findHomography(source, target, cv2.RANSAC, max(3.0, min(gray.shape[:2]) * 0.008))
    if mask is None:
        return None, None, marker_corners, marker_ids
    consistent = mask.reshape(-1, 4).sum(axis=1) >= 3
    selected = [i for i, keep in zip(indices, consistent, strict=True) if keep]
    selected_ids = marker_ids[selected]
    if len(selected) < 4 or len(set(selected_ids.ravel())) != len(selected):
        return None, None, marker_corners, marker_ids
    return detector.detectBoard(
        gray, markerCorners=[marker_corners[i] for i in selected], markerIds=selected_ids
    )


def _charuco_observations(images, squares_x, squares_y, square_length_m, marker_length_m, family):
    from .apriltag.detector import _FAMILY_TO_CV2

    if squares_x < 3 or squares_y < 3 or not 0 < marker_length_m < square_length_m:
        raise ValueError("Invalid ChArUco board dimensions")
    dictionary = cv2.aruco.getPredefinedDictionary(_FAMILY_TO_CV2[family])
    board = cv2.aruco.CharucoBoard((squares_x, squares_y), square_length_m, marker_length_m, dictionary)
    detector = cv2.aruco.CharucoDetector(board)

    all_obj, all_img = [], []
    size: tuple[int, int] | None = None
    for img in images:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        cur_size = (gray.shape[1], gray.shape[0])
        if size is not None and size != cur_size:
            raise ValueError("Calibration images have mixed resolutions")
        size = cur_size
        charuco_corners, charuco_ids, _, _ = detect_charuco_board(gray, board, detector)
        if charuco_corners is None or charuco_ids is None or len(charuco_ids) < MIN_CHARUCO_CORNERS:
            continue
        obj_pts, img_pts = board.matchImagePoints(charuco_corners, charuco_ids)
        if obj_pts is not None and len(obj_pts) >= MIN_CHARUCO_CORNERS:
            all_obj.append(obj_pts)
            all_img.append(img_pts)
    return all_obj, all_img, size


def _solve_robust_camera_intrinsics(
    all_obj: list[np.ndarray],
    all_img: list[np.ndarray],
    size: tuple[int, int],
    *,
    label: str = "ChArUco",
    max_rms_px: float = 1.0,
) -> tuple[float, np.ndarray, np.ndarray]:
    """Run multi-start calibrateCamera keeping k3/tangential distortion well-conditioned."""
    w, h = size
    diag = float(np.hypot(w, h))
    raw_candidates: list[tuple[float, np.ndarray, np.ndarray]] = []

    for flag in (0, cv2.CALIB_FIX_K3):
        try:
            rms, k, d, _, _ = cv2.calibrateCamera(all_obj, all_img, size, None, None, flags=flag)
            raw_candidates.append((float(rms), np.asarray(k, dtype=float), np.asarray(d, dtype=float).ravel()))
        except cv2.error:
            continue

    for mul in (0.75, 0.95, 1.15):
        f0 = diag * mul
        k0 = np.array([[f0, 0.0, w / 2.0], [0.0, f0, h / 2.0], [0.0, 0.0, 1.0]], dtype=float)
        for flag in (
            cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3,
            cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
        ):
            try:
                rms, k, d, _, _ = cv2.calibrateCamera(
                    all_obj, all_img, size, k0.copy(), np.zeros(5, dtype=float), flags=flag
                )
                raw_candidates.append((float(rms), np.asarray(k, dtype=float), np.asarray(d, dtype=float).ravel()))
            except cv2.error:
                continue

    scored: list[tuple[float, bool, float, np.ndarray, np.ndarray]] = []
    for rms, k, d in raw_candidates:
        fx, fy = float(k[0, 0]), float(k[1, 1])
        cx, cy = float(k[0, 2]), float(k[1, 2])
        if not np.isfinite(rms) or not np.isfinite(k).all() or not np.isfinite(d).all() or fx <= 0 or fy <= 0:
            continue
        aspect = max(fx / fy, fy / fx)
        center_err = max(abs(cx - w / 2.0) / max(w, 1), abs(cy - h / 2.0) / max(h, 1))
        dc = np.pad(d, (0, max(0, 5 - len(d))))[:5]
        k1, k2, p1, p2, k3 = (float(x) for x in dc)
        plausible = (
            aspect <= 1.35
            and 0.35 * diag <= fx <= 2.5 * diag
            and 0.35 * diag <= fy <= 2.5 * diag
            and max(abs(k1), abs(k2), abs(k3)) <= 10.0
            and max(abs(p1), abs(p2)) <= 0.15
        )
        penalty = (
            0.05 * max(0.0, abs(k1) - 1.5)
            + 0.08 * max(0.0, abs(k2) - 1.5)
            + 0.25 * abs(k3)
            + 4.0 * max(0.0, max(abs(p1), abs(p2)) - 0.02)
            + 2.0 * max(0.0, aspect - 1.06)
            + 2.0 * max(0.0, center_err - 0.20)
            + (10.0 if not plausible else 0.0)
            + 0.005 * abs(fx / diag - 1.0)
        )
        scored.append((rms + penalty, plausible, rms, k, dc))

    if not scored:
        raise ValueError(f"{label} calibration failed to converge")
    scored.sort(key=lambda item: item[0])
    _, plausible, rms, k, dc = scored[0]
    if not plausible:
        raise ValueError(
            f"{label} calibration produced an unstable lens model (fx={k[0, 0]:.1f}). "
            "Tilt the sheet more strongly (20-30 deg) and vary distance before recapturing."
        )
    if not np.isfinite(rms) or rms > max_rms_px:
        raise ValueError(f"{label} calibration RMS={rms:.3f}px exceeds {max_rms_px:.2f}px threshold")
    return rms, k, dc


def calibrate_charuco_images(
    images: list[np.ndarray],
    *,
    squares_x: int = 7,
    squares_y: int = 5,
    square_length_m: float = 0.030,
    marker_length_m: float = 0.022,
    family: str = "tag36h11",
    camera_device_id: str = "head_camera",
    fps: float = 30.0,
    max_rms_px: float = 1.0,
    min_views: int = 10,
) -> CameraIntrinsics:
    """Calibrate camera intrinsics from ChArUco board views."""
    all_obj, all_img, size = _charuco_observations(
        images, squares_x, squares_y, square_length_m, marker_length_m, family
    )
    if len(all_img) < min_views or size is None:
        raise ValueError(f"Need >= {min_views} valid ChArUco views; detected {len(all_img)}")
    centres = np.array([pts.reshape(-1, 2).mean(axis=0) for pts in all_img]) / np.array(size)
    if np.linalg.norm(np.ptp(centres, axis=0)) < MIN_CHARUCO_COVERAGE:
        raise ValueError("Move the ChArUco board across edges and center for intrinsic calibration")
    rms, k, d = _solve_robust_camera_intrinsics(
        all_obj, all_img, size, label="ChArUco", max_rms_px=max_rms_px
    )
    return CameraIntrinsics(
        camera_matrix=k,
        distortion_coefficients=d,
        resolution=size,
        fps=fps,
        calibration_date=datetime.now(UTC).isoformat(),
        camera_device_id=camera_device_id,
        reprojection_error_px=float(rms),
        method="charuco",
        board_spec={
            "type": "charuco",
            "family": family,
            "squares": [squares_x, squares_y],
            "square_length_m": square_length_m,
            "marker_length_m": marker_length_m,
            "accepted_views": len(all_img),
        },
    )


def calibrate_checkerboard_images(
    images: list[np.ndarray],
    *,
    board_inner_corners: tuple[int, int] = (9, 6),
    square_m: float = 0.025,
    camera_device_id: str = "head_camera",
    fps: float = 30.0,
    max_rms_px: float = 1.0,
    min_views: int = 12,
) -> CameraIntrinsics:
    """Calibrate camera intrinsics from Checkerboard views."""
    bx, by = int(board_inner_corners[0]), int(board_inner_corners[1])
    if min(bx, by) < 3 or square_m <= 0:
        raise ValueError("Checkerboard must have >=3 inner corners per axis and square_m > 0")
    obj_grid = np.zeros((bx * by, 3), np.float32)
    obj_grid[:, :2] = np.mgrid[:bx, :by].T.reshape(-1, 2) * square_m
    objects, points, size = [], [], None
    for img in images:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        cur_size = (gray.shape[1], gray.shape[0])
        if size is not None and size != cur_size:
            raise ValueError("Calibration images have mixed resolutions")
        size = cur_size
        ok, corners = cv2.findChessboardCorners(gray, (bx, by))
        if ok:
            corners = cv2.cornerSubPix(
                gray,
                corners,
                (11, 11),
                (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
            )
            objects.append(obj_grid.copy())
            points.append(corners)
    if len(points) < min_views or size is None:
        raise ValueError(f"Need >= {min_views} detected checkerboards; got {len(points)}")
    centres = np.array([p.mean(axis=0)[0] for p in points]) / np.array(size)
    if np.linalg.norm(np.ptp(centres, axis=0)) < 0.25:
        raise ValueError("Move the checkerboard across edges and center")
    rms, k, d = _solve_robust_camera_intrinsics(
        objects, points, size, label="Checkerboard", max_rms_px=max_rms_px
    )
    return CameraIntrinsics(
        camera_matrix=k,
        distortion_coefficients=d,
        resolution=size,
        fps=fps,
        calibration_date=datetime.now(UTC).isoformat(),
        camera_device_id=camera_device_id,
        reprojection_error_px=float(rms),
        method="checkerboard",
        board_spec={
            "type": "checkerboard",
            "inner_corners": [bx, by],
            "square_m": square_m,
            "accepted_views": len(points),
        },
    )


@dataclass
class HeadCameraExtrinsic:
    world_from_cam: np.ndarray  # 4x4 SE(3)
    cam_from_world: np.ndarray  # 4x4 SE(3)
    intrinsics_id: str
    board_sha256: str
    reprojection_rmse_px: float
    visible_table_marker_ids: list[int]
    calibrated_at: str
    valid: bool = True

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": EXTRINSIC_SCHEMA,
            "world_from_cam": validate_pose(self.world_from_cam).tolist(),
            "cam_from_world": validate_pose(self.cam_from_world).tolist(),
            "intrinsics_id": self.intrinsics_id,
            "board_sha256": self.board_sha256,
            "reprojection_rmse_px": float(self.reprojection_rmse_px),
            "visible_table_marker_ids": list(self.visible_table_marker_ids),
            "calibrated_at": self.calibrated_at,
            "valid": bool(self.valid),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> HeadCameraExtrinsic:
        return cls(
            world_from_cam=validate_pose(raw["world_from_cam"]),
            cam_from_world=validate_pose(raw["cam_from_world"]),
            intrinsics_id=str(raw["intrinsics_id"]),
            board_sha256=str(raw["board_sha256"]),
            reprojection_rmse_px=float(raw["reprojection_rmse_px"]),
            visible_table_marker_ids=[int(x) for x in raw["visible_table_marker_ids"]],
            calibrated_at=str(raw["calibrated_at"]),
            valid=bool(raw.get("valid", True)),
        )

    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path) -> HeadCameraExtrinsic:
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def calibrate_head_camera_extrinsic(
    images: list[np.ndarray],
    intrinsics: CameraIntrinsics,
    board: MarkerBoardConfig,
    *,
    detector: AprilTagDetector | None = None,
    min_table_markers: int = 2,
    max_reproj_px: float = 1.5,
) -> HeadCameraExtrinsic:
    """Estimate fixed Head Camera extrinsic T_world_cam from visible Table AprilTags (IDs 100..103)."""
    if not images:
        raise ValueError("Provide at least one image viewing the table World markers")
    det = detector or AprilTagDetector(board.family)
    table_specs = board.markers_for("world", only_enabled=True)
    if not table_specs:
        raise ValueError("MarkerBoardConfig has no enabled table_world markers")
    table_ids = {m.marker_id for m in table_specs}
    specs_by_id = {m.marker_id: m for m in table_specs}

    # Aggregate 3D-2D correspondences across frames (static fixed head camera!)
    estimates: list[MultiMarkerEstimate] = []
    all_obj, all_img, seen_ids = [], [], set()
    read_ids = set()
    for img in images:
        intrinsics.check_resolution(img.shape[1], img.shape[0])
        found = det.detect(img, allowed_ids=table_ids)
        read_ids.update(tag.marker_id for tag in found)
        est = estimate_target_pose(
            "world",
            found,
            board,
            intrinsics.camera_matrix,
            intrinsics.distortion_coefficients,
            max_reproj_px=max_reproj_px * 2.0,
        )
        if est.detected and est.cam_from_body is not None:
            estimates.append(est)
            for d in found:
                if d.marker_id in est.visible_marker_ids:
                    seen_ids.add(d.marker_id)
                    all_obj.append(specs_by_id[d.marker_id].corners_in_body())
                    all_img.append(d.corners_px)

    if len(seen_ids) < min_table_markers or not estimates:
        raise ValueError(
            f"机タグは {sorted(read_ids)} を読み取り、登録済みの配置と一致したのは {sorted(seen_ids)} です。"
            f"座標合わせには {min_table_markers} 枚以上必要です。貼ってある配置から登録するか、測量済みの配置を選んでください。"
        )

    from .apriltag.pose_estimator import _refine_joint_pnp

    # Start from best single-frame estimate and jointly optimize across all static frames
    best_single = min(estimates, key=lambda e: e.reprojection_rmse_px or float("inf"))
    obj_arr = np.vstack(all_obj)
    img_arr = np.vstack(all_img)
    cam_from_world, _ = _refine_joint_pnp(
        best_single.cam_from_body,
        obj_arr,
        img_arr,
        intrinsics.camera_matrix,
        intrinsics.distortion_coefficients,
    )
    rmse = reprojection_rmse(obj_arr, img_arr, cam_from_world, intrinsics.camera_matrix, intrinsics.distortion_coefficients)
    if not np.isfinite(rmse) or rmse > max_reproj_px:
        raise ValueError(
            f"Head camera extrinsic reprojection RMSE {rmse:.3f}px exceeds {max_reproj_px:.2f}px threshold"
        )
    world_from_cam = inverse(cam_from_world)
    return HeadCameraExtrinsic(
        world_from_cam=world_from_cam,
        cam_from_world=cam_from_world,
        intrinsics_id=intrinsics.calibration_id,
        board_sha256=board.table_sha256(),
        reprojection_rmse_px=float(rmse),
        visible_table_marker_ids=sorted(seen_ids),
        calibrated_at=datetime.now(UTC).isoformat(),
        valid=True,
    )


def _solve_planar_table_pose(
    anchor_det: TagDetection,
    anchor_size_m: float,
    target_pixels: np.ndarray,
    object_points_fn,
    k: np.ndarray,
    distortion: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Fit planar table marker transforms and camera-from-table pose for one intrinsics guess."""
    normalized = cv2.undistortPoints(target_pixels.reshape(-1, 1, 2), k, distortion).reshape(-1, 2)
    rays = np.column_stack((normalized, np.ones(len(normalized))))
    anchor_pose = solve_single_tag_pnp(anchor_det, anchor_size_m, k, distortion)
    if anchor_pose is None:
        raise ValueError("基準タグの姿勢を推定できません。黒枠全体が見える状態で撮り直してください。")

    def residual(values):
        pixels, _ = cv2.projectPoints(object_points_fn(values), values[:3], values[3:6], k, distortion)
        return (pixels.reshape(-1, 2) - target_pixels).ravel()

    candidates = []
    for seed in (anchor_pose.cam_from_marker, anchor_pose.cam_from_marker_alt):
        if seed is None:
            continue
        rotation, translation = seed[:3, :3], seed[:3, 3]
        normal = rotation[:, 2]
        if np.any(rays @ normal >= -1e-6) or normal @ translation >= 0:
            continue
        distance = (normal @ translation) / (rays @ normal)
        points = ((rays * distance[:, None] - translation) @ rotation).reshape(-1, 4, 3)
        vectors = points[:, 1] - points[:, 0] + points[:, 2] - points[:, 3]
        yaws = np.arctan2(vectors[:, 1], vectors[:, 0])
        centres = points[:, :, :2].mean(axis=1)
        initial = np.r_[Rotation.from_matrix(rotation).as_rotvec(), translation, np.c_[centres, yaws][1:].ravel()]
        solution = least_squares(residual, initial, loss="soft_l1", max_nfev=150)
        rotation_sol = Rotation.from_rotvec(solution.x[:3]).as_matrix()
        transform = pose(solution.x[3:6], Rotation.from_matrix(rotation_sol).as_quat())
        depth = object_points_fn(solution.x) @ rotation_sol[2] + transform[2, 3]
        if np.all(depth > 0) and inverse(transform)[2, 3] > 0:
            candidates.append((solution.cost, solution.x, transform))
    if not candidates:
        raise ValueError("机面を推定できません。机タグの黒枠が見える状態で撮り直してください。")
    _, best_values, best_transform = min(candidates, key=lambda candidate: candidate[0])
    return best_values, best_transform


def _refine_camera_with_table(
    anchor_det: TagDetection,
    anchor_size_m: float,
    table_points,
    table_pixels: np.ndarray,
    intrinsics: CameraIntrinsics,
    paper_images: list[np.ndarray],
) -> tuple[np.ndarray, CameraIntrinsics]:
    spec = intrinsics.board_spec
    all_obj, all_img, size = _charuco_observations(
        paper_images, *spec["squares"], spec["square_length_m"], spec["marker_length_m"], spec["family"]
    )
    if size != intrinsics.resolution or len(all_img) < 6:
        raise ValueError("机の端で精度を検証するため、ChArUco の撮影をやり直してください。")

    # Keep a paper pose out of the fit, and verify the table in separate frames below.
    fit_paper = list(zip(all_obj[:-1], all_img[:-1], strict=True))
    w, h = size
    diag = float(np.hypot(w, h))

    seed_models: list[tuple[np.ndarray, np.ndarray, bool]] = []
    # Include the incoming intrinsics only when physically plausible, plus clean FIX_K3 multi-starts
    # so previously corrupted calibration profiles (e.g. blown-up fx / k3) recover automatically.
    d_orig = np.pad(intrinsics.distortion_coefficients.ravel(), (0, max(0, 5 - len(intrinsics.distortion_coefficients))))[:5]
    k_orig = intrinsics.camera_matrix
    fx0, fy0 = float(k_orig[0, 0]), float(k_orig[1, 1])
    if (
        fx0 > 0 and fy0 > 0
        and max(fx0 / fy0, fy0 / fx0) <= 1.25
        and 0.35 * diag <= fx0 <= 2.2 * diag
        and np.max(np.abs(d_orig)) <= 5.0
    ):
        seed_models.append((k_orig.copy(), d_orig.copy(), False))

    for mul in (0.90, 1.15, 0.72):
        f_guess = diag * mul
        k_init = np.array([[f_guess, 0.0, w / 2.0], [0.0, f_guess, h / 2.0], [0.0, 0.0, 1.0]], dtype=float)
        try:
            _, k_seed, d_seed, _, _ = cv2.calibrateCamera(
                all_obj[:-1],
                all_img[:-1],
                size,
                k_init,
                np.zeros(5, dtype=float),
                flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST,
            )
        except cv2.error:
            continue
        k_seed = np.asarray(k_seed, dtype=float)
        d_seed = np.pad(np.asarray(d_seed, dtype=float).ravel(), (0, 5))[:5]
        if any(abs(k_seed[0, 0] - prev_k[0, 0]) < 0.04 * prev_k[0, 0] and lock for prev_k, _, lock in seed_models):
            continue
        seed_models.append((k_seed, d_seed, True))

    best_refined: tuple[float, np.ndarray, CameraIntrinsics] | None = None
    last_val_error: float | None = None

    for k_seed, d_seed, lock_k3 in seed_models:
        try:
            values_seed, _ = _solve_planar_table_pose(
                anchor_det, anchor_size_m, table_pixels, table_points, k_seed, d_seed
            )
        except ValueError:
            continue

        paper_poses = []
        pnp_ok = True
        for obj, pixels in fit_paper:
            ok, rvec, tvec = cv2.solvePnP(obj, pixels, k_seed, d_seed)
            if not ok:
                pnp_ok = False
                break
            paper_poses.append(np.r_[rvec.ravel(), tvec.ravel()])
        if not pnp_ok:
            continue

        table_length = len(values_seed)
        dist_dim = 4 if lock_k3 else 5
        initial_dist = d_seed[:dist_dim]
        initial = np.r_[
            values_seed,
            k_seed[0, 0], k_seed[1, 1], k_seed[0, 2], k_seed[1, 2],
            initial_dist,
            np.concatenate(paper_poses),
        ]

        def unpack(params, tl=table_length, dd=dist_dim):
            fx, fy, cx, cy = params[tl : tl + 4]
            matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
            dist_head = params[tl + 4 : tl + 4 + dd]
            distortion = np.r_[dist_head, 0.0] if dd == 4 else dist_head
            poses = params[tl + 4 + dd :].reshape(-1, 6)
            return matrix, distortion, poses

        def residual(params, tl=table_length, dd=dist_dim):
            matrix, distortion, poses = unpack(params, tl, dd)
            table = params[:tl]
            pixels, _ = cv2.projectPoints(table_points(table), table[:3], table[3:6], matrix, distortion)
            errors_px = [(pixels.reshape(-1, 2) - table_pixels).ravel() * 2.0]
            for (obj, img), pose_params in zip(fit_paper, poses, strict=True):
                pixels, _ = cv2.projectPoints(obj, pose_params[:3], pose_params[3:], matrix, distortion)
                errors_px.append((pixels.reshape(-1, 2) - img.reshape(-1, 2)).ravel())
            return np.concatenate(errors_px)

        solution = least_squares(residual, initial, loss="soft_l1", x_scale="jac", max_nfev=600)
        matrix, distortion, _ = unpack(solution.x)
        fx_s, fy_s = float(matrix[0, 0]), float(matrix[1, 1])
        if (
            not solution.success
            or fx_s <= 0
            or fy_s <= 0
            or max(fx_s / fy_s, fy_s / fx_s) > 1.35
            or fx_s < 0.35 * diag
            or fx_s > 2.5 * diag
            or np.max(np.abs(distortion)) > 10.0
        ):
            continue

        ok, rvec, tvec = cv2.solvePnP(all_obj[-1], all_img[-1], matrix, distortion)
        if not ok:
            continue
        predicted, _ = cv2.projectPoints(all_obj[-1], rvec, tvec, matrix, distortion)
        val_error = float(np.sqrt(np.mean(np.sum((predicted.reshape(-1, 2) - all_img[-1].reshape(-1, 2)) ** 2, axis=1))))
        if not np.isfinite(val_error):
            continue
        last_val_error = val_error if last_val_error is None else min(last_val_error, val_error)
        if val_error > 1.0:
            continue

        table_vec = solution.x[:table_length]
        cam_from_tbl = pose(table_vec[3:6], Rotation.from_rotvec(table_vec[:3]).as_quat())
        if inverse(cam_from_tbl)[2, 3] <= 0 or not np.all(
            table_points(table_vec) @ cam_from_tbl[2, :3] + cam_from_tbl[2, 3] > 0
        ):
            continue
        tbl_err = reprojection_rmse(table_points(table_vec), table_pixels, cam_from_tbl, matrix, distortion)
        dist_penalty = 0.05 * max(0.0, float(np.max(np.abs(distortion))) - 1.5)
        score = float(tbl_err + 0.1 * val_error + dist_penalty)
        if best_refined is None or score < best_refined[0]:
            refined = replace(
                intrinsics,
                calibration_id="",
                camera_matrix=matrix,
                distortion_coefficients=distortion,
                calibration_date=datetime.now(UTC).isoformat(),
                reprojection_error_px=val_error,
                board_spec={**spec, "refined_with_table": True, "source_intrinsics_id": intrinsics.calibration_id},
            )
            best_refined = (score, table_vec, refined)

    if best_refined is not None:
        return best_refined[1], best_refined[2]
    if last_val_error is not None:
        raise ValueError(f"別の ChArUco 写真で再投影誤差が基準を超えました（{last_val_error:.2f} px）。")
    raise ValueError("机の端を含むレンズ補正を推定できませんでした。")


def fit_visible_table_layout(
    images: list[np.ndarray], intrinsics: CameraIntrinsics, board: MarkerBoardConfig, black_edge_m: float | None = None,
    *, paper_images: list[np.ndarray] | None = None,
) -> tuple[MarkerBoardConfig, HeadCameraExtrinsic, int, int, CameraIntrinsics]:
    """Fit coplanar tags using their registered sizes and verify against separate images."""
    detector = AprilTagDetector(board.family)
    sizes = {
        marker.marker_id: marker.size_m if black_edge_m is None else black_edge_m
        for marker in board.markers_for("world")
    }
    allowed_ids = set(sizes)
    observations = []
    for image in images:
        intrinsics.check_resolution(image.shape[1], image.shape[0])
        found = detector.detect(image, allowed_ids=allowed_ids)
        if len({d.marker_id for d in found}) != len(found):
            raise ValueError("同じ ID の机タグが複数映っています。校正に使う机の範囲を確認してください。")
        observations.append({tag.marker_id: tag for tag in found})
    repeated = {
        marker_id for marker_id in allowed_ids if sum(marker_id in view for view in observations) >= 2
    }
    if len(repeated) < 2:
        read_ids = sorted({marker_id for view in observations for marker_id in view})
        raise ValueError(f"読み取れた机タグは {read_ids} でした。2枚以上の黒枠全体を同時に映してください。")
    fit_index = max(range(len(observations)), key=lambda i: len(repeated & observations[i].keys()))
    fit = observations[fit_index]
    ids = sorted(repeated & fit.keys())
    if len(ids) < 2:
        raise ValueError("同じ画像に2枚以上の机タグを映してください。")
    anchor = 103 if 103 in ids else ids[0]
    other_ids = [marker_id for marker_id in ids if marker_id != anchor]
    ordered_ids = [anchor, *other_ids]
    squares = [marker_corners_local(sizes[marker_id]) for marker_id in ordered_ids]
    target = np.vstack([fit[marker_id].corners_px for marker_id in ordered_ids])
    k, distortion = intrinsics.camera_matrix, intrinsics.distortion_coefficients

    def object_points(values):
        points = [squares[0]]
        for square, (x, y, yaw) in zip(squares[1:], values[6:].reshape(-1, 3), strict=True):
            transform = pose([x, y, 0.0], Rotation.from_euler("z", yaw).as_quat())
            points.append(square @ transform[:3, :3].T + transform[:3, 3])
        return np.vstack(points)

    values, cam_from_table = _solve_planar_table_pose(fit[anchor], sizes[anchor], target, object_points, k, distortion)
    if paper_images is not None:
        values, intrinsics = _refine_camera_with_table(
            fit[anchor], sizes[anchor], object_points, target, intrinsics, paper_images
        )
        cam_from_table = pose(values[3:6], Rotation.from_rotvec(values[:3]).as_quat())
        if inverse(cam_from_table)[2, 3] <= 0 or not np.all(
            object_points(values) @ cam_from_table[2, :3] + cam_from_table[2, 3] > 0
        ):
            raise ValueError("補正後の机とカメラの位置関係を確認できませんでした。")
        k, distortion = intrinsics.camera_matrix, intrinsics.distortion_coefficients
    fitted_points = dict(zip(ordered_ids, object_points(values).reshape(-1, 4, 3), strict=True))
    fit_error = reprojection_rmse(object_points(values), target, cam_from_table, k, distortion)
    checks = [(fitted_points[tag.marker_id], tag.corners_px)
              for i, view in enumerate(observations) if i != fit_index
              for tag in view.values() if tag.marker_id in fitted_points]
    check_points, check_pixels = zip(*checks, strict=True)
    check_error = reprojection_rmse(np.vstack(check_points), np.vstack(check_pixels), cam_from_table, k, distortion)
    if not np.isfinite([fit_error, check_error]).all() or max(fit_error, check_error) > 1.0:
        per_tag = ", ".join(
            f"ID {mid}: {reprojection_rmse(fitted_points[mid], fit[mid].corners_px, cam_from_table, k, distortion):.2f}px"
            for mid in ordered_ids
        )
        raise TableProjectionError(
            f"机タグの写真が平面配置と一致しませんでした（推定 {fit_error:.2f} px、検証 {check_error:.2f} px / {per_tag}）。"
            "黒枠の実寸とタグの平らさを確認してください。"
            "画面の端で誤差が出る場合は、ChArUco 用紙を20〜30°傾けて端まで写しカメラの内部校正を取り直してください。"
        )

    transforms = {anchor: np.eye(4)}
    for marker_id, (x, y, yaw) in zip(other_ids, values[6:].reshape(-1, 3), strict=True):
        transforms[marker_id] = pose([x, y, 0.0], Rotation.from_euler("z", yaw).as_quat())
    layout = replace(
        board,
        calibration_id=f"optical-table-tag-{anchor}",
        world_axes_definition={
            "origin": f"AprilTag {anchor} centre",
            "x": f"AprilTag {anchor} printed right",
            "y": f"AprilTag {anchor} printed top",
            "z": "table normal upward (+Z)",
        },
        markers=[
            marker if marker.target != "world" else replace(
                marker, size_m=sizes.get(marker.marker_id, marker.size_m), enabled=marker.marker_id in transforms,
                body_from_marker=transforms.get(marker.marker_id, marker.body_from_marker),
            )
            for marker in board.markers
        ],
    )
    ext = HeadCameraExtrinsic(
        world_from_cam=inverse(cam_from_table),
        cam_from_world=cam_from_table,
        intrinsics_id=intrinsics.calibration_id,
        board_sha256=layout.table_sha256(),
        reprojection_rmse_px=check_error,
        visible_table_marker_ids=ids,
        calibrated_at=datetime.now(UTC).isoformat(),
    )
    return layout, ext, anchor, fit_index, intrinsics


def monitor_camera_movement(
    detections: list[TagDetection],
    locked_extrinsic: HeadCameraExtrinsic,
    intrinsics: CameraIntrinsics,
    board: MarkerBoardConfig,
    *,
    max_shift_m: float = 0.008,
    max_rot_deg: float = 1.5,
    max_reproj_px: float = 2.5,
) -> dict[str, Any]:
    """Validate that the fixed Head Camera has not moved relative to the locked Table World.

    Does NOT silently overwrite the World coordinate frame if movement is detected.
    """
    table_ids = {m.marker_id for m in board.markers_for("world", only_enabled=True)}
    table_dets = [d for d in detections if d.marker_id in table_ids]
    if not table_dets:
        return {
            "table_markers_visible": 0,
            "extrinsic_valid": True,
            "camera_moved": False,
            "status": "table_markers_occluded_using_locked_extrinsic",
            "shift_m": None,
            "rotation_deg": None,
            "reprojection_rmse_px": None,
        }

    specs_by_id = {m.marker_id: m for m in board.markers_for("world", only_enabled=True)}
    # Check pixel error under locked extrinsic first
    obj_pts = np.vstack([specs_by_id[d.marker_id].corners_in_body() for d in table_dets])
    img_pts = np.vstack([d.corners_px for d in table_dets])
    locked_rmse = reprojection_rmse(
        obj_pts,
        img_pts,
        locked_extrinsic.cam_from_world,
        intrinsics.camera_matrix,
        intrinsics.distortion_coefficients,
    )
    est = estimate_target_pose(
        "world",
        table_dets,
        board,
        intrinsics.camera_matrix,
        intrinsics.distortion_coefficients,
        previous_cam_from_body=locked_extrinsic.cam_from_world,
    )
    if not est.detected or est.cam_from_body is None:
        return {
            "table_markers_visible": len(table_dets),
            "extrinsic_valid": locked_rmse <= max_reproj_px,
            "camera_moved": locked_rmse > max_reproj_px,
            "status": "camera_moved_or_corrupted" if locked_rmse > max_reproj_px else "table_pnp_inconclusive",
            "shift_m": None,
            "rotation_deg": None,
            "reprojection_rmse_px": float(locked_rmse),
        }

    # Compare locked vs live camera pose in World (only trust full 6DoF shift when >=2 table markers seen)
    w_c_locked = locked_extrinsic.world_from_cam
    w_c_live = inverse(est.cam_from_body)
    shift_m = float(np.linalg.norm(w_c_live[:3, 3] - w_c_locked[:3, 3]))
    rot_deg = float(np.rad2deg(Rotation.from_matrix(w_c_live[:3, :3].T @ w_c_locked[:3, :3]).magnitude()))
    moved = (
        locked_rmse > max_reproj_px
        or (len(est.visible_marker_ids) >= 2 and (shift_m > max_shift_m or rot_deg > max_rot_deg))
    )
    return {
        "table_markers_visible": len(est.visible_marker_ids),
        "visible_ids": est.visible_marker_ids,
        "extrinsic_valid": not moved,
        "camera_moved": bool(moved),
        "status": "CAMERA_MOVED_RECALIBRATION_REQUIRED" if moved else "locked_extrinsic_verified",
        "shift_m": shift_m,
        "rotation_deg": rot_deg,
        "reprojection_rmse_px": float(locked_rmse),
    }


def validate_vision_profile(intrinsics, extrinsic, board, images=()):
    if not extrinsic.valid or extrinsic.intrinsics_id != intrinsics.calibration_id:
        raise ValueError("Table World was calibrated with different camera intrinsics")
    if extrinsic.board_sha256 not in (board.table_sha256(), board.content_sha256()):
        raise ValueError("Table marker layout changed. Recalibrate Table World")
    if any(img.shape[1::-1] != intrinsics.resolution for img in images):
        raise ValueError(f"Camera images must match the calibrated resolution {intrinsics.resolution}")


def fit_board_mount(top_and_side_fit, top_and_side_check):
    """Use simultaneous top and side observations with a withheld repeat sweep."""
    from .apriltag.detector import average_se3

    def relative(pairs):
        return [inverse(validate_pose(top)) @ validate_pose(side) for top, side in pairs]

    fit, check = relative(top_and_side_fit), relative(top_and_side_check)
    if len(fit) < 6 or len(check) < 3:
        raise ValueError("Capture both housing markers in at least six fit and three validation frames")
    if min(np.linalg.norm(np.ptp(np.asarray(pairs)[:, 0, :3, 3], axis=0)) for pairs in (
        top_and_side_fit, top_and_side_check
    )) < 0.02:
        raise ValueError("Move the board at least 20 mm through the view in each sweep")

    def residual(transform, samples):
        delta = np.asarray([inverse(transform) @ sample for sample in samples])
        return np.linalg.norm(delta[:, :3, 3], axis=1), np.rad2deg(
            Rotation.from_matrix(delta[:, :3, :3]).magnitude()
        )

    def score(candidate):
        distance_m, angle_deg = residual(candidate, fit)
        return np.median(1000 * distance_m + angle_deg)

    seed = min(fit, key=score)
    dist, angle = residual(seed, fit)
    good = (dist <= 0.010) & (angle <= 8.0)
    if good.sum() < max(5, 0.7 * len(fit)):
        raise ValueError("Housing markers moved relative to one another or their poses are ambiguous")
    transform = average_se3([value for value, keep in zip(fit, good, strict=True) if keep])
    dist, angle = residual(transform, check)
    metrics = {"validation_m": errors(dist), "validation_deg": errors(angle), "fit_inliers": int(good.sum())}
    if metrics["validation_m"]["p95"] > 0.010 or metrics["validation_deg"]["p95"] > 5.0:
        raise ValueError("Board relative pose failed the withheld sweep limit of 10 mm / 5 degrees")
    return validate_pose(transform), metrics


@dataclass
class RobotBaseRegistration:
    robot_from_world: np.ndarray  # rigid SE(3), det(R)=+1, NO arbitrary scaling!
    method: str  # "measured_kabsch_3d" | "measured_table_layout"
    metrics: dict[str, Any]
    calibrated_at: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": BASE_REG_SCHEMA,
            "robot_from_world": validate_pose(self.robot_from_world).tolist(),
            "scale": 1.0,  # Strictly rigid; never scale World
            "method": self.method,
            "metrics": self.metrics,
            "calibrated_at": self.calibrated_at,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> RobotBaseRegistration:
        return cls(
            robot_from_world=validate_pose(raw["robot_from_world"]),
            method=str(raw["method"]),
            metrics=dict(raw.get("metrics", {})),
            calibrated_at=str(raw.get("calibrated_at", "")),
        )

    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path) -> RobotBaseRegistration:
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def register_robot_base_from_points(
    fit_world_pts_m: list[list[float]] | np.ndarray,
    fit_robot_pts_m: list[list[float]] | np.ndarray,
    val_world_pts_m: list[list[float]] | np.ndarray,
    val_robot_pts_m: list[list[float]] | np.ndarray,
    *,
    max_error_m: float = 0.015,
) -> RobotBaseRegistration:
    """Rigid SE(3) Kabsch registration between shared Table World and Dual Scorpion Base (no scale)."""
    tf, metrics = fit_registration(
        fit_world_pts_m, fit_robot_pts_m, val_world_pts_m, val_robot_pts_m, max_error_m=max_error_m
    )
    return RobotBaseRegistration(
        robot_from_world=validate_pose(tf),
        method="measured_kabsch_3d",
        metrics=metrics,
        calibrated_at=datetime.now(UTC).isoformat(),
    )


def register_robot_base_from_table_layout(
    *,
    table_origin_in_robot_base_m: list[float] | tuple[float, float, float],
    table_yaw_deg: float = 0.0,
    measurement_basis: str = "Measured table workspace origin relative to Dual Scorpion base_link",
) -> RobotBaseRegistration:
    """Construct rigid SE(3) T_robot_world from measured tabletop origin and orientation in Robot Base."""
    if not measurement_basis.strip():
        raise ValueError("Provide a physical measurement_basis for the table-to-robot-base transform")
    pos = np.asarray(table_origin_in_robot_base_m, dtype=float)
    if pos.shape != (3,) or not np.isfinite(pos).all():
        raise ValueError("table_origin_in_robot_base_m must be 3 finite metres")
    quat = Rotation.from_euler("z", float(table_yaw_deg), degrees=True).as_quat()
    tf = pose(pos, quat)
    return RobotBaseRegistration(
        robot_from_world=tf,
        method="measured_table_layout",
        metrics={
            "table_origin_in_robot_base_m": pos.tolist(),
            "table_yaw_deg": float(table_yaw_deg),
            "measurement_basis": measurement_basis.strip(),
        },
        calibrated_at=datetime.now(UTC).isoformat(),
    )


def draw_world_axes_overlay(
    image: np.ndarray,
    extrinsic: HeadCameraExtrinsic,
    intrinsics: CameraIntrinsics,
    *,
    axis_length_m: float = 0.10,
) -> np.ndarray:
    """Draw the shared Table World origin and +X/+Y/+Z axes onto a Head Camera image."""
    out = image.copy()
    rvec, _ = cv2.Rodrigues(extrinsic.cam_from_world[:3, :3])
    tvec = extrinsic.cam_from_world[:3, 3].reshape(3, 1)
    cv2.drawFrameAxes(
        out,
        intrinsics.camera_matrix,
        intrinsics.distortion_coefficients,
        rvec,
        tvec,
        axis_length_m,
        2,
    )
    origin_2d, _ = cv2.projectPoints(
        np.zeros((1, 3), dtype=np.float64),
        rvec,
        tvec,
        intrinsics.camera_matrix,
        intrinsics.distortion_coefficients,
    )
    ox, oy = np.round(origin_2d.ravel()).astype(int)
    if 0 <= ox < out.shape[1] and 0 <= oy < out.shape[0]:
        cv2.putText(out, "World (0,0,0)", (ox + 6, oy - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA)
    return out
