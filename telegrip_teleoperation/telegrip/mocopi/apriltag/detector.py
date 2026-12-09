"""Real AprilTag (tag36h11) detection, subpixel corner refinement, and single-tag IPPE."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry import pose, validate_pose
from .board_config import marker_corners_local

_FAMILY_TO_CV2 = {
    "tag36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "tag25h9": cv2.aruco.DICT_APRILTAG_25h9,
    "tag16h5": cv2.aruco.DICT_APRILTAG_16h5,
}


@dataclass
class TagDetection:
    marker_id: int
    family: str
    corners_px: np.ndarray  # (4, 2) float64
    center_px: np.ndarray  # (2,) float64
    area_px2: float
    min_edge_px: float


@dataclass
class SingleTagPnP:
    detection: TagDetection
    size_m: float
    cam_from_marker: np.ndarray  # 4x4 primary IPPE pose
    cam_from_marker_alt: np.ndarray | None  # 4x4 secondary IPPE hypothesis
    reproj_rmse_px: float
    reproj_alt_rmse_px: float | None
    ambiguity_ratio: float  # alt_err / primary_err (>= 1.0; small => ambiguous)


def _polygon_area(pts: np.ndarray) -> float:
    x, y = pts[:, 0], pts[:, 1]
    return float(0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


class AprilTagDetector:
    """Wrapper over OpenCV's AprilTag detector with tuned subpixel refinement."""

    def __init__(self, family: str = "tag36h11", *, refine_method: str = "subpix"):
        if family not in _FAMILY_TO_CV2:
            raise ValueError(f"Unsupported AprilTag family: {family}")
        self.family = family
        self.dictionary = cv2.aruco.getPredefinedDictionary(_FAMILY_TO_CV2[family])
        params = cv2.aruco.DetectorParameters()
        if refine_method == "apriltag":
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        elif refine_method == "subpix":
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            params.cornerRefinementWinSize = 5
            params.cornerRefinementMinAccuracy = 0.05
        else:
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
        params.aprilTagQuadDecimate = 1.0
        params.aprilTagQuadSigma = 0.0
        params.minMarkerPerimeterRate = 0.015
        params.maxMarkerPerimeterRate = 4.0
        params.polygonalApproxAccuracyRate = 0.06
        params.minDistanceToBorder = 0
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)

    def detect(
        self,
        image: np.ndarray,
        *,
        allowed_ids: set[int] | None = None,
        min_edge_px: float = 12.0,
    ) -> list[TagDetection]:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        raw_corners, raw_ids, _ = self.detector.detectMarkers(gray)
        if raw_ids is None or len(raw_ids) == 0:
            return []
        detections: list[TagDetection] = []
        for pts, mid_arr in zip(raw_corners, raw_ids.ravel(), strict=True):
            mid = int(mid_arr)
            if allowed_ids is not None and mid not in allowed_ids:
                continue
            c = np.asarray(pts[0], dtype=np.float64)
            edges = np.linalg.norm(np.roll(c, -1, axis=0) - c, axis=1)
            min_e = float(edges.min())
            if min_e < min_edge_px:
                continue
            detections.append(
                TagDetection(
                    marker_id=mid,
                    family=self.family,
                    corners_px=c,
                    center_px=c.mean(axis=0),
                    area_px2=_polygon_area(c),
                    min_edge_px=min_e,
                )
            )
        return detections


def project_points(
    points_3d: np.ndarray,
    cam_from_obj: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray | None,
) -> np.ndarray:
    rvec, _ = cv2.Rodrigues(np.asarray(cam_from_obj[:3, :3], dtype=np.float64))
    tvec = np.asarray(cam_from_obj[:3, 3], dtype=np.float64).reshape(3, 1)
    dist = np.zeros(5, dtype=np.float64) if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64)
    projected, _ = cv2.projectPoints(np.asarray(points_3d, dtype=np.float64), rvec, tvec, camera_matrix, dist)
    return projected.reshape(-1, 2)


def reprojection_rmse(
    points_3d: np.ndarray,
    observed_2d: np.ndarray,
    cam_from_obj: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray | None,
) -> float:
    proj = project_points(points_3d, cam_from_obj, camera_matrix, dist_coeffs)
    err = np.linalg.norm(proj - np.asarray(observed_2d, dtype=np.float64), axis=1)
    return float(np.sqrt(np.mean(err**2)))


def solve_single_tag_pnp(
    detection: TagDetection,
    size_m: float,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray | None,
) -> SingleTagPnP | None:
    """Solve planar square PnP via IPPE_SQUARE, retaining both hypotheses for ambiguity check."""
    obj = marker_corners_local(size_m).astype(np.float64)
    img = np.asarray(detection.corners_px, dtype=np.float64).reshape(4, 1, 2)
    dist = np.zeros(5, dtype=np.float64) if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64)
    ok, rvecs, tvecs, reproj_errs = cv2.solvePnPGeneric(
        obj, img, camera_matrix, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if not ok or len(rvecs) == 0:
        return None
    poses: list[tuple[float, np.ndarray]] = []
    for rv, tv in zip(rvecs, tvecs, strict=True):
        rmat, _ = cv2.Rodrigues(np.asarray(rv, dtype=np.float64))
        tvec = np.asarray(tv, dtype=np.float64).ravel()
        if tvec[2] <= 0.01 or not np.isfinite(tvec).all():
            continue
        tf = np.eye(4, dtype=float)
        tf[:3, :3] = rmat
        tf[:3, 3] = tvec
        try:
            tf = validate_pose(tf)
        except ValueError:
            continue
        rmse = reprojection_rmse(obj, detection.corners_px, tf, camera_matrix, dist)
        poses.append((rmse, tf))
    if not poses:
        return None
    poses.sort(key=lambda item: item[0])
    err0, p0 = poses[0]
    if len(poses) > 1:
        err1, p1 = poses[1]
        ratio = float(err1 / max(err0, 1e-6))
    else:
        err1, p1, ratio = None, None, float("inf")
    return SingleTagPnP(
        detection=detection,
        size_m=float(size_m),
        cam_from_marker=p0,
        cam_from_marker_alt=p1,
        reproj_rmse_px=err0,
        reproj_alt_rmse_px=err1,
        ambiguity_ratio=ratio,
    )


def draw_detections_overlay(
    image: np.ndarray,
    detections: list[TagDetection],
    *,
    tag_poses: dict[int, np.ndarray] | None = None,
    camera_matrix: np.ndarray | None = None,
    dist_coeffs: np.ndarray | None = None,
    axis_length_m: float = 0.03,
    target_labels: dict[int, str] | None = None,
) -> np.ndarray:
    """Render corners, IDs, and optional 3D coordinate axes onto a BGR copy."""
    canvas = image.copy()
    palette = {"left": (255, 190, 50), "right": (50, 210, 120), "world": (60, 160, 255)}
    for det in detections:
        pts = np.round(det.corners_px).astype(int)
        label_side = (target_labels or {}).get(det.marker_id, "")
        color = palette.get(label_side, (0, 230, 230))
        cv2.polylines(canvas, [pts], True, color, 2, cv2.LINE_AA)
        for corner in pts:
            cv2.circle(canvas, tuple(corner), 3, (0, 0, 255), -1, cv2.LINE_AA)
        cx, cy = int(round(det.center_px[0])), int(round(det.center_px[1]))
        tag_text = f"ID {det.marker_id}" + (f" ({label_side})" if label_side else "")
        cv2.putText(canvas, tag_text, (cx - 24, cy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        if tag_poses and camera_matrix is not None and det.marker_id in tag_poses:
            tf = tag_poses[det.marker_id]
            rvec, _ = cv2.Rodrigues(tf[:3, :3])
            tvec = tf[:3, 3].reshape(3, 1)
            dist = np.zeros(5, dtype=np.float64) if dist_coeffs is None else dist_coeffs
            cv2.drawFrameAxes(canvas, camera_matrix, dist, rvec, tvec, axis_length_m, 2)
    return canvas


def se3_from_rotvec_trans(vec6: np.ndarray) -> np.ndarray:
    tf = np.eye(4, dtype=float)
    tf[:3, :3] = Rotation.from_rotvec(vec6[:3]).as_matrix()
    tf[:3, 3] = vec6[3:]
    return tf


def rotvec_trans_from_se3(tf: np.ndarray) -> np.ndarray:
    return np.r_[Rotation.from_matrix(tf[:3, :3]).as_rotvec(), tf[:3, 3]]


def average_se3(poses: list[np.ndarray], weights: np.ndarray | None = None) -> np.ndarray:
    if len(poses) == 1:
        return poses[0].copy()
    w = np.ones(len(poses), dtype=float) if weights is None else np.asarray(weights, dtype=float)
    w = w / max(w.sum(), 1e-12)
    rots = Rotation.from_matrix([p[:3, :3] for p in poses])
    rmean = rots.mean(weights=w).as_matrix()
    tmean = np.sum(np.asarray([p[:3, 3] for p in poses]) * w[:, None], axis=0)
    return pose(tmean, Rotation.from_matrix(rmean).as_quat())
