"""Multi-marker joint 6DoF pose optimization with outlier rejection & ambiguity handling."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ..geometry import inverse, validate_pose
from .board_config import MarkerBoardConfig, MarkerSpec
from .detector import (
    TagDetection,
    project_points,
    reprojection_rmse,
    rotvec_trans_from_se3,
    se3_from_rotvec_trans,
    solve_single_tag_pnp,
)


@dataclass
class MultiMarkerEstimate:
    target: str
    detected: bool
    world_from_body: np.ndarray | None  # 4x4 SE(3), or None when undetected
    cam_from_body: np.ndarray | None
    reprojection_rmse_px: float | None
    confidence: float  # [0, 1]
    visible_marker_ids: list[int] = field(default_factory=list)
    rejected_outlier_ids: list[int] = field(default_factory=list)
    used_moving_finger: bool = False
    single_marker_ambiguous: bool = False
    normal_diversity_deg: float = 0.0
    per_marker_reproj_px: dict[int, float] = field(default_factory=dict)
    status: str = "not_detected"

    def to_dict(self) -> dict[str, Any]:
        return {
            "target": self.target,
            "detected": bool(self.detected),
            "world_from_body": self.world_from_body.tolist() if self.world_from_body is not None else None,
            "cam_from_body": self.cam_from_body.tolist() if self.cam_from_body is not None else None,
            "reprojection_rmse_px": self.reprojection_rmse_px,
            "confidence": float(self.confidence),
            "visible_marker_ids": list(self.visible_marker_ids),
            "rejected_outlier_ids": list(self.rejected_outlier_ids),
            "used_moving_finger": bool(self.used_moving_finger),
            "single_marker_ambiguous": bool(self.single_marker_ambiguous),
            "normal_diversity_deg": float(self.normal_diversity_deg),
            "per_marker_reproj_px": {int(k): float(v) for k, v in self.per_marker_reproj_px.items()},
            "status": self.status,
        }


def _refine_joint_pnp(
    init_cam_from_body: np.ndarray,
    obj_points: np.ndarray,
    img_points: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray | None,
    *,
    weights: np.ndarray | None = None,
    loss: str = "soft_l1",
    f_scale: float = 2.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Optimize T_cam_body over all 3D-2D marker corner pairs jointly."""
    x0 = rotvec_trans_from_se3(init_cam_from_body)
    w = np.ones(len(obj_points), dtype=float) if weights is None else np.asarray(weights, dtype=float)
    w_sqrt = np.sqrt(w)[:, None]

    def residuals(vec6: np.ndarray) -> np.ndarray:
        tf = se3_from_rotvec_trans(vec6)
        # Ensure positive Z in front of camera
        pts_cam = (tf[:3, :3] @ obj_points.T).T + tf[:3, 3]
        if np.any(pts_cam[:, 2] <= 0.02):
            return np.full(len(obj_points) * 2, 1e4, dtype=float)
        proj = project_points(obj_points, tf, camera_matrix, dist_coeffs)
        return ((proj - img_points) * w_sqrt).ravel()

    res = least_squares(residuals, x0, loss=loss, f_scale=f_scale, max_nfev=60, ftol=1e-7, xtol=1e-7)
    tf_opt = validate_pose(se3_from_rotvec_trans(res.x))
    proj_opt = project_points(obj_points, tf_opt, camera_matrix, dist_coeffs)
    corner_errors = np.linalg.norm(proj_opt - img_points, axis=1)
    return tf_opt, corner_errors


def _normal_diversity_deg(specs: list[MarkerSpec], jaw_deg: float | None) -> float:
    if len(specs) < 2:
        return 0.0
    normals = [spec.body_from_marker_at(jaw_deg if spec.rigidity == "moving_finger" else None)[:3, 2] for spec in specs]
    max_ang = 0.0
    for i in range(len(normals)):
        for j in range(i + 1, len(normals)):
            ang = float(np.rad2deg(np.arccos(np.clip(np.dot(normals[i], normals[j]), -1.0, 1.0))))
            max_ang = max(max_ang, ang)
    return max_ang


def estimate_target_pose(
    target: str,
    detections: list[TagDetection],
    board: MarkerBoardConfig,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray | None,
    *,
    world_from_cam: np.ndarray | None = None,
    previous_cam_from_body: np.ndarray | None = None,
    imu_cam_from_body_rot: np.ndarray | None = None,
    jaw_cad_deg: float | None = None,
    include_moving_finger: bool = True,
    max_reproj_px: float = 3.5,
    outlier_reproj_px: float = 6.0,
) -> MultiMarkerEstimate:
    """Estimate 6DoF rigid body pose for ``left``, ``right``, or ``world`` from visible AprilTags.

    Never fabricates a pose when zero valid markers are detected.
    """
    specs_by_id = {
        m.marker_id: m
        for m in board.markers_for(
            target,
            include_moving=include_moving_finger and jaw_cad_deg is not None,
            only_enabled=True,
        )
        if target == "world" or m.rigidity == "fixed_body" or (
            include_moving_finger and m.rigidity == "moving_finger"
        )
    }
    matched = [(det, specs_by_id[det.marker_id]) for det in detections if det.marker_id in specs_by_id]
    if not matched:
        return MultiMarkerEstimate(
            target=target,
            detected=False,
            world_from_body=None,
            cam_from_body=None,
            reprojection_rmse_px=None,
            confidence=0.0,
            status="no_markers_detected",
        )

    # Solve single-tag IPPE hypotheses to get candidate body poses
    candidates: list[tuple[TagDetection, MarkerSpec, np.ndarray, np.ndarray | None, float]] = []
    for det, spec in matched:
        pnp = solve_single_tag_pnp(det, spec.size_m, camera_matrix, dist_coeffs)
        if pnp is None:
            continue
        b_m = spec.body_from_marker_at(jaw_cad_deg if spec.rigidity == "moving_finger" else None)
        m_b = inverse(b_m)
        c_b0 = validate_pose(pnp.cam_from_marker @ m_b)
        c_b1 = validate_pose(pnp.cam_from_marker_alt @ m_b) if pnp.cam_from_marker_alt is not None else None
        candidates.append((det, spec, c_b0, c_b1, pnp.ambiguity_ratio))

    if not candidates:
        return MultiMarkerEstimate(
            target=target,
            detected=False,
            world_from_body=None,
            cam_from_body=None,
            reprojection_rmse_px=None,
            confidence=0.0,
            status="pnp_failed",
        )

    # Prefer fixed-body/fixed-finger markers over moving-finger markers as primary anchor
    fixed_candidates = [c for c in candidates if c[1].rigidity != "moving_finger"]
    if not fixed_candidates and jaw_cad_deg is None:
        return MultiMarkerEstimate(
            target=target,
            detected=False,
            world_from_body=None,
            cam_from_body=None,
            reprojection_rmse_px=None,
            confidence=0.0,
            status="moving_finger_only_without_encoder",
        )

    # Build initial guess: evaluate all IPPE hypotheses (plus previous / EPnP if >=2 markers)
    all_obj = np.vstack(
        [
            spec.corners_in_body(jaw_cad_deg if spec.rigidity == "moving_finger" else None)
            for _, spec, *_ in candidates
        ]
    )
    all_img = np.vstack([det.corners_px for det, *_ in candidates])
    init_hypotheses: list[np.ndarray] = []
    if previous_cam_from_body is not None:
        init_hypotheses.append(validate_pose(previous_cam_from_body))
    if len(candidates) >= 2:
        dist = np.zeros(5, dtype=np.float64) if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64)
        ok, rv, tv = cv2.solvePnP(
            all_obj.astype(np.float64),
            all_img.reshape(-1, 1, 2).astype(np.float64),
            camera_matrix,
            dist,
            flags=cv2.SOLVEPNP_SQPNP,
        )
        if ok and tv.ravel()[2] > 0.01:
            rm, _ = cv2.Rodrigues(rv)
            tf_sq = np.eye(4, dtype=float)
            tf_sq[:3, :3] = rm
            tf_sq[:3, 3] = tv.ravel()
            init_hypotheses.append(validate_pose(tf_sq))
    for _, _, c_b0, c_b1, _ in candidates:
        init_hypotheses.append(c_b0)
        if c_b1 is not None:
            init_hypotheses.append(c_b1)

    # Pick hypothesis with best score (reprojection error + soft temporal/IMU orientation prior when ambiguous)
    best_init = None
    best_score = float("inf")
    for hyp in init_hypotheses:
        err = reprojection_rmse(all_obj, all_img, hyp, camera_matrix, dist_coeffs)
        prior = 0.0
        if len(candidates) == 1:
            ref_rot = imu_cam_from_body_rot if imu_cam_from_body_rot is not None else (
                previous_cam_from_body[:3, :3] if previous_cam_from_body is not None else None
            )
            if ref_rot is not None:
                ang_rad = Rotation.from_matrix(hyp[:3, :3].T @ ref_rot).magnitude()
                prior = 1.5 * ang_rad  # disambiguate planar flip (~180 deg) when single marker is ambiguous
        score = err + prior
        if score < best_score:
            best_score = score
            best_init = hyp

    assert best_init is not None

    # Iterative outlier rejection across markers
    active = list(candidates)
    rejected_ids: list[int] = []
    cam_from_body = best_init
    for _ in range(3):
        obj_parts = []
        img_parts = []
        w_parts = []
        for det, spec, *_ in active:
            pts_b = spec.corners_in_body(jaw_cad_deg if spec.rigidity == "moving_finger" else None)
            obj_parts.append(pts_b)
            img_parts.append(det.corners_px)
            # Weight fixed body/finger markers higher than moving finger and scale by pixel area
            base_w = 0.6 if spec.rigidity == "moving_finger" else 1.0
            area_w = np.clip(det.area_px2 / 1600.0, 0.35, 1.5)
            w_parts.append(np.full(4, base_w * area_w))
        obj_arr = np.vstack(obj_parts)
        img_arr = np.vstack(img_parts)
        w_arr = np.concatenate(w_parts)
        cam_from_body, _ = _refine_joint_pnp(
            cam_from_body, obj_arr, img_arr, camera_matrix, dist_coeffs, weights=w_arr
        )
        per_marker_err: list[tuple[int, float]] = []
        for i, (det, spec, *_) in enumerate(active):
            pts_b = spec.corners_in_body(jaw_cad_deg if spec.rigidity == "moving_finger" else None)
            e = reprojection_rmse(pts_b, det.corners_px, cam_from_body, camera_matrix, dist_coeffs)
            per_marker_err.append((i, e))
        worst_idx, worst_err = max(per_marker_err, key=lambda x: x[1])
        if len(active) > 1 and worst_err > outlier_reproj_px:
            rejected_ids.append(active[worst_idx][0].marker_id)
            active.pop(worst_idx)
        else:
            break

    # Final unweighted reprojection diagnostics
    per_marker_px: dict[int, float] = {}
    final_obj, final_img = [], []
    for det, spec, *_ in active:
        pts_b = spec.corners_in_body(jaw_cad_deg if spec.rigidity == "moving_finger" else None)
        per_marker_px[det.marker_id] = reprojection_rmse(pts_b, det.corners_px, cam_from_body, camera_matrix, dist_coeffs)
        final_obj.append(pts_b)
        final_img.append(det.corners_px)
    final_rmse = reprojection_rmse(
        np.vstack(final_obj), np.vstack(final_img), cam_from_body, camera_matrix, dist_coeffs
    )
    if final_rmse > max_reproj_px * 2.5 and len(active) == 1:
        # Reject grossly corrupted single-marker fit
        return MultiMarkerEstimate(
            target=target,
            detected=False,
            world_from_body=None,
            cam_from_body=None,
            reprojection_rmse_px=final_rmse,
            confidence=0.0,
            rejected_outlier_ids=[active[0][0].marker_id, *rejected_ids],
            status="reprojection_error_exceeded",
        )

    active_specs = [spec for _, spec, *_ in active]
    fixed_count = sum(1 for spec in active_specs if spec.rigidity != "moving_finger")
    used_moving = any(spec.rigidity == "moving_finger" for spec in active_specs)
    diversity = _normal_diversity_deg(active_specs, jaw_cad_deg)
    single_ambiguous = len(active) == 1 and active[0][4] < 1.8

    # Confidence scoring: drops significantly for single marker, planar ambiguity, or high reproj
    count_score = min(1.0, 0.45 + 0.25 * fixed_count + (0.10 if used_moving else 0.0))
    if len(active) == 1:
        count_score = min(count_score, 0.55 if not single_ambiguous else 0.35)
    err_score = float(np.clip(1.0 - max(0.0, final_rmse - 0.5) / max(max_reproj_px, 1.0), 0.1, 1.0))
    area_score = float(np.clip(max(det.area_px2 for det, *_ in active) / 900.0, 0.35, 1.0))
    diversity_bonus = 1.0 if len(active) == 1 or diversity < 10.0 else float(np.clip(0.9 + 0.1 * min(diversity / 45.0, 1.0), 0.9, 1.0))
    confidence = float(np.clip(count_score * err_score * area_score * diversity_bonus, 0.0, 1.0))

    world_from_body = validate_pose(world_from_cam @ cam_from_body) if world_from_cam is not None else None
    status = (
        "ok_multi_marker"
        if len(active) >= 2
        else "low_confidence_single_ambiguous"
        if single_ambiguous
        else "ok_single_marker_reduced_confidence"
    )
    if final_rmse > max_reproj_px:
        status = "low_confidence_high_reprojection"
        confidence = min(confidence, 0.4)

    return MultiMarkerEstimate(
        target=target,
        detected=True,
        world_from_body=world_from_body,
        cam_from_body=cam_from_body,
        reprojection_rmse_px=final_rmse,
        confidence=confidence,
        visible_marker_ids=[det.marker_id for det, *_ in active],
        rejected_outlier_ids=rejected_ids,
        used_moving_finger=used_moving,
        single_marker_ambiguous=single_ambiguous,
        normal_diversity_deg=diversity,
        per_marker_reproj_px=per_marker_px,
        status=status,
    )
