"""HumanGripper rigid-body Transform Tree and TCP calibration modes (CAD/Marker/Pivot/Manual/Zero)."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import UTC, datetime
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from .apriltag.board_config import JAW_AXIS_IN_LINK7, LINK7_FROM_TCP_M, MarkerBoardConfig
from .dataset.gripper_calibration import fit_orientation, fit_pivot, transforms
from .geometry import pose, validate_pose

TCP_CAL_SCHEMA = "dual_scorpion.human_gripper_tcp_tree.v1"
TCP_CALIBRATION_MODES = ("cad", "marker", "pivot", "optical_pivot", "manual", "zero_offset")

# Exact With Camera CAD fixed-finger contact point relative to TCP (from with_camera_cad.py)
CAD_TCP_TO_CONTACT_M = {
    "left": np.array([0.03308921595275045, 0.07984682825978451, -0.016766227882067906], dtype=float),
    "right": np.array([-0.03308921595275045, 0.07984682825978451, -0.016766227882067906], dtype=float),
}
# Exact Innomaker U20CAM wrist camera mount relative to link_7 (from with_camera/urdf/scorpion.urdf)
CAD_LINK7_TO_WRIST_CAM = {
    "left": pose(
        [-0.00376608694391, -0.00660913964935, 0.0737597671839],
        Rotation.from_euler("xyz", [-0.019324962628, 0.443727003833, 1.56249911333]).as_quat(),
    ),
    "right": pose(
        [0.00376608694391, -0.00660913964935, 0.0737597671839],
        Rotation.from_euler("xyz", [0.019324962628, 0.443727003833, 1.57909354026]).as_quat(),
    ),
}
# Grasp center between TPU pads in TCP frame at nominal zero-jaw (approximate fingertip pad midpoint)
CAD_TCP_TO_GRASP_BASE_M = {
    "left": np.array([0.020, 0.062, -0.018], dtype=float),
    "right": np.array([-0.020, 0.062, -0.018], dtype=float),
}


@dataclass
class GripperFrameTree:
    """Transform tree rooted at one HumanGripper fixed body (link_7)."""

    side: str
    mode: str  # "cad" | "marker" | "pivot" | "manual" | "zero_offset"
    body_from_tcp: np.ndarray  # 4x4 SE(3): link_7 -> TCP (fixed zero-jaw link_8 axis)
    tcp_from_fixed_contact_m: np.ndarray  # 3D fixed-finger contact point in TCP frame
    body_from_imu: np.ndarray  # 4x4 SE(3): link_7 -> IMU frame
    body_from_wrist_cam: np.ndarray  # 4x4 SE(3): link_7 -> Wrist Camera frame
    jaw_axis_in_body: np.ndarray
    jaw_origin_in_body: np.ndarray
    encoder_zero_count: int | None
    diagnostic_only: bool = False
    pivot_evaluation: dict[str, Any] | None = None
    calibrated_at: str = ""

    def world_tcp_from_body(self, world_from_body: np.ndarray) -> np.ndarray:
        return validate_pose(np.asarray(world_from_body, dtype=float) @ self.body_from_tcp)

    def world_fixed_contact_from_body(self, world_from_body: np.ndarray) -> np.ndarray:
        tcp = self.world_tcp_from_body(world_from_body)
        return tcp[:3, 3] + tcp[:3, :3] @ self.tcp_from_fixed_contact_m

    def body_from_moving_finger(self, jaw_cad_deg: float) -> np.ndarray:
        rot = Rotation.from_rotvec(self.jaw_axis_in_body * np.deg2rad(float(jaw_cad_deg))).as_matrix()
        tf = np.eye(4, dtype=float)
        tf[:3, :3] = rot
        tf[:3, 3] = self.jaw_origin_in_body
        return validate_pose(tf)

    def body_from_grasp_center(self, jaw_cad_deg: float) -> np.ndarray:
        """Estimate grasp midpoint between fixed TPU pad and moving jaw TPU pad in body frame."""
        fixed_pad_tcp = np.array(
            [0.026 if self.side == "left" else -0.026, 0.063, -0.0175], dtype=float
        )
        fixed_pad_body = (self.body_from_tcp[:3, :3] @ fixed_pad_tcp) + self.body_from_tcp[:3, 3]
        moving_pad_jaw = np.array(
            [0.014 if self.side == "left" else -0.014, 0.064, -0.019], dtype=float
        )
        t_jaw = self.body_from_moving_finger(jaw_cad_deg)
        moving_pad_body = (t_jaw[:3, :3] @ moving_pad_jaw) + t_jaw[:3, 3]
        mid = 0.5 * (fixed_pad_body + moving_pad_body)
        tf = self.body_from_tcp.copy()
        tf[:3, 3] = mid
        return validate_pose(tf)

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": TCP_CAL_SCHEMA,
            "side": self.side,
            "mode": self.mode,
            "diagnostic_only": bool(self.diagnostic_only),
            "body_from_tcp": validate_pose(self.body_from_tcp).tolist(),
            "tcp_from_fixed_contact_m": np.asarray(self.tcp_from_fixed_contact_m, dtype=float).tolist(),
            "body_from_imu": validate_pose(self.body_from_imu).tolist(),
            "body_from_wrist_cam": validate_pose(self.body_from_wrist_cam).tolist(),
            "jaw_axis_in_body": np.asarray(self.jaw_axis_in_body, dtype=float).tolist(),
            "jaw_origin_in_body": np.asarray(self.jaw_origin_in_body, dtype=float).tolist(),
            "encoder_zero_count": self.encoder_zero_count,
            "pivot_evaluation": self.pivot_evaluation,
            "calibrated_at": self.calibrated_at,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> GripperFrameTree:
        return cls(
            side=str(raw["side"]),
            mode=str(raw["mode"]),
            body_from_tcp=validate_pose(raw["body_from_tcp"]),
            tcp_from_fixed_contact_m=np.asarray(raw["tcp_from_fixed_contact_m"], dtype=float),
            body_from_imu=validate_pose(raw["body_from_imu"]),
            body_from_wrist_cam=validate_pose(raw["body_from_wrist_cam"]),
            jaw_axis_in_body=np.asarray(raw["jaw_axis_in_body"], dtype=float),
            jaw_origin_in_body=np.asarray(raw["jaw_origin_in_body"], dtype=float),
            encoder_zero_count=raw.get("encoder_zero_count"),
            diagnostic_only=bool(raw.get("diagnostic_only", False)),
            pivot_evaluation=raw.get("pivot_evaluation"),
            calibrated_at=str(raw.get("calibrated_at", "")),
        )


def build_tcp_tree(
    side: str,
    mode: str,
    *,
    board: MarkerBoardConfig | None = None,
    body_from_imu: np.ndarray | None = None,
    manual_body_from_tcp: np.ndarray | None = None,
    marker_id: int | None = None,
    marker_from_tcp: np.ndarray | None = None,
    encoder_zero_count: int | None = None,
    pivot_fit_poses: list[np.ndarray] | np.ndarray | None = None,
    pivot_val_poses: list[np.ndarray] | np.ndarray | None = None,
    pivot_thresholds: dict[str, Any] | None = None,
    orientation_pairs: tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None = None,
    measured_tcp_to_contact_m: np.ndarray | None = None,
) -> GripperFrameTree:
    """Build a HumanGripper Transform Tree using CAD/Marker/Pivot/Manual/Zero-Offset calibration.

    Notice:
    - ``cad`` mode uses the exact With Camera URDF ``link7_from_tcp`` transform (Pivot NOT required!).
    - ``zero_offset`` sets ``body_from_tcp = I`` and ``tcp_from_fixed_contact_m = [0,0,0]``
      explicitly for diagnostic isolation only.
    - ``pivot`` evaluates fixed-point rotation accuracy (and can verify CAD/Marker/IMU-to-TCP).
    """
    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")
    if mode not in TCP_CALIBRATION_MODES:
        raise ValueError(f"Unsupported TCP mode {mode!r}; choose from {TCP_CALIBRATION_MODES}")

    cad_body_from_tcp = pose(LINK7_FROM_TCP_M[side], [0.0, 0.0, 0.0, 1.0])
    contact_m = CAD_TCP_TO_CONTACT_M[side].copy()
    wrist_cam = CAD_LINK7_TO_WRIST_CAM[side].copy()
    imu_tf = validate_pose(body_from_imu) if body_from_imu is not None else np.eye(4, dtype=float)
    diagnostic_only = False
    pivot_eval = None

    if mode == "cad":
        if board is not None and side in board.body_from_tcp:
            body_from_tcp = validate_pose(board.body_from_tcp[side])
        else:
            body_from_tcp = cad_body_from_tcp
    elif mode == "marker":
        if board is None or marker_id is None or marker_from_tcp is None:
            raise ValueError("marker mode requires board, marker_id, and measured marker_from_tcp")
        spec = board.by_id()[marker_id]
        if spec.target != side or spec.rigidity == "moving_finger":
            raise ValueError("marker_id must refer to a rigid marker on the selected side")
        body_from_tcp = validate_pose(spec.body_from_marker @ validate_pose(marker_from_tcp))
    elif mode == "manual":
        if manual_body_from_tcp is None:
            raise ValueError("manual mode requires manual_body_from_tcp 4x4 transform")
        body_from_tcp = validate_pose(manual_body_from_tcp)
    elif mode == "zero_offset":
        diagnostic_only = True
        body_from_tcp = np.eye(4, dtype=float)
        contact_m = np.zeros(3, dtype=float)
    elif mode == "optical_pivot":
        if pivot_fit_poses is None or pivot_val_poses is None or orientation_pairs is None:
            raise ValueError("Optical TCP needs separate pivot sweeps and keyed orientation fit and validation poses")
        contact_m = np.asarray(measured_tcp_to_contact_m, dtype=float)
        if contact_m.shape != (3,) or not np.isfinite(contact_m).all():
            raise ValueError("Measure the fixed point in the desired TCP frame and enter its XYZ in metres")
        rotation, orientation_metrics = fit_orientation(*orientation_pairs, max_error_deg=5.0)
        fit, check = transforms(pivot_fit_poses), transforms(pivot_val_poses)
        if len(fit) == len(check) and np.allclose(fit, check, atol=1e-8, rtol=0):
            raise ValueError("Record an independent second pivot sweep")
        pivot_eval = fit_pivot(fit, check, max_validation_p95_m=0.010, **(pivot_thresholds or {}))
        if pivot_eval["validation"]["pivot"]["fixed_point_error_m"]["rmse"] > 0.010:
            raise ValueError("Independent optical pivot RMSE exceeds 10 mm")
        offset = np.asarray(pivot_eval["offset_m"])
        anchor = np.asarray(pivot_eval["fixed_point_m"])
        residual = fit[:, :3, :3] @ offset + fit[:, :3, 3] - anchor
        singular = np.asarray(pivot_eval["singular_values"])
        accepted = len(fit) - pivot_eval["rejected"]
        # Largest parameter standard error bounds the marginal offset errors.
        inliers = np.linalg.norm(residual, axis=1) <= pivot_eval["inlier_threshold_m"]
        sigma = np.linalg.norm(residual[inliers]) / np.sqrt(3 * accepted - 6)
        pivot_eval.update(
            orientation=orientation_metrics,
            fit_samples=len(fit),
            validation_samples=len(check),
            inlier_ratio=accepted / len(fit),
            offset_std_upper_bound_m=float(sigma / singular[-1]),
        )
        body_from_tcp = np.eye(4)
        body_from_tcp[:3, :3] = rotation
        body_from_tcp[:3, 3] = offset - rotation @ contact_m
    else:  # legacy optical diagnostic against CAD axes
        if pivot_fit_poses is None or pivot_val_poses is None:
            raise ValueError("pivot mode requires independent pivot_fit_poses and pivot_val_poses")
        # Fit body -> fixed contact point, then subtract contact vector in TCP to verify CAD TCP!
        kw = dict(pivot_thresholds or {})
        piv = fit_pivot(pivot_fit_poses, pivot_val_poses, cad_offset=cad_body_from_tcp[:3, 3] + contact_m, **kw)
        body_to_contact = np.asarray(piv["offset_m"], dtype=float)
        body_from_tcp = cad_body_from_tcp.copy()
        body_from_tcp[:3, 3] = body_to_contact - body_from_tcp[:3, :3] @ contact_m
        pivot_eval = {
            "fitted_body_to_contact_m": body_to_contact.tolist(),
            "cad_body_to_contact_m": (cad_body_from_tcp[:3, 3] + contact_m).tolist(),
            "cad_vs_pivot_diff_mm": float(
                np.linalg.norm(body_to_contact - (cad_body_from_tcp[:3, 3] + contact_m)) * 1000.0
            ),
            "validation_dispersion_p95_m": piv["validation"]["pivot"]["dispersion_m"]["p95"],
            "repeatability_m": piv["repeatability_m"],
        }

    # Optional independent fixed-point rotation evaluation even in CAD/Marker modes
    if mode in ("cad", "marker") and pivot_val_poses is not None and len(pivot_val_poses) >= 8:
        poses = np.asarray(pivot_val_poses, dtype=float)
        body_to_contact = body_from_tcp[:3, 3] + body_from_tcp[:3, :3] @ contact_m
        pts = poses[:, :3, 3] + poses[:, :3, :3] @ body_to_contact
        center = pts.mean(axis=0)
        dists = np.linalg.norm(pts - center, axis=1)
        pivot_eval = {
            "evaluation_only": True,
            "fixed_point_rotation_rmse_m": float(np.sqrt(np.mean(dists**2))),
            "fixed_point_rotation_p95_m": float(np.percentile(dists, 95)),
            "fixed_point_rotation_max_m": float(dists.max()),
        }

    return GripperFrameTree(
        side=side,
        mode=mode,
        body_from_tcp=body_from_tcp,
        tcp_from_fixed_contact_m=contact_m,
        body_from_imu=imu_tf,
        body_from_wrist_cam=wrist_cam,
        jaw_axis_in_body=JAW_AXIS_IN_LINK7[side].copy(),
        jaw_origin_in_body=LINK7_FROM_TCP_M[side].copy(),
        encoder_zero_count=encoder_zero_count,
        diagnostic_only=diagnostic_only,
        pivot_evaluation=pivot_eval,
        calibrated_at=datetime.now(UTC).isoformat(),
    )
