"""Offline batch factor-graph / MAP trajectory smoother (distinct from causal online ESKF)."""

from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation, Slerp

from ..apriltag.pose_estimator import MultiMarkerEstimate
from ..geometry import validate_pose
from ..imu.base import GripperImuSample
from ..imu.calibration import ImuCalibration
from .eskf import EskfConfig, GripperESKF
from .states import FusedPoseState, TrackingState


def smooth_episode_trajectory(
    side: str,
    timestamps_s: np.ndarray,
    tag_estimates: list[MultiMarkerEstimate],
    imu_samples: list[GripperImuSample] | None = None,
    *,
    imu_calibration: ImuCalibration | None = None,
    config: EskfConfig | None = None,
) -> list[FusedPoseState]:
    """Run causal ESKF forward, then optimize the full trajectory via factor-graph smoothing.

    Uses both past and future observations inside the recorded episode (offline batch only!).
    Segments with occlusions longer than ``max_occlusion_s`` remain flagged ``TRACKING_LOST``.
    """
    cfg = config or EskfConfig()
    stamps = np.asarray(timestamps_s, dtype=float)
    n = len(stamps)
    if n == 0 or len(tag_estimates) != n:
        raise ValueError("timestamps_s and tag_estimates must have equal nonzero length")

    imu_list = sorted(imu_samples or [], key=lambda s: s.timestamp_s)
    eskf = GripperESKF(side, imu_calibration=imu_calibration, config=cfg)

    # 1. Causal ESKF pass provides valid/lost segmentation + bias estimates + nominal initialization
    imu_idx = 0
    causal: list[FusedPoseState] = []
    for k in range(n):
        t_k = float(stamps[k])
        while imu_idx < len(imu_list) and imu_list[imu_idx].timestamp_s <= t_k:
            eskf.predict_imu(imu_list[imu_idx])
            imu_idx += 1
        causal.append(eskf.update_apriltag(tag_estimates[k], t_k))

    # Identify contiguous valid segments (where tracking is not LOST)
    valid_indices = [k for k, st in enumerate(causal) if st.valid and st.world_from_body is not None]
    if len(valid_indices) < 2:
        for st in causal:
            st.mode = "offline_smoothing"
        return causal

    # Split into contiguous valid intervals separated by TRACKING_LOST
    segments: list[list[int]] = []
    cur: list[int] = [valid_indices[0]]
    for idx in valid_indices[1:]:
        if idx == cur[-1] + 1:
            cur.append(idx)
        else:
            segments.append(cur)
            cur = [idx]
    segments.append(cur)

    # Pre-index IMU orientations/gyros for relative-rotation factors
    r_body_imu = (
        imu_calibration.body_from_imu[:3, :3] if imu_calibration is not None else np.eye(3, dtype=float)
    )
    b_g = eskf.b_g.copy()
    imu_t = np.asarray([s.timestamp_s for s in imu_list], dtype=float) if imu_list else np.empty(0)
    imu_rots = None
    if len(imu_list) >= 2:
        if all(s.gyro_rads is not None for s in imu_list):
            rmats = [np.eye(3, dtype=float)]
            for i in range(1, len(imu_list)):
                dt = float(imu_t[i] - imu_t[i - 1])
                w_mid = 0.5 * ((imu_list[i - 1].gyro_rads - b_g) + (imu_list[i].gyro_rads - b_g))
                rmats.append(rmats[-1] @ Rotation.from_rotvec((r_body_imu @ w_mid) * dt).as_matrix())
            imu_rots = Slerp(imu_t, Rotation.from_matrix(np.asarray(rmats)))
        elif all(s.orientation_xyzw is not None for s in imu_list):
            mats = [
                r_body_imu @ Rotation.from_quat(s.orientation_xyzw).as_matrix() @ r_body_imu.T
                for s in imu_list
            ]
            imu_rots = Slerp(imu_t, Rotation.from_matrix(np.asarray(mats)))

    smoothed = list(causal)
    for seg in segments:
        if len(seg) < 3:
            for k in seg:
                smoothed[k].mode = "offline_smoothing"
            continue

        # Build sparse optimization variables [p_0..p_{m-1}, rotvec_0..rotvec_{m-1}]
        m = len(seg)
        p_init = np.asarray([causal[k].world_from_body[:3, 3] for k in seg], dtype=float)
        r_init = np.asarray(
            [Rotation.from_matrix(causal[k].world_from_body[:3, :3]).as_rotvec() for k in seg], dtype=float
        )
        x0 = np.r_[p_init.ravel(), r_init.ravel()]

        # Precompute AprilTag observations and IMU relative rotations inside this segment
        tag_obs: list[tuple[int, np.ndarray, np.ndarray, float, float]] = []
        for local_i, k in enumerate(seg):
            est = tag_estimates[k]
            if est.detected and est.world_from_body is not None:
                conf = max(est.confidence, 0.15)
                wp = 1.0 / (cfg.base_tag_pos_std_m / conf)
                wr = 1.0 / (cfg.base_tag_rot_std_rad / conf)
                if est.single_marker_ambiguous:
                    wr *= 0.35
                    wp *= 0.5
                tag_obs.append((local_i, est.world_from_body[:3, 3], est.world_from_body[:3, :3], wp, wr))

        imu_rel: list[tuple[int, np.ndarray]] = []
        if imu_rots is not None:
            for local_i in range(m - 1):
                ta, tb = float(stamps[seg[local_i]]), float(stamps[seg[local_i + 1]])
                if imu_t[0] <= ta < tb <= imu_t[-1]:
                    ra = imu_rots(ta).as_matrix()
                    rb = imu_rots(tb).as_matrix()
                    imu_rel.append((local_i, ra.T @ rb))

        dts = np.diff(stamps[seg])

        # Three rows per position or rotation residual, with only local dependencies.
        blocks = []
        for frame, *_ in tag_obs:
            blocks.extend([(frame,), (m + frame,)])
        blocks.extend(tuple(range(frame, min(frame + 3, m))) for frame in range(m - 1))
        rotation_pairs = [frame for frame, _ in imu_rel] if imu_rel else range(m - 1)
        blocks.extend((m + frame, m + frame + 1) for frame in rotation_pairs)
        jacobian = lil_matrix((3 * len(blocks), 6 * m), dtype=np.int8)
        for row, columns in enumerate(blocks):
            for column in columns:
                jacobian[3 * row : 3 * row + 3, 3 * column : 3 * column + 3] = 1

        def residuals(x: np.ndarray, m=m, tag_obs=tag_obs, imu_rel=imu_rel, dts=dts) -> np.ndarray:
            positions = x[: 3 * m].reshape(m, 3)
            rotations = Rotation.from_rotvec(x[3 * m :].reshape(m, 3)).as_matrix()
            res = []
            # 1. AprilTag pose factors (robust soft_l1 handles minor outliers)
            for li, zp, zr, wp, wr in tag_obs:
                res.append(wp * (positions[li] - zp))
                res.append(wr * Rotation.from_matrix(zr.T @ rotations[li]).as_rotvec())
            # 2. Constant-velocity / acceleration smoothness across consecutive frames
            w_acc = 4.0  # m/s^2 equivalent smoothing weight (allows dynamic motion, kills jitter & jumps)
            w_vel_end = 1.5
            for li in range(m - 1):
                dt = max(float(dts[li]), 1e-3)
                if li < m - 2:
                    dt2 = max(float(dts[li + 1]), 1e-3)
                    v1 = (positions[li + 1] - positions[li]) / dt
                    v2 = (positions[li + 2] - positions[li + 1]) / dt2
                    res.append(w_acc * (v2 - v1))
                else:
                    res.append(w_vel_end * (positions[li + 1] - positions[li]))
            # 3. IMU relative rotation factors (or rotational smoothness fallback)
            if imu_rel:
                w_imu_r = 1.0 / np.deg2rad(1.2)
                for li, r_ab in imu_rel:
                    pred = rotations[li].T @ rotations[li + 1]
                    res.append(w_imu_r * Rotation.from_matrix(r_ab.T @ pred).as_rotvec())
            else:
                w_r_smooth = 1.0 / np.deg2rad(4.0)
                for li in range(m - 1):
                    res.append(w_r_smooth * Rotation.from_matrix(rotations[li].T @ rotations[li + 1]).as_rotvec())
            return np.concatenate(res)

        sol = least_squares(
            residuals, x0, jac_sparsity=jacobian.tocsr(), loss="soft_l1", f_scale=2.5, max_nfev=40, ftol=1e-5, xtol=1e-5
        )
        positions = sol.x[: 3 * m].reshape(m, 3)
        rotations = Rotation.from_rotvec(sol.x[3 * m :].reshape(m, 3)).as_matrix()

        for local_i, k in enumerate(seg):
            tf = np.eye(4, dtype=float)
            tf[:3, :3] = rotations[local_i]
            tf[:3, 3] = positions[local_i]
            tf = validate_pose(tf)
            vel = np.zeros(3, dtype=float)
            if 0 < local_i < m - 1:
                vel = (positions[local_i + 1] - positions[local_i - 1]) / max(
                    float(stamps[seg[local_i + 1]] - stamps[seg[local_i - 1]]), 1e-3
                )
            elif local_i + 1 < m:
                vel = (positions[local_i + 1] - positions[local_i]) / max(float(dts[local_i]), 1e-3)
            elif local_i > 0:
                vel = (positions[local_i] - positions[local_i - 1]) / max(float(dts[local_i - 1]), 1e-3)

            prev_state = causal[k]
            state_flag = prev_state.state
            if prev_state.state in (TrackingState.IMU_PREDICTION_ONLY, TrackingState.OCCLUDED, TrackingState.RECOVERED):
                state_flag = TrackingState.RECOVERED if tag_estimates[k].detected else prev_state.state
            smoothed[k] = FusedPoseState(
                timestamp_s=prev_state.timestamp_s,
                side=side,
                world_from_body=tf,
                velocity_mps=vel,
                gyro_bias_rads=b_g.copy(),
                accel_bias_mps2=eskf.b_a.copy(),
                covariance_6x6=prev_state.covariance_6x6,
                confidence=prev_state.confidence,
                state=state_flag,
                valid=True,
                occlusion_duration_s=prev_state.occlusion_duration_s,
                recovery_jump_m=prev_state.recovery_jump_m,
                reprojection_rmse_px=prev_state.reprojection_rmse_px,
                visible_marker_ids=prev_state.visible_marker_ids,
                mode="offline_smoothing",
            )

    return smoothed
