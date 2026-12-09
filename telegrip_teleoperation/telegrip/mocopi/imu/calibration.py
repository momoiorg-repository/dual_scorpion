"""IMU intrinsic bias, gravity alignment, hand-eye extrinsic, and camera clock offset calibration."""

from __future__ import annotations

import json
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ..geometry import pose, validate_pose
from .base import GripperImuSample

GRAVITY_MPS2 = 9.80665
IMU_CAL_SCHEMA = "dual_scorpion.imu_calibration.v1"


@dataclass
class ImuCalibration:
    side: str
    gyro_bias_rads: np.ndarray  # (3,)
    accel_bias_mps2: np.ndarray  # (3,)
    gravity_aligned_from_imu: np.ndarray  # 3x3 rotation aligning stationary IMU up with +Z
    body_from_imu: np.ndarray  # 4x4 SE(3) HumanGripper body -> IMU frame
    camera_to_imu_offset_s: float  # t_imu_aligned = t_imu_raw + camera_to_imu_offset_s
    metrics: dict[str, Any]
    calibrated_at: str
    valid: bool = True

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": IMU_CAL_SCHEMA,
            "side": self.side,
            "gyro_bias_rads": self.gyro_bias_rads.tolist(),
            "accel_bias_mps2": self.accel_bias_mps2.tolist(),
            "gravity_aligned_from_imu": self.gravity_aligned_from_imu.tolist(),
            "body_from_imu": validate_pose(self.body_from_imu).tolist(),
            "camera_to_imu_offset_s": float(self.camera_to_imu_offset_s),
            "metrics": self.metrics,
            "calibrated_at": self.calibrated_at,
            "valid": bool(self.valid),
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> ImuCalibration:
        return cls(
            side=str(raw["side"]),
            gyro_bias_rads=np.asarray(raw["gyro_bias_rads"], dtype=float),
            accel_bias_mps2=np.asarray(raw["accel_bias_mps2"], dtype=float),
            gravity_aligned_from_imu=np.asarray(raw["gravity_aligned_from_imu"], dtype=float),
            body_from_imu=validate_pose(raw["body_from_imu"]),
            camera_to_imu_offset_s=float(raw["camera_to_imu_offset_s"]),
            metrics=dict(raw.get("metrics", {})),
            calibrated_at=str(raw.get("calibrated_at", "")),
            valid=bool(raw.get("valid", True)),
        )

    def save(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path) -> ImuCalibration:
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def _rotation_between_vectors(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ua = a / np.linalg.norm(a)
    ub = b / np.linalg.norm(b)
    v = np.cross(ua, ub)
    c = float(np.dot(ua, ub))
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3, dtype=float)
        # 180 deg flip around orthogonal axis
        orth = np.array([1.0, 0.0, 0.0]) if abs(ua[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
        axis = np.cross(ua, orth)
        axis /= np.linalg.norm(axis)
        return Rotation.from_rotvec(np.pi * axis).as_matrix()
    s = np.linalg.norm(v)
    k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]], dtype=float)
    return np.eye(3, dtype=float) + k + k @ k * ((1.0 - c) / (s**2))


def calibrate_stationary_imu(samples: list[GripperImuSample], *, max_gyro_std_rads: float = 0.08) -> dict[str, Any]:
    """Estimate gyro bias, gravity alignment, and accel bias from stationary IMU samples."""
    if len(samples) < 20:
        raise ValueError("Need >= 20 stationary IMU samples")
    gyros = [s.gyro_rads for s in samples if s.gyro_rads is not None]
    accels = [s.accel_mps2 for s in samples if s.accel_mps2 is not None]
    if len(gyros) < 20 or len(accels) < 20:
        raise ValueError("Stationary 6-axis IMU calibration requires accel_mps2 and gyro_rads")

    g_arr = np.asarray(gyros, dtype=float)
    a_arr = np.asarray(accels, dtype=float)
    g_std = np.linalg.norm(g_arr.std(axis=0))
    if g_std > max_gyro_std_rads:
        raise ValueError(f"IMU is moving during stationary calibration (gyro std={g_std:.4f} rad/s)")

    gyro_bias = g_arr.mean(axis=0)
    a_mean = a_arr.mean(axis=0)
    a_norm = float(np.linalg.norm(a_mean))
    if abs(a_norm - GRAVITY_MPS2) > 2.0:
        raise ValueError(f"Measured gravity magnitude {a_norm:.2f} m/s^2 is inconsistent with 9.81 m/s^2")
    # Specific force at rest points UP (+Z_world = [0, 0, +g])
    r_level_imu = _rotation_between_vectors(a_mean, np.array([0.0, 0.0, 1.0]))
    # Residual accel bias along gravity-aligned frame (preserving scale ~g)
    expected_specific_force = r_level_imu.T @ np.array([0.0, 0.0, GRAVITY_MPS2])
    accel_bias = a_mean - expected_specific_force

    return {
        "gyro_bias_rads": gyro_bias,
        "accel_bias_mps2": accel_bias,
        "gravity_aligned_from_imu": r_level_imu,
        "gyro_noise_std_rads": float(g_std),
        "accel_norm_mps2": a_norm,
        "samples": len(samples),
    }


def calibrate_imu_extrinsic_and_clock(
    side: str,
    stationary_cal: dict[str, Any] | None,
    imu_samples: list[GripperImuSample],
    tag_times_s: np.ndarray,
    tag_world_from_body: list[np.ndarray],
    *,
    imu_lever_arm_in_body_m: np.ndarray | list[float] = (0.0, 0.0, 0.0),
    max_offset_search_s: float = 0.20,
    max_alignment_rmse_deg: float = 8.0,
) -> ImuCalibration:
    """Calibrate Camera-to-IMU clock offset and R_body_imu extrinsic from dynamic motion.

    Works for both 6-axis IMU (via gyro integration / angular speed correlation) AND
    orientation-only IMU (via relative rotation pairs between AprilTag and IMU!).
    """
    if len(tag_times_s) < 10 or len(tag_times_s) != len(tag_world_from_body):
        raise ValueError("Need >= 10 AprilTag body poses for IMU extrinsic calibration")
    if not np.isfinite(tag_times_s).all() or np.any(np.diff(tag_times_s) <= 0):
        raise ValueError("AprilTag observations must have finite, increasing timestamps")
    if len(imu_samples) < 20:
        raise ValueError("Need >= 20 IMU samples during dynamic rotation")

    imu_t = np.asarray([s.timestamp_s for s in imu_samples], dtype=float)
    if np.any(np.diff(imu_t) <= 0):
        raise ValueError("IMU timestamps must strictly increase")

    gyro_bias = stationary_cal["gyro_bias_rads"] if stationary_cal else np.zeros(3, dtype=float)
    accel_bias = stationary_cal["accel_bias_mps2"] if stationary_cal else np.zeros(3, dtype=float)
    r_level = stationary_cal["gravity_aligned_from_imu"] if stationary_cal else np.eye(3, dtype=float)

    has_orient = all(s.orientation_xyzw is not None for s in imu_samples)
    has_gyro = all(s.gyro_rads is not None for s in imu_samples)
    if not has_orient and not has_gyro:
        raise ValueError("IMU samples must provide orientation_xyzw or gyro_rads")

    # Build continuous IMU rotation trajectory (either from gyro integration or orientation SLERP)
    if has_gyro:
        # Integrate bias-corrected gyro using midpoint rule so pure 6-axis IMU works without magnetometer
        r_imu_list = [np.eye(3, dtype=float)]
        omegas = [imu_samples[0].gyro_rads - gyro_bias]
        for i in range(1, len(imu_samples)):
            dt = float(imu_t[i] - imu_t[i - 1])
            w_prev = imu_samples[i - 1].gyro_rads - gyro_bias
            w_curr = imu_samples[i].gyro_rads - gyro_bias
            w_mid = 0.5 * (w_prev + w_curr)
            r_next = r_imu_list[-1] @ Rotation.from_rotvec(w_mid * dt).as_matrix()
            r_imu_list.append(r_next)
            omegas.append(w_curr)
        imu_rots = Rotation.from_matrix(np.asarray(r_imu_list))
        imu_omega_mag = np.linalg.norm(np.asarray(omegas), axis=1)
    else:
        imu_rots = Rotation.from_quat(np.asarray([s.orientation_xyzw for s in imu_samples], dtype=float))
        # Derive finite-difference angular speed for clock offset alignment
        rel_vecs = (imu_rots[:-1].inv() * imu_rots[1:]).as_rotvec()
        dts = np.diff(imu_t)
        mags = np.linalg.norm(rel_vecs, axis=1) / np.maximum(dts, 1e-6)
        imu_omega_mag = np.r_[mags[0], mags]

    # AprilTag angular velocity magnitude at midpoints
    tag_rots = Rotation.from_matrix(np.asarray([m[:3, :3] for m in tag_world_from_body], dtype=float))
    tag_dt = np.diff(tag_times_s)
    tag_omega = np.linalg.norm((tag_rots[:-1].inv() * tag_rots[1:]).as_rotvec(), axis=1) / np.maximum(tag_dt, 1e-6)
    tag_mid_t = 0.5 * (tag_times_s[:-1] + tag_times_s[1:])

    # Coarse clock offset search via correlation of angular speed magnitude
    offsets = np.linspace(-max_offset_search_s, max_offset_search_s, 81)
    best_offset = 0.0
    best_corr = -1e9
    t_norm = tag_omega - tag_omega.mean()
    t_std = float(np.linalg.norm(t_norm))
    if t_std > 1e-5 and float(np.std(imu_omega_mag)) > 1e-5:
        for off in offsets:
            interp_imu = np.interp(tag_mid_t, imu_t + off, imu_omega_mag, left=np.nan, right=np.nan)
            valid = np.isfinite(interp_imu)
            if valid.sum() < 6:
                continue
            iv = interp_imu[valid] - interp_imu[valid].mean()
            denom = float(np.linalg.norm(t_norm[valid]) * np.linalg.norm(iv))
            if denom > 1e-8:
                corr = float(np.dot(t_norm[valid], iv) / denom)
                if corr > best_corr:
                    best_corr = corr
                    best_offset = float(off)

    # Interpolate IMU orientation at AprilTag timestamps shifted by best_offset
    from scipy.spatial.transform import Slerp

    shifted_imu_t = imu_t + best_offset
    mask = (tag_times_s >= shifted_imu_t[0]) & (tag_times_s <= shifted_imu_t[-1])
    if mask.sum() < 8:
        raise ValueError("Insufficient temporal overlap between AprilTag and IMU after clock alignment")
    t_eval = tag_times_s[mask]
    slerp = Slerp(shifted_imu_t, imu_rots)
    r_imu_at_tag = slerp(t_eval).as_matrix()
    r_tag = tag_rots[mask].as_matrix()

    # Multi-lag hand-eye rotation alignment:
    # R_tag_i^T @ R_tag_j == R_body_imu @ (R_imu_i^T @ R_imu_j) @ R_body_imu^T
    # Use multiple time lags (~10% and ~25% of window) so smooth motions exceed 5 deg
    pairs_a, pairs_b = [], []
    lags = sorted({max(1, len(t_eval) // 10), max(2, len(t_eval) // 4), max(3, len(t_eval) // 2)})
    for lag in lags:
        if lag >= len(t_eval):
            continue
        stride = max(1, len(t_eval) // 25)
        for i in range(0, len(t_eval) - lag, stride):
            ra = r_tag[i].T @ r_tag[i + lag]
            rb = r_imu_at_tag[i].T @ r_imu_at_tag[i + lag]
            if Rotation.from_matrix(ra).magnitude() > np.deg2rad(5.0):
                pairs_a.append(ra)
                pairs_b.append(rb)
    if len(pairs_a) < 4:
        raise ValueError("Rotate HumanGripper across multiple axes (>5 deg) for IMU-to-Body extrinsic calibration")
    motion_axes = np.linalg.svd(Rotation.from_matrix(pairs_a).as_rotvec(), compute_uv=False)
    if motion_axes[1] < max(0.08, 0.08 * motion_axes[0]):
        raise ValueError("Two independent rotation axes are required for IMU extrinsic calibration")

    def hand_eye_res(rotvec3: np.ndarray) -> np.ndarray:
        r_bi = Rotation.from_rotvec(rotvec3).as_matrix()
        errs = []
        for ra, rb in zip(pairs_a, pairs_b, strict=True):
            diff = ra.T @ (r_bi @ rb @ r_bi.T)
            errs.append(Rotation.from_matrix(diff).as_rotvec())
        return np.concatenate(errs)

    # Multi-start over SO(3) identity + 90 deg cube rotations to avoid local minima
    best_sol = None
    best_cost = float("inf")
    seeds = [np.zeros(3)] + [
        Rotation.from_euler("xyz", eul, degrees=True).as_rotvec()
        for eul in ((90, 0, 0), (-90, 0, 0), (0, 90, 0), (0, -90, 0), (0, 0, 90), (0, 0, -90), (180, 0, 0), (0, 180, 0), (0, 0, 180))
    ]
    for seed in seeds:
        sol = least_squares(hand_eye_res, seed, loss="soft_l1", f_scale=0.05, max_nfev=80)
        if sol.cost < best_cost:
            best_cost = sol.cost
            best_sol = sol

    assert best_sol is not None
    r_body_imu = Rotation.from_rotvec(best_sol.x).as_matrix()
    ang_errs_deg = np.rad2deg(
        np.linalg.norm(best_sol.fun.reshape(-1, 3), axis=1)
    )
    rmse_deg = float(np.sqrt(np.mean(ang_errs_deg**2)))
    if rmse_deg > max_alignment_rmse_deg:
        raise ValueError(
            f"IMU-to-Marker axis alignment RMSE {rmse_deg:.2f} deg exceeds {max_alignment_rmse_deg:.1f} deg"
        )

    tf_body_imu = pose(imu_lever_arm_in_body_m, Rotation.from_matrix(r_body_imu).as_quat())
    return ImuCalibration(
        side=side,
        gyro_bias_rads=gyro_bias,
        accel_bias_mps2=accel_bias,
        gravity_aligned_from_imu=r_level,
        body_from_imu=tf_body_imu,
        camera_to_imu_offset_s=best_offset,
        metrics={
            "axis_alignment_rmse_deg": rmse_deg,
            "axis_alignment_max_deg": float(ang_errs_deg.max()),
            "sync_correlation": float(best_corr) if best_corr > -1e8 else None,
            "motion_pairs": len(pairs_a),
            "stationary_metrics": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in stationary_cal.items()}
            if stationary_cal
            else None,
        },
        calibrated_at=datetime.now(UTC).isoformat(),
        valid=True,
    )


def _extract_yaw_error_rad(r_est: np.ndarray, r_ref: np.ndarray) -> float:
    """Return signed world-Z yaw delta theta maximizing trace(Rz(theta)^T (r_ref @ r_est^T))."""
    r_err = r_ref @ r_est.T
    return float(np.arctan2(r_err[1, 0] - r_err[0, 1], r_err[0, 0] + r_err[1, 1]))


def _initial_yaw_offset_rad(r_est_seq: np.ndarray, r_ref_seq: np.ndarray, init_count: int) -> float:
    """Return circular mean world-Z offset aligning initial frames without touching tilt."""
    cos_sum = 0.0
    sin_sum = 0.0
    for r_est, r_ref in zip(r_est_seq[:init_count], r_ref_seq[:init_count], strict=True):
        r_err = r_ref @ r_est.T
        cos_sum += float(r_err[0, 0] + r_err[1, 1])
        sin_sum += float(r_err[1, 0] - r_err[0, 1])
    if abs(cos_sum) < 1e-12 and abs(sin_sum) < 1e-12:
        return 0.0
    return float(np.arctan2(sin_sum, cos_sum))


def _rotation_error_metrics(
    r_est_seq: np.ndarray,
    r_ref_seq: np.ndarray,
    *,
    align_initial_yaw: bool,
) -> tuple[dict[str, Any], np.ndarray, np.ndarray]:
    """Compute 3D geodesic, tilt wrt +Z gravity, and unwrapped world-Z yaw errors in deg."""
    aligned = np.asarray(r_est_seq, dtype=float).copy()
    yaw_offset_deg = 0.0
    if align_initial_yaw:
        init_count = min(5, max(1, len(aligned) // 5))
        yaw0 = _initial_yaw_offset_rad(aligned, r_ref_seq, init_count)
        r_z0 = Rotation.from_euler("z", yaw0).as_matrix()
        aligned = np.einsum("ij,njk->nik", r_z0, aligned)
        yaw_offset_deg = float(np.rad2deg(yaw0))

    err_3d_deg = np.empty(len(aligned), dtype=float)
    tilt_deg = np.empty(len(aligned), dtype=float)
    yaw_rad = np.empty(len(aligned), dtype=float)
    z_world = np.array([0.0, 0.0, 1.0], dtype=float)
    for idx, (r_est, r_ref) in enumerate(zip(aligned, r_ref_seq, strict=True)):
        err_3d_deg[idx] = float(np.rad2deg(Rotation.from_matrix(r_est.T @ r_ref).magnitude()))
        up_est_body = r_est.T @ z_world
        up_ref_body = r_ref.T @ z_world
        tilt_deg[idx] = float(
            np.rad2deg(np.arccos(np.clip(float(np.dot(up_est_body, up_ref_body)), -1.0, 1.0)))
        )
        # Residual yaw error: negated relative world-Z angle so positive means estimate leads ref.
        yaw_rad[idx] = -_extract_yaw_error_rad(r_est, r_ref)

    unwrapped_yaw_deg = np.rad2deg(np.unwrap(yaw_rad))
    abs_yaw_deg = np.abs(unwrapped_yaw_deg)
    edge = min(3, max(1, len(unwrapped_yaw_deg) // 5))
    yaw_drift_deg = float(abs(np.median(unwrapped_yaw_deg[-edge:]) - np.median(unwrapped_yaw_deg[:edge])))
    yaw_span_deg = float(np.max(unwrapped_yaw_deg) - np.min(unwrapped_yaw_deg))
    metrics = {
        "available": True,
        "samples": int(len(aligned)),
        "initial_yaw_offset_deg": yaw_offset_deg,
        "rmse_3d_deg": float(np.sqrt(np.mean(err_3d_deg**2))),
        "max_3d_deg": float(np.max(err_3d_deg)),
        "p95_3d_deg": float(np.percentile(err_3d_deg, 95)),
        "tilt_rmse_deg": float(np.sqrt(np.mean(tilt_deg**2))),
        "tilt_max_deg": float(np.max(tilt_deg)),
        "yaw_rmse_deg": float(np.sqrt(np.mean(abs_yaw_deg**2))),
        "yaw_max_deg": float(np.max(abs_yaw_deg)),
        "yaw_drift_deg": yaw_drift_deg,
        "yaw_span_deg": yaw_span_deg,
    }
    return metrics, unwrapped_yaw_deg, err_3d_deg


def _integrate_6axis_complementary(
    samples: list[GripperImuSample],
    imu_t: np.ndarray,
    t_eval: np.ndarray,
    r_init: np.ndarray,
    *,
    r_body_imu: np.ndarray,
    gyro_bias: np.ndarray,
    accel_bias: np.ndarray,
) -> np.ndarray | None:
    """Propagate pure 6-axis gyro + complementary gravity tilt without magnetometer."""
    from scipy.spatial.transform import Slerp

    usable = [
        (i, s)
        for i, s in enumerate(samples)
        if s.gyro_rads is not None and np.isfinite(imu_t[i])
    ]
    if len(usable) < 2:
        return None

    times = np.asarray([imu_t[i] for i, _ in usable], dtype=float)
    if float(t_eval[0]) < float(times[0]) or float(t_eval[-1]) > float(times[-1]):
        return None

    # Initialize near t_eval[0] so gyro+accel filter tracks purely from optical start without later tags.
    start_idx = int(np.searchsorted(times, t_eval[0], side="right")) - 1
    start_idx = max(0, min(start_idx, len(usable) - 2))

    r_list: list[np.ndarray] = [np.eye(3, dtype=float) for _ in range(len(usable))]
    s0 = usable[start_idx][1]
    dt_back = float(t_eval[0] - times[start_idx])
    w0 = r_body_imu @ (np.asarray(s0.gyro_rads, dtype=float) - gyro_bias)
    r_list[start_idx] = r_init @ Rotation.from_rotvec(-w0 * dt_back).as_matrix()

    z_world = np.array([0.0, 0.0, 1.0], dtype=float)
    for k in range(start_idx + 1, len(usable)):
        dt = float(times[k] - times[k - 1])
        s_prev = usable[k - 1][1]
        s_curr = usable[k][1]
        w_prev = np.asarray(s_prev.gyro_rads, dtype=float) - gyro_bias
        w_curr = np.asarray(s_curr.gyro_rads, dtype=float) - gyro_bias
        omega_body = r_body_imu @ (0.5 * (w_prev + w_curr))
        r_pred = r_list[k - 1] @ Rotation.from_rotvec(omega_body * dt).as_matrix()
        if s_curr.accel_mps2 is not None:
            acc_body = r_body_imu @ (np.asarray(s_curr.accel_mps2, dtype=float) - accel_bias)
            acc_norm = float(np.linalg.norm(acc_body))
            if abs(acc_norm - GRAVITY_MPS2) <= 1.2 and acc_norm > 1e-3:
                up_est = r_pred @ (acc_body / acc_norm)
                corr_axis = np.cross(up_est, z_world)
                sin_err = float(np.linalg.norm(corr_axis))
                if sin_err > 1e-8:
                    err_rad = float(np.arctan2(sin_err, float(up_est[2])))
                    alpha = float(1.0 - np.exp(-dt / 1.5))
                    r_corr = Rotation.from_rotvec((corr_axis / sin_err) * (alpha * err_rad)).as_matrix()
                    r_pred = r_corr @ r_pred
        r_list[k] = r_pred

    for k in range(start_idx - 1, -1, -1):
        dt = float(times[k + 1] - times[k])
        s_next = usable[k + 1][1]
        s_curr = usable[k][1]
        w_curr = np.asarray(s_curr.gyro_rads, dtype=float) - gyro_bias
        w_next = np.asarray(s_next.gyro_rads, dtype=float) - gyro_bias
        w_mid = r_body_imu @ (0.5 * (w_curr + w_next))
        r_list[k] = r_list[k + 1] @ Rotation.from_rotvec(-w_mid * dt).as_matrix()

    slerp = Slerp(times, Rotation.from_matrix(np.asarray(r_list, dtype=float)))
    return slerp(t_eval).as_matrix()


def _evaluate_eskf_rotations(
    side: str,
    samples: list[GripperImuSample],
    imu_t: np.ndarray,
    tag_times: np.ndarray,
    tag_tfs: np.ndarray,
    *,
    imu_calibration: ImuCalibration | None,
) -> np.ndarray | None:
    """Run causal 6-axis GripperESKF over AprilTag + IMU stream and collect body rotations."""
    from dataclasses import replace

    from ..apriltag.pose_estimator import MultiMarkerEstimate
    from ..fusion import GripperESKF

    eskf = GripperESKF(side, imu_calibration=imu_calibration)
    events: list[tuple[float, int, Any]] = []
    for sample, shifted_t in zip(samples, imu_t, strict=True):
        events.append((float(shifted_t), 0, replace(sample, timestamp_s=float(shifted_t))))
    for idx, (t_tag, tf_tag) in enumerate(zip(tag_times, tag_tfs, strict=True)):
        events.append((float(t_tag), 1, (idx, tf_tag)))
    events.sort(key=lambda item: (item[0], item[1]))

    fused_rots: dict[int, np.ndarray] = {}
    for t_ev, kind, payload in events:
        if kind == 0:
            eskf.predict_imu(payload)
            continue
        idx, tf_tag = payload
        est = MultiMarkerEstimate(
            target=side,
            detected=True,
            world_from_body=tf_tag,
            cam_from_body=tf_tag,
            reprojection_rmse_px=0.5,
            confidence=0.95,
            visible_marker_ids=[2, 3],
            status="tracking_valid",
        )
        snap = eskf.update_apriltag(est, t_ev)
        if snap.world_from_body is not None:
            fused_rots[idx] = snap.world_from_body[:3, :3].copy()

    if len(fused_rots) != len(tag_times):
        return None
    return np.asarray([fused_rots[i] for i in range(len(tag_times))], dtype=float)


def evaluate_imu_orientation_and_magnetic_interference(
    side: str,
    imu_samples: list[GripperImuSample],
    tag_times_s: np.ndarray | list[float],
    tag_world_from_body: np.ndarray | list[np.ndarray],
    *,
    imu_calibration: ImuCalibration | None = None,
    fused_world_from_body: np.ndarray | list[np.ndarray] | None = None,
    yaw_drift_threshold_deg: float = 5.0,
    yaw_rmse_threshold_deg: float = 4.0,
) -> dict[str, Any]:
    """Compare IMU onboard 9-axis quaternion, 6-axis gyro+accel integration, and AprilTag ESKF.

    Uses AprilTag world_from_body poses as the optical reference to isolate magnetometer yaw
    distortion near metallic hardware/tables from 6-axis gyro/accel fidelity.
    """
    from scipy.spatial.transform import Slerp

    if side not in ("left", "right"):
        raise ValueError(f"IMU side must be 'left' or 'right', got {side!r}")

    tag_t = np.asarray(tag_times_s, dtype=float)
    tag_tfs = np.asarray(tag_world_from_body, dtype=float)
    if tag_t.ndim != 1 or len(tag_t) < 2:
        raise ValueError("Need >= 2 AprilTag reference frames to evaluate IMU orientation")
    if tag_tfs.shape != (len(tag_t), 4, 4) or not np.isfinite(tag_t).all():
        raise ValueError("tag_world_from_body must have shape (N, 4, 4) matching tag_times_s")
    if np.any(np.diff(tag_t) <= 0):
        raise ValueError("tag_times_s must strictly increase")

    side_samples = sorted((s for s in imu_samples if s.side == side), key=lambda s: float(s.timestamp_s))
    deduped: list[GripperImuSample] = []
    for sample in side_samples:
        if not deduped or float(sample.timestamp_s) > float(deduped[-1].timestamp_s):
            deduped.append(sample)
    if len(deduped) < 4:
        raise ValueError(f"Need >= 4 {side} IMU samples to evaluate orientation against AprilTag")

    offset_s = float(imu_calibration.camera_to_imu_offset_s) if imu_calibration is not None else 0.0
    r_body_imu = (
        np.asarray(imu_calibration.body_from_imu[:3, :3], dtype=float)
        if imu_calibration is not None
        else np.eye(3, dtype=float)
    )
    gyro_bias = (
        np.asarray(imu_calibration.gyro_bias_rads, dtype=float)
        if imu_calibration is not None
        else np.zeros(3, dtype=float)
    )
    accel_bias = (
        np.asarray(imu_calibration.accel_bias_mps2, dtype=float)
        if imu_calibration is not None
        else np.zeros(3, dtype=float)
    )

    imu_t = np.asarray([float(s.timestamp_s) + offset_s for s in deduped], dtype=float)
    overlap_mask = (tag_t >= imu_t[0]) & (tag_t <= imu_t[-1])
    if int(overlap_mask.sum()) < 2:
        raise ValueError(
            "Insufficient temporal overlap between AprilTag frames and IMU samples after clock alignment"
        )
    t_eval = tag_t[overlap_mask]
    r_ref = np.asarray([tf[:3, :3] for tf in tag_tfs[overlap_mask]], dtype=float)

    # 1. Onboard 9-axis quaternion (magnetometer + accel + gyro inside IMU)
    q_samples = [
        (t, s.orientation_xyzw)
        for t, s in zip(imu_t, deduped, strict=True)
        if s.orientation_xyzw is not None
    ]
    q_series_yaw = None
    q_series_3d = None
    if len(q_samples) >= 2 and q_samples[0][0] <= t_eval[0] and q_samples[-1][0] >= t_eval[-1]:
        qt = np.asarray([item[0] for item in q_samples], dtype=float)
        r_imu_9 = Rotation.from_quat(np.asarray([item[1] for item in q_samples], dtype=float)).as_matrix()
        r_body_9 = np.einsum("nij,kj->nik", r_imu_9, r_body_imu)
        r_eval_9 = Slerp(qt, Rotation.from_matrix(r_body_9))(t_eval).as_matrix()
        metrics_9axis, q_series_yaw, q_series_3d = _rotation_error_metrics(
            r_eval_9, r_ref, align_initial_yaw=True
        )
    else:
        metrics_9axis = {
            "available": False,
            "reason": "onboard_orientation_xyzw unavailable across AprilTag window",
        }

    # 2. Pure 6-axis gyro + accel complementary integration (zero magnetometer)
    r_eval_6 = _integrate_6axis_complementary(
        deduped,
        imu_t,
        t_eval,
        r_ref[0],
        r_body_imu=r_body_imu,
        gyro_bias=gyro_bias,
        accel_bias=accel_bias,
    )
    series_6_yaw = None
    series_6_3d = None
    if r_eval_6 is not None:
        metrics_6axis, series_6_yaw, series_6_3d = _rotation_error_metrics(
            r_eval_6, r_ref, align_initial_yaw=False
        )
    else:
        metrics_6axis = {
            "available": False,
            "reason": "gyro_rads unavailable across AprilTag window",
        }

    # 3. AprilTag + 6-axis ESKF
    series_f_yaw = None
    series_f_3d = None
    r_eval_fused: np.ndarray | None = None
    if fused_world_from_body is not None:
        fused_arr = np.asarray(fused_world_from_body, dtype=float)
        if fused_arr.shape != (len(tag_t), 4, 4):
            raise ValueError("fused_world_from_body must match tag_world_from_body shape (N, 4, 4)")
        r_eval_fused = fused_arr[overlap_mask, :3, :3]
    else:
        r_eval_fused = _evaluate_eskf_rotations(
            side, deduped, imu_t, t_eval, tag_tfs[overlap_mask], imu_calibration=imu_calibration
        )
    if r_eval_fused is not None:
        metrics_eskf, series_f_yaw, series_f_3d = _rotation_error_metrics(
            r_eval_fused, r_ref, align_initial_yaw=False
        )
    else:
        metrics_eskf = {"available": False, "reason": "ESKF produced incomplete poses"}

    magnetic_interference = False
    if metrics_9axis.get("available"):
        yaw_max_9 = float(metrics_9axis["yaw_max_deg"])
        yaw_rmse_9 = float(metrics_9axis["yaw_rmse_deg"])
        yaw_exceeds = yaw_max_9 >= yaw_drift_threshold_deg or yaw_rmse_9 >= yaw_rmse_threshold_deg
        if metrics_6axis.get("available"):
            magnetic_interference = bool(
                yaw_exceeds and yaw_rmse_9 > float(metrics_6axis["yaw_rmse_deg"]) * 1.5 + 0.5
            )
        else:
            magnetic_interference = bool(yaw_exceeds)

    recommended_mode = "6axis_plus_apriltag"
    if (
        metrics_9axis.get("available")
        and not magnetic_interference
        and (
            not metrics_6axis.get("available")
            or float(metrics_9axis["yaw_rmse_deg"]) <= float(metrics_6axis["yaw_rmse_deg"]) + 0.5
        )
    ):
        recommended_mode = "9axis_ok"

    step = max(1, len(t_eval) // 120)
    idx_sub = list(range(0, len(t_eval), step))
    t0 = float(t_eval[0])
    series = []
    for i in idx_sub:
        row: dict[str, Any] = {"t_s": round(float(t_eval[i] - t0), 4)}
        if q_series_yaw is not None and q_series_3d is not None:
            row["onboard_9axis_yaw_err_deg"] = round(float(q_series_yaw[i]), 3)
            row["onboard_9axis_3d_err_deg"] = round(float(q_series_3d[i]), 3)
        if series_6_yaw is not None and series_6_3d is not None:
            row["imu_6axis_yaw_err_deg"] = round(float(series_6_yaw[i]), 3)
            row["imu_6axis_3d_err_deg"] = round(float(series_6_3d[i]), 3)
        if series_f_yaw is not None and series_f_3d is not None:
            row["apriltag_eskf_yaw_err_deg"] = round(float(series_f_yaw[i]), 3)
            row["apriltag_eskf_3d_err_deg"] = round(float(series_f_3d[i]), 3)
        series.append(row)

    summary = (
        "磁気干渉の兆候あり: 9軸内蔵姿勢に Yaw 歪み・ドリフトが検出されました。6軸 IMU + AprilTag 融合を推奨します。"
        if magnetic_interference
        else "9軸内蔵 Yaw と 6軸 IMU + AprilTag 間の大きな磁気干渉は検出されませんでした（引き続き 6軸 + AprilTag 融合で運用可能）。"
    )
    return {
        "side": side,
        "frames": int(len(t_eval)),
        "duration_s": round(float(t_eval[-1] - t_eval[0]), 3),
        "imu_samples": int(len(deduped)),
        "clock_offset_s": offset_s,
        "thresholds_deg": {
            "yaw_drift_threshold_deg": float(yaw_drift_threshold_deg),
            "yaw_rmse_threshold_deg": float(yaw_rmse_threshold_deg),
        },
        "onboard_9axis": metrics_9axis,
        "imu_6axis": metrics_6axis,
        "apriltag_eskf": metrics_eskf,
        "magnetic_interference_suspected": magnetic_interference,
        "recommended_mode": recommended_mode,
        "summary": summary,
        "series": series,
    }
