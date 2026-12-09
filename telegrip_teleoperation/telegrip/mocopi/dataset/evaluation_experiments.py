"""Phase 13 quantitative evaluation suite (Experiments A-E) for CLI & LeLab."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from ..apriltag.pose_estimator import MultiMarkerEstimate
from ..fusion import EskfConfig, GripperESKF
from ..geometry import inverse
from ..imu.base import GripperImuSample
from ..imu.calibration import ImuCalibration
from .gripper_calibration import errors


def _pose_errors(est_poses: list[np.ndarray], ref_poses: list[np.ndarray]) -> dict[str, Any]:
    pos_errs = []
    rot_errs = []
    for a, b in zip(est_poses, ref_poses, strict=True):
        pos_errs.append(float(np.linalg.norm(a[:3, 3] - b[:3, 3])))
        rot_errs.append(
            float(np.rad2deg((Rotation.from_matrix(a[:3, :3]).inv() * Rotation.from_matrix(b[:3, :3])).magnitude()))
        )
    return {"translation_m": errors(pos_errs), "orientation_deg": errors(rot_errs)}


def evaluate_horizontal_translation(
    *,
    axis: str,
    measured_distance_m: float | None,
    mode_trajectories_m: dict[str, np.ndarray],
    fk_trajectories_m: dict[str, np.ndarray] | None = None,
) -> dict[str, Any]:
    """Experiment A: evaluate 100/200/300 mm horizontal X/Y travel across Tracking Modes."""
    if axis not in ("x", "y", "xy"):
        raise ValueError("axis must be 'x', 'y', or 'xy'")
    if measured_distance_m is not None and (not np.isfinite(measured_distance_m) or measured_distance_m <= 0):
        raise ValueError("measured_distance_m must be positive or None")

    idx = 0 if axis == "x" else 1
    results: dict[str, Any] = {
        "experiment": "A_horizontal_translation",
        "axis": axis,
        "measured_distance_m": measured_distance_m,
        "ground_truth_status": "measured" if measured_distance_m is not None else "unmeasured",
        "modes": {},
    }
    for mode_name, pts in mode_trajectories_m.items():
        arr = np.asarray(pts, dtype=float)
        if axis == "xy":
            est_dist = float(np.linalg.norm(arr[-1, :2] - arr[0, :2]))
            span_dist = float(np.linalg.norm(np.ptp(arr[:, :2], axis=0)))
        else:
            est_dist = float(abs(arr[-1, idx] - arr[0, idx]))
            span_dist = float(np.ptp(arr[:, idx]))
        entry: dict[str, Any] = {
            "estimated_displacement_m": est_dist,
            "estimated_span_m": span_dist,
            "abs_error_m": abs(est_dist - measured_distance_m) if measured_distance_m is not None else None,
            "relative_error_pct": (
                100.0 * abs(est_dist - measured_distance_m) / measured_distance_m
                if measured_distance_m is not None
                else None
            ),
        }
        if fk_trajectories_m and mode_name in fk_trajectories_m:
            fk_arr = np.asarray(fk_trajectories_m[mode_name], dtype=float)
            fk_dist = (
                float(np.linalg.norm(fk_arr[-1, :2] - fk_arr[0, :2]))
                if axis == "xy"
                else float(abs(fk_arr[-1, idx] - fk_arr[0, idx]))
            )
            entry["fk_displacement_m"] = fk_dist
            entry["fk_abs_error_m"] = (
                abs(fk_dist - measured_distance_m) if measured_distance_m is not None else None
            )
        results["modes"][mode_name] = entry
    return results


def evaluate_fixed_point_rotation(
    *,
    mode_tcp_poses: dict[str, list[np.ndarray]],
    tcp_to_fixed_point_m: np.ndarray | list[float] = (0.0, 0.0, 0.0),
) -> dict[str, Any]:
    """Experiment B: measure parasitic TCP / contact-point drift during roll/pitch/yaw rotation."""
    offset = np.asarray(tcp_to_fixed_point_m, dtype=float)
    out: dict[str, Any] = {"experiment": "B_fixed_point_rotation", "modes": {}}
    for mode_name, mats in mode_tcp_poses.items():
        pts = np.asarray([m[:3, 3] + m[:3, :3] @ offset for m in mats], dtype=float)
        rots = Rotation.from_matrix([m[:3, :3] for m in mats])
        rot_span_deg = float(np.rad2deg((rots[0].inv() * rots).magnitude().max()))
        center = pts.mean(axis=0)
        radial_err = np.linalg.norm(pts - center, axis=1)
        out["modes"][mode_name] = {
            "rotation_span_deg": rot_span_deg,
            "fixed_point_error_m": errors(radial_err),
            "center_m": center.tolist(),
        }
    return out


def evaluate_static_stability(
    *,
    timestamps_s: np.ndarray,
    mode_poses: dict[str, list[np.ndarray]],
) -> dict[str, Any]:
    """Experiment C: position jitter, orientation jitter, and linear drift while stationary."""
    t = np.asarray(timestamps_s, dtype=float)
    duration_s = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    out: dict[str, Any] = {"experiment": "C_static_stability", "duration_s": duration_s, "modes": {}}
    for mode_name, mats in mode_poses.items():
        pts = np.asarray([m[:3, 3] for m in mats], dtype=float)
        rots = Rotation.from_matrix([m[:3, :3] for m in mats])
        mean_rot = rots.mean()
        ang_jitter = np.rad2deg((mean_rot.inv() * rots).magnitude())
        pos_jitter = np.linalg.norm(pts - pts.mean(axis=0), axis=1)
        drift_m = float(np.linalg.norm(pts[-1] - pts[0]))
        out["modes"][mode_name] = {
            "position_jitter_m": errors(pos_jitter),
            "position_std_mm": float(np.linalg.norm(pts.std(axis=0)) * 1000.0),
            "orientation_jitter_deg": errors(ang_jitter),
            "start_to_end_drift_m": drift_m,
            "drift_rate_mm_s": float((drift_m * 1000.0) / max(duration_s, 1e-6)),
        }
    return out


def evaluate_occlusion_windows(
    *,
    side: str,
    timestamps_s: np.ndarray,
    clean_tag_estimates: list[MultiMarkerEstimate],
    imu_samples: list[GripperImuSample],
    imu_calibration: ImuCalibration | None,
    gt_world_from_body: list[np.ndarray],
    durations_s: tuple[float, ...] = (0.1, 0.3, 0.5, 1.0),
    eskf_config: EskfConfig | None = None,
) -> dict[str, Any]:
    """Experiment D: inject 100ms, 300ms, 500ms, 1.0s AprilTag occlusions and measure drift/recovery."""
    t = np.asarray(timestamps_s, dtype=float)
    if len(t) < 10:
        raise ValueError("Need at least 10 frames for occlusion benchmark")
    cfg = eskf_config or EskfConfig()
    start_t = float(t[len(t) // 3])
    out: dict[str, Any] = {"experiment": "D_occlusion", "side": side, "windows": {}}

    for dur in durations_s:
        end_t = start_t + float(dur)
        masked = []
        for k, est in enumerate(clean_tag_estimates):
            if start_t <= t[k] <= end_t:
                masked.append(MultiMarkerEstimate(side, False, None, None, None, 0.0, status="injected_occlusion"))
            else:
                masked.append(est)
        eskf = GripperESKF(side, imu_calibration=imu_calibration, config=cfg)
        imu_sorted = sorted(imu_samples, key=lambda s: s.timestamp_s)
        idx = 0
        fused = []
        for k, tk in enumerate(t):
            while idx < len(imu_sorted) and imu_sorted[idx].timestamp_s <= tk:
                eskf.predict_imu(imu_sorted[idx])
                idx += 1
            fused.append(eskf.update_apriltag(masked[k], float(tk)))

        occ_idx = [k for k in range(len(t)) if start_t <= t[k] <= end_t]
        post_idx = [k for k in range(len(t)) if t[k] > end_t]
        occ_valid = [k for k in occ_idx if fused[k].valid and fused[k].world_from_body is not None]
        pos_drifts = [
            float(np.linalg.norm(fused[k].world_from_body[:3, 3] - gt_world_from_body[k][:3, 3]))
            for k in occ_valid
        ]
        rot_drifts = [
            float(
                np.rad2deg(
                    (
                        Rotation.from_matrix(fused[k].world_from_body[:3, :3]).inv()
                        * Rotation.from_matrix(gt_world_from_body[k][:3, :3])
                    ).magnitude()
                )
            )
            for k in occ_valid
        ]
        rec_err_m = None
        rec_time_s = None
        if post_idx:
            for k in post_idx:
                if fused[k].valid and fused[k].world_from_body is not None:
                    err_k = float(np.linalg.norm(fused[k].world_from_body[:3, 3] - gt_world_from_body[k][:3, 3]))
                    if rec_err_m is None:
                        rec_err_m = err_k
                    if err_k < 0.015 and rec_time_s is None:
                        rec_time_s = float(t[k] - end_t)
        out["windows"][f"{int(round(dur * 1000))}ms"] = {
            "duration_s": float(dur),
            "frames_in_window": len(occ_idx),
            "valid_fraction_during_occlusion": float(len(occ_valid) / max(len(occ_idx), 1)),
            "max_position_drift_m": max(pos_drifts) if pos_drifts else None,
            "max_orientation_drift_deg": max(rot_drifts) if rot_drifts else None,
            "recovery_initial_error_m": rec_err_m,
            "recovery_time_to_15mm_s": rec_time_s,
            "end_state": fused[occ_idx[-1]].state.value if occ_idx else None,
        }
    return out


def summarize_mode_comparison(
    *,
    mode_runs: dict[str, dict[str, Any]],
    gt_tcp_by_side: dict[str, list[np.ndarray]] | None = None,
    output_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Experiment E: aggregate full metric comparison table across Tracking/IK modes and save CSV/JSON/plots."""
    summary: dict[str, Any] = {
        "experiment": "E_pick_and_place_comparison",
        "has_external_ground_truth": gt_tcp_by_side is not None,
        "modes": {},
    }
    for mode_name, run in mode_runs.items():
        fps = float(run.get("fps", 30.0))
        sides_out: dict[str, Any] = {}
        for side in ("left", "right"):
            if side not in run.get("sides", {}):
                continue
            sdata = run["sides"][side]
            targets = [np.asarray(m, dtype=float) for m in sdata["target_tcp_mats"]]
            fks = [np.asarray(m, dtype=float) for m in sdata["fk_tcp_mats"]]
            joints = np.asarray(sdata["joints_deg"], dtype=float)[:, :7]
            valid = np.asarray(sdata["valid_flags"], dtype=bool)
            availability = float(np.mean(valid))

            # Internal IK tracking error (target vs FK)
            ik_err = _pose_errors(fks, targets)
            pts_tgt = np.asarray([m[:3, 3] for m in targets], dtype=float)
            horiz_disp_mm = float(np.linalg.norm(np.ptp(pts_tgt[:, :2], axis=0)) * 1000.0)
            endpoint_err_m = float(np.linalg.norm(fks[-1][:3, 3] - targets[-1][:3, 3]))

            vel = np.diff(joints, axis=0) * fps
            acc = np.diff(vel, axis=0) * fps
            jerk = np.diff(acc, axis=0) * fps

            gt_stats = None
            if gt_tcp_by_side and side in gt_tcp_by_side:
                gt_mats = gt_tcp_by_side[side]
                gt_stats = _pose_errors(targets, gt_mats)
                # Relative Pose Error (1-step delta error)
                rpe_pos = []
                for k in range(len(targets) - 1):
                    dtgt = inverse(targets[k]) @ targets[k + 1]
                    dgt = inverse(gt_mats[k]) @ gt_mats[k + 1]
                    rpe_pos.append(float(np.linalg.norm(dtgt[:3, 3] - dgt[:3, 3])))
                gt_stats["relative_pose_error_m"] = errors(rpe_pos)

            sides_out[side] = {
                "tracking_availability": availability,
                "horizontal_span_xy_mm": horiz_disp_mm,
                "ik_tcp_position_error_m": ik_err["translation_m"],
                "ik_tcp_orientation_error_deg": ik_err["orientation_deg"],
                "endpoint_ik_error_m": endpoint_err_m,
                "max_joint_velocity_deg_s": float(np.abs(vel).max()) if vel.size else 0.0,
                "max_joint_acceleration_deg_s2": float(np.abs(acc).max()) if acc.size else 0.0,
                "rms_joint_jerk_deg_s3": float(np.sqrt(np.mean(jerk**2))) if jerk.size else 0.0,
                "ground_truth_ate_rpe": gt_stats if gt_stats is not None else "unmeasured",
            }
        summary["modes"][mode_name] = {
            "collision_rate": float(run.get("collision_rate", 0.0)),
            "task_success_rate": run.get("task_success_rate", "unmeasured"),
            "sides": sides_out,
        }

    if output_dir is not None:
        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        (out / "comparison_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        with (out / "comparison_summary.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "mode",
                    "side",
                    "tracking_availability",
                    "horizontal_span_xy_mm",
                    "ik_pos_rmse_mm",
                    "ik_ori_rmse_deg",
                    "max_joint_vel_deg_s",
                    "max_joint_acc_deg_s2",
                    "rms_joint_jerk_deg_s3",
                    "collision_rate",
                    "gt_translation_rmse_mm",
                ]
            )
            for m_name, m_data in summary["modes"].items():
                for side, s_data in m_data["sides"].items():
                    gt = s_data["ground_truth_ate_rpe"]
                    gt_rmse_mm = (
                        gt["translation_m"]["rmse"] * 1000.0 if isinstance(gt, dict) else "unmeasured"
                    )
                    writer.writerow(
                        [
                            m_name,
                            side,
                            round(s_data["tracking_availability"], 4),
                            round(s_data["horizontal_span_xy_mm"], 2),
                            round(s_data["ik_tcp_position_error_m"]["rmse"] * 1000.0, 3),
                            round(s_data["ik_tcp_orientation_error_deg"]["rmse"], 3),
                            round(s_data["max_joint_velocity_deg_s"], 2),
                            round(s_data["max_joint_acceleration_deg_s2"], 2),
                            round(s_data["rms_joint_jerk_deg_s3"], 2),
                            round(m_data["collision_rate"], 4),
                            gt_rmse_mm if isinstance(gt_rmse_mm, str) else round(gt_rmse_mm, 3),
                        ]
                    )
    return summary
