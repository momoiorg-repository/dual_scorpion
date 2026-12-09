"""Phase 1 root-cause audit across raw mocopi, calibration, IK, Dataset, LeLab, and MuJoCo."""

from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation

from ..full_mujoco import FullModelFK, FullMujocoSimulation
from . import gripper_bundle as bundle, gripper_pipeline as pipeline
from .gripper_calibration import BONES, SIDES, errors
from .session import Session
from .table_calibration import _neutral_world_rotation

OFFSET_MODES = (
    "existing_pivot",
    "zero_offset",
    "cad_tcp_offset",
    "measured_tcp_offset",
    "marker_tcp_offset",
)

def compute_trajectory_metrics(points: np.ndarray, quats_xyzw: np.ndarray | None = None) -> dict[str, Any]:
    """Compute translation, path length, horizontal range, and orientation span metrics."""
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3 or len(pts) < 2:
        raise ValueError("Trajectory must be Nx3 with N >= 2")
    diffs = np.diff(pts, axis=0)
    step_3d = np.linalg.norm(diffs, axis=1)
    step_xy = np.linalg.norm(diffs[:, :2], axis=1)
    spans = np.ptp(pts, axis=0)
    disp = pts[-1] - pts[0]
    disp_norm = float(np.linalg.norm(disp))
    result: dict[str, Any] = {
        "samples": int(len(pts)),
        "xyz_min_m": pts.min(axis=0).tolist(),
        "xyz_max_m": pts.max(axis=0).tolist(),
        "xyz_span_mm": (spans * 1000.0).tolist(),
        "xy_span_mm": float(np.linalg.norm(spans[:2]) * 1000.0),
        "max_pairwise_3d_mm": float(pdist(pts).max() * 1000.0),
        "max_pairwise_xy_mm": float(pdist(pts[:, :2]).max() * 1000.0),
        "path_length_3d_mm": float(step_3d.sum() * 1000.0),
        "path_length_xy_mm": float(step_xy.sum() * 1000.0),
        "start_to_end_disp_mm": (disp * 1000.0).tolist(),
        "start_to_end_norm_mm": float(disp_norm * 1000.0),
        "start_to_end_dir": (disp / disp_norm).tolist() if disp_norm > 1e-9 else [0.0, 0.0, 0.0],
    }
    if quats_xyzw is not None:
        q = np.asarray(quats_xyzw, dtype=float)
        rots = Rotation.from_quat(q)
        rel = (rots[0].inv() * rots).magnitude()
        result["max_rotation_from_start_deg"] = float(np.rad2deg(rel.max()))
        result["rms_rotation_from_start_deg"] = float(np.rad2deg(np.sqrt(np.mean(rel**2))))
    return result


def direction_agreement(pts_a: np.ndarray, pts_b: np.ndarray, *, min_step_m: float = 1e-4) -> dict[str, Any]:
    """Compare step-to-step movement directions in XY and 3D between two trajectories."""
    a, b = np.asarray(pts_a, dtype=float), np.asarray(pts_b, dtype=float)
    da = np.diff(a, axis=0)
    db = np.diff(b, axis=0)
    res: dict[str, Any] = {}
    for label, va, vb in (("xy", da[:, :2], db[:, :2]), ("xyz", da, db)):
        na = np.linalg.norm(va, axis=1)
        nb = np.linalg.norm(vb, axis=1)
        mask = (na > min_step_m) & (nb > min_step_m)
        if not np.any(mask):
            res[label] = {"samples": 0, "mean_cosine": None, "p05_cosine": None, "reversed_fraction": None}
            continue
        cos = np.sum(va[mask] * vb[mask], axis=1) / (na[mask] * nb[mask])
        cos = np.clip(cos, -1.0, 1.0)
        res[label] = {
            "samples": int(mask.sum()),
            "mean_cosine": float(cos.mean()),
            "p05_cosine": float(np.percentile(cos, 5)),
            "reversed_fraction": float((cos < 0.0).mean()),
        }
    return res


def build_offset_comparison_calibration(
    base_cal: dict[str, Any],
    mode: str,
    *,
    measured_wrist_to_tcp_m: dict[str, list[float]] | None = None,
    marker_wrist_to_tcp_m: dict[str, list[float]] | None = None,
    cad_wrist_to_tcp_m: dict[str, list[float]] | None = None,
) -> dict[str, Any]:
    """Clone a calibration and apply one of the 5 explicit TCP-offset comparison modes.

    In ``zero_offset`` mode (diagnostic only — not a physical TCP), all translation
    offsets (``wrist_to_tcp_in_tcp_m``, ``offset_m``, ``tcp_to_contact_m``, and
    ``source_from_tcp[:3, 3]``) are strictly zeroed so no hidden translation can leak
    through any downstream stage.
    """
    if mode not in OFFSET_MODES:
        raise ValueError(f"Unsupported offset comparison mode {mode!r}; choose from {OFFSET_MODES}")
    cal = copy.deepcopy(base_cal)
    if mode == "existing_pivot":
        return cal
    if mode == "zero_offset":
        cal["diagnostic_zero_offset"] = True
    offsets = {"cad_tcp_offset": cad_wrist_to_tcp_m, "measured_tcp_offset": measured_wrist_to_tcp_m,
               "marker_tcp_offset": marker_wrist_to_tcp_m}.get(mode)
    if mode != "zero_offset" and (offsets is None or not cal["sides"].keys() <= offsets.keys()):
        raise ValueError(f"{mode} requires a supplied physical wrist-to-TCP offset for every calibrated side")

    for side in list(cal.get("sides", {})):
        profile = cal["sides"][side]
        if mode == "zero_offset":
            vec = [0.0, 0.0, 0.0]
            profile["tcp_to_contact_m"] = [0.0, 0.0, 0.0]
            profile["pivot"] = {
                "mode": "zero_offset_diagnostic",
                "diagnostic_only": True,
                "offset_m": [0.0, 0.0, 0.0],
                "wrist_to_tcp_in_tcp_m": [0.0, 0.0, 0.0],
                "captures": [],
            }
            src = np.asarray(profile.get("source_from_tcp", np.eye(4)), dtype=float)
            src[:3, 3] = 0.0
            profile["source_from_tcp"] = src.tolist()
        else:
            vec = np.asarray(offsets[side], dtype=float)
            if vec.shape != (3,) or not np.isfinite(vec).all():
                raise ValueError(f"Invalid {side} wrist-to-TCP offset in metres")
            vec = vec.tolist()
            profile["pivot"] = {
                "mode": mode,
                "offset_m": [0.0, 0.0, 0.0],
                "wrist_to_tcp_in_tcp_m": vec,
                "captures": [],
            }
            src = np.asarray(profile.get("source_from_tcp", np.eye(4)), dtype=float)
            src[:3, 3] = src[:3, :3] @ np.asarray(vec, dtype=float)
            profile["source_from_tcp"] = src.tolist()
    return cal


def compute_tcp_with_offset_mode(
    bones_seq: list[dict[str, np.ndarray]],
    base_cal: dict[str, Any],
    mode: str,
    *,
    anchor_frame_index: int = 0,
    shared_world_frame: bool = False,
    **kwargs: Any,
) -> dict[str, Any]:
    """Evaluate a trajectory of bone transforms under a given offset mode.

    When ``shared_world_frame`` is True, both left and right arms share the same rigid
    ``robot_from_world`` rotation & translation (derived from the mean neutral TCP offset),
    preserving true inter-gripper distance.
    """
    cal = build_offset_comparison_calibration(base_cal, mode, **kwargs)
    b0 = {k: np.asarray(v, dtype=float) for k, v in bones_seq[anchor_frame_index].items()}
    anc = bundle.neutral_anchor(cal, b0)
    if anc is None:
        # Non-neutral calibration uses shared robot_from_world directly.
        targets_by_side = {s: [] for s in cal["sides"]}
        for bones in bones_seq:
            bw = {k: np.asarray(v, dtype=float) for k, v in bones.items()}
            t = bundle.absolute_targets(bw, cal, anchor=None)
            for s in cal["sides"]:
                targets_by_side[s].append(t[s])
        rw_diff_mm = 0.0
    else:
        if shared_world_frame and len(anc) == 2:
            # Average the per-side neutral base shifts so left & right stay in one rigid frame
            mean_t_bw = np.mean([anc[s][0][:3, 3] for s in ("left", "right")], axis=0)
            for s in ("left", "right"):
                anc[s][0][:3, 3] = mean_t_bw
        rw_diff_mm = (
            float(np.linalg.norm(anc["left"][0][:3, 3] - anc["right"][0][:3, 3]) * 1000.0)
            if "left" in anc and "right" in anc
            else 0.0
        )
        targets_by_side = {s: [] for s in cal["sides"]}
        for bones in bones_seq:
            bw = {k: np.asarray(v, dtype=float) for k, v in bones.items()}
            t = bundle.absolute_targets(bw, cal, anchor=anc)
            for s in cal["sides"]:
                targets_by_side[s].append(t[s])

    result: dict[str, Any] = {
        "mode": mode,
        "diagnostic_only": mode == "zero_offset",
        "shared_world_frame": shared_world_frame,
        "anchor_frame_index": anchor_frame_index,
        "rw_left_right_offset_mm": rw_diff_mm,
        "sides": {},
    }
    for s, mats in targets_by_side.items():
        pts = np.asarray([m[:3, 3] for m in mats], dtype=float)
        quats = np.asarray([Rotation.from_matrix(m[:3, :3]).as_quat() for m in mats], dtype=float)
        result["sides"][s] = {
            "tf_translation_mm": (
                (anc[s][1][:3, 3] * 1000.0).tolist()
                if anc is not None
                else (np.asarray(cal["sides"][s]["source_from_tcp"])[:3, 3] * 1000.0).tolist()
            ),
            "trajectory_metrics": compute_trajectory_metrics(pts, quats),
        }
    if "left" in targets_by_side and "right" in targets_by_side:
        pts_l = np.asarray([m[:3, 3] for m in targets_by_side["left"]], dtype=float)
        pts_r = np.asarray([m[:3, 3] for m in targets_by_side["right"]], dtype=float)
        dist = np.linalg.norm(pts_l - pts_r, axis=1) * 1000.0
        result["inter_tcp_distance_mm"] = {
            "min": float(dist.min()),
            "mean": float(dist.mean()),
            "max": float(dist.max()),
            "std": float(dist.std()),
        }
    return result


def audit_plan_and_dataset(
    config: dict[str, Any],
    *,
    raw_session_path: str | Path,
    calibration_path: str | Path,
    plan_path: str | Path,
    dataset_root: str | Path | None = None,
    dataset_episode_index: int = 0,
    repo_id: str | None = None,
    reference_path: str | Path | None = None,
) -> dict[str, Any]:
    """Run the full 10-stage Phase 1 audit on a recorded episode and its converted plan/dataset."""
    cal = bundle.load_calibration(calibration_path, config)
    plan = json.loads(Path(plan_path).read_text(encoding="utf-8"))
    frames = plan["frames"]
    fps = int(plan["fps"])
    session = Session(raw_session_path)
    start, end = frames[0]["source_time_s"], frames[-1]["source_time_s"]
    native = [row["bones"] for row in session.motion if start <= row["timestamp_s"] <= end]

    bones_seq = [{k: np.asarray(v, dtype=float) for k, v in fr["world_bones"].items()} for fr in frames]
    bones0 = bones_seq[0]
    anchor0 = bundle.neutral_anchor(cal, bones0)
    r_bw0 = _neutral_world_rotation(bones0)

    # Check reference verification behavior (6.3)
    ref_doc = json.loads(Path(reference_path).read_text(encoding="utf-8")) if reference_path else None
    ref_zero_sample_bypass = bool(
        ref_doc is not None
        and (cal.get("registration") or {}).get("mode") == "neutral_pose"
        and ref_doc.get("point_kind") == "neutral_pose"
        and len(ref_doc.get("points", [])) == 0
    )

    sim = FullMujocoSimulation({**config["robot"], "fixed_gripper_tcp": True}, gui=False)
    fk = {s: FullModelFK(sim.model, s, sim.mujoco) for s in SIDES}
    try:
        stages: dict[str, dict[str, dict[str, np.ndarray]]] = {s: {} for s in SIDES}
        for s in SIDES:
            bone_id = BONES[s]
            raw_pts = np.asarray([b[bone_id][:3, 3] for b in bones_seq], dtype=float)
            raw_quats = np.asarray(
                [Rotation.from_matrix(b[bone_id][:3, :3]).as_quat() for b in bones_seq], dtype=float
            )
            world_wrist_pts = (r_bw0 @ raw_pts.T).T
            world_wrist_quats = np.asarray(
                [Rotation.from_matrix(r_bw0 @ b[bone_id][:3, :3]).as_quat() for b in bones_seq],
                dtype=float,
            )

            # Stage 4: Pivot-applied TCP in World (rotated into Robot Base axes without rw shift)
            if anchor0 is not None:
                tf = anchor0[s][1]
                piv_mats = [anchor0[s][0][:3, :3] @ (b[bone_id] @ tf)[:3, 3] for b in bones_seq]
                piv_pts = np.asarray(piv_mats, dtype=float)
                piv_quats = np.asarray(
                    [Rotation.from_matrix(anchor0[s][0][:3, :3] @ (b[bone_id] @ tf)[:3, :3]).as_quat() for b in bones_seq],
                    dtype=float,
                )
            else:
                tf = np.asarray(cal["sides"][s]["source_from_tcp"], dtype=float)
                r_cal = np.asarray(cal["robot_from_world"], dtype=float)[:3, :3]
                piv_pts = np.asarray([r_cal @ (b[bone_id] @ tf)[:3, 3] for b in bones_seq], dtype=float)
                piv_quats = np.asarray(
                    [Rotation.from_matrix(r_cal @ (b[bone_id] @ tf)[:3, :3]).as_quat() for b in bones_seq],
                    dtype=float,
                )

            # Stage 5: Neutral-anchor TCP
            ntcp_mats = [bundle.absolute_targets(b, cal, anchor=anchor0)[s] for b in bones_seq]
            ntcp_pts = np.asarray([m[:3, 3] for m in ntcp_mats], dtype=float)
            ntcp_quats = np.asarray([Rotation.from_matrix(m[:3, :3]).as_quat() for m in ntcp_mats], dtype=float)

            # Stage 6 & 7: IK Target and IK FK
            tgt_poses = np.asarray([f["arms"][s]["target_pose"] for f in frames], dtype=float)
            fk_poses = np.asarray([f["arms"][s]["fk_pose"] for f in frames], dtype=float)

            stages[s] = {
                "1_raw_mocopi_wrist": {"pts": raw_pts, "quats": raw_quats},
                "2_raw_mocopi_orientation_only": {"pts": raw_pts, "quats": raw_quats},
                "3_world_transformed_wrist": {"pts": world_wrist_pts, "quats": world_wrist_quats},
                "4_pivot_applied_tcp": {"pts": piv_pts, "quats": piv_quats},
                "5_neutral_anchor_tcp": {"pts": ntcp_pts, "quats": ntcp_quats},
                "6_ik_target_tcp": {"pts": tgt_poses[:, :3], "quats": tgt_poses[:, 3:]},
                "7_ik_fk_tcp": {"pts": fk_poses[:, :3], "quats": fk_poses[:, 3:]},
            }
            if len(native) >= 2:
                native_bones = np.asarray([row[bone_id] for row in native], dtype=float)
                stages[s]["0_native_mocopi_wrist_in_plan_interval"] = {
                    "pts": native_bones[:, :3, 3], "quats": Rotation.from_matrix(native_bones[:, :3, :3]).as_quat(),
                }

        # Stage 8: Recomputed FK from Dataset Parquet (if provided)
        if dataset_root is not None:
            import pyarrow.parquet as pq

            ds_dir = Path(dataset_root)
            pq_files = sorted((ds_dir / "data").rglob("*.parquet"))
            ds_rows = sorted(
                [
                    row
                    for file in pq_files
                    for row in pq.read_table(file, filters=[("episode_index", "=", dataset_episode_index)]).to_pylist()
                ],
                key=lambda r: r["frame_index"],
            )
            for s, sl in (("right", slice(0, 8)), ("left", slice(8, 16))):
                pts, quats = [], []
                for row in ds_rows:
                    q_deg = np.asarray(row["observation.state"], dtype=float)[sl]
                    p, q = fk[s].compute(q_deg)
                    pts.append(p)
                    quats.append(q)
                stages[s]["8_dataset_fk_tcp"] = {
                    "pts": np.asarray(pts, dtype=float),
                    "quats": np.asarray(quats, dtype=float),
                }

        # Stage 9: LeLab recorded_joint_frames FK (if repo_id provided)
        if repo_id is not None:
            try:
                from lelab.scorpion_view import recorded_joint_frames

                lelab_rows = recorded_joint_frames(repo_id, dataset_episode_index, None)
                for s, suf in (("left", "L"), ("right", "R")):
                    pts, quats = [], []
                    for lf in lelab_rows:
                        q_deg = [np.rad2deg(lf["joints"][f"joint{i}_{suf}"]) for i in range(8)]
                        p, q = fk[s].compute(q_deg)
                        pts.append(p)
                        quats.append(q)
                    stages[s]["9_lelab_playback_tcp"] = {
                        "pts": np.asarray(pts, dtype=float),
                        "quats": np.asarray(quats, dtype=float),
                    }
            except Exception as exc:
                for s in SIDES:
                    stages[s]["9_lelab_playback_error"] = {"error": str(exc)}  # type: ignore[assignment]

        # Stage 10: MuJoCo pipeline.replay repeatability check
        replay_check = pipeline.replay(config, plan, gui=False)
    finally:
        sim.close()

    stage_metrics: dict[str, dict[str, Any]] = {s: {} for s in SIDES}
    direction_checks: dict[str, Any] = {}
    ik_kinematics: dict[str, Any] = {}
    for s in SIDES:
        for st_name, payload in stages[s].items():
            if "error" in payload:
                stage_metrics[s][st_name] = payload
                continue
            stage_metrics[s][st_name] = compute_trajectory_metrics(payload["pts"], payload["quats"])
        direction_checks[s] = {
            "world_wrist_vs_pivot_tcp": direction_agreement(
                stages[s]["3_world_transformed_wrist"]["pts"],
                stages[s]["4_pivot_applied_tcp"]["pts"],
            ),
            "world_wrist_vs_ik_target": direction_agreement(
                stages[s]["3_world_transformed_wrist"]["pts"],
                stages[s]["6_ik_target_tcp"]["pts"],
            ),
            "ik_target_vs_ik_fk": direction_agreement(
                stages[s]["6_ik_target_tcp"]["pts"],
                stages[s]["7_ik_fk_tcp"]["pts"],
            ),
        }

        joints = np.asarray([f["arms"][s]["joint_deg"] for f in frames], dtype=float)
        arm_joints = joints[:, :7]
        vel = np.diff(arm_joints, axis=0) * fps
        acc = np.diff(vel, axis=0) * fps
        jerk = np.diff(acc, axis=0) * fps
        pos_errs = [float(f["arms"][s]["position_error_m"]) for f in frames]
        ori_errs = [float(f["arms"][s]["orientation_error_deg"]) for f in frames]
        max_step_per_frame = np.max(np.abs(np.diff(arm_joints, axis=0)), axis=1)
        # Detect wrist gimbal lock: joint4 and joint6 spinning in opposite directions near joint5 ~ 0
        j4_step = np.diff(arm_joints[:, 4])
        j6_step = np.diff(arm_joints[:, 6])
        gimbal_lock_frames = int(
            np.count_nonzero(
                (np.abs(arm_joints[:-1, 5]) < 15.0)
                & (np.abs(j4_step) > 5.0)
                & (np.abs(j6_step) > 5.0)
                & (j4_step * j6_step < 0)
            )
        )
        ik_kinematics[s] = {
            "ik_failure_rate": float(1.0 - np.mean([bool(f["arms"][s]["valid"]) for f in frames])),
            "workspace_clamp_rate": float(np.mean([bool(f["arms"][s]["workspace_clamped"]) for f in frames])),
            "position_error_m": errors(pos_errs),
            "orientation_error_deg": errors(ori_errs),
            "joint_velocity_deg_s": errors(np.abs(vel).ravel()),
            "joint_acceleration_deg_s2": errors(np.abs(acc).ravel()),
            "joint_jerk_deg_s3": errors(np.abs(jerk).ravel()),
            "max_step_deg_frames_over_10deg": int(np.count_nonzero(max_step_per_frame > 10.0)),
            "wrist_gimbal_lock_jump_frames": gimbal_lock_frames,
            "joint4_range_deg": [float(arm_joints[:, 4].min()), float(arm_joints[:, 4].max())],
            "joint5_range_deg": [float(arm_joints[:, 5].min()), float(arm_joints[:, 5].max())],
            "joint6_range_deg": [float(arm_joints[:, 6].min()), float(arm_joints[:, 6].max())],
        }

    # Inter-TCP distances at key stages
    inter_tcp = {}
    for st_name in ("1_raw_mocopi_wrist", "3_world_transformed_wrist", "4_pivot_applied_tcp", "6_ik_target_tcp", "7_ik_fk_tcp"):
        dist = np.linalg.norm(stages["left"][st_name]["pts"] - stages["right"][st_name]["pts"], axis=1) * 1000.0
        inter_tcp[st_name] = {
            "min_mm": float(dist.min()),
            "mean_mm": float(dist.mean()),
            "max_mm": float(dist.max()),
            "std_mm": float(dist.std()),
        }

    # 6.2 Offset mode comparisons
    offset_comparisons = {}
    for mode in OFFSET_MODES:
        try:
            offset_comparisons[mode] = compute_tcp_with_offset_mode(bones_seq, cal, mode)
        except ValueError as exc:
            offset_comparisons[mode] = {"available": False, "reason": str(exc)}
    offset_comparisons["zero_offset_shared_world"] = compute_tcp_with_offset_mode(
        bones_seq, cal, "zero_offset", shared_world_frame=True
    )

    # 6.3 Neutral anchor start-frame sensitivity
    anchor_sensitivity = []
    for idx in sorted({0, min(30, len(bones_seq) - 1), min(60, len(bones_seq) - 1), min(120, len(bones_seq) - 1)}):
        anchor_sensitivity.append(
            compute_tcp_with_offset_mode(bones_seq, cal, "existing_pivot", anchor_frame_index=idx)
        )

    collision_rate = float(np.mean([f["collision"]["count"] > 0 for f in frames]))
    return {
        "schema": "dual_scorpion.phase1_root_cause_audit.v1",
        "raw_session": str(session.root),
        "plan_path": str(Path(plan_path).resolve()),
        "calibration_id": cal["calibration_id"],
        "registration_mode": (cal.get("registration") or {}).get("mode"),
        "frames": len(frames),
        "fps": fps,
        "collision_rate": collision_rate,
        "neutral_anchor_audit": {
            "rw_left_right_diff_mm": float(
                np.linalg.norm(anchor0["left"][0][:3, 3] - anchor0["right"][0][:3, 3]) * 1000.0
            )
            if anchor0 is not None
            else 0.0,
            "reference_check_zero_sample_bypass": ref_zero_sample_bypass,
            "start_frame_sensitivity": anchor_sensitivity,
        },
        "stage_metrics": stage_metrics,
        "direction_checks": direction_checks,
        "inter_tcp_distance": inter_tcp,
        "ik_kinematics": ik_kinematics,
        "mujoco_replay_repeatability": replay_check,
        "offset_comparisons": offset_comparisons,
    }
