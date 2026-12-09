"""Unified conversion pipeline (Tracking Modes A-E x IK Modes) + MuJoCo side-by-side video export."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import FullModelFK, FullMujocoSimulation
from ..geometry import pose, validate_pose
from ..ik_temporal import Temporal7DoFIK, TemporalIKConfig, optimize_episode_trajectory
from ..obstacles import load_obstacles
from ..posture import ArmPostureRetarget
from ..tracking_modes import FrameTrackingObservation
from . import gripper_bundle as bundle, gripper_pipeline as legacy_pipeline
from .contact_ik import contact_details, set_angles, swept_contact
from .gripper_calibration import SIDES, errors

UNIFIED_PLAN_SCHEMA = "dual_scorpion.unified_tracking_plan.v1"
ALL_IK_MODES = (
    *legacy_pipeline.IK_MODES,
    legacy_pipeline.COLLISION_IK,
    "temporal-7dof",
    "trajectory-opt",
)


def _pose_vec(mat: np.ndarray) -> list[float]:
    return np.r_[mat[:3, 3], Rotation.from_matrix(mat[:3, :3]).as_quat()].tolist()


def solve_ik_for_tracking(
    config: dict[str, Any],
    observations: list[FrameTrackingObservation],
    *,
    fps: int,
    ik_mode: str,
    tracking_mode: str,
    active_sides: tuple[str, ...] = ("left", "right"),
    obstacles: Any = None,
    park_deg: list[float] | None = None,
    temporal_ik_config: TemporalIKConfig | None = None,
    joint_limits_by_side: Any = None,
) -> dict[str, Any]:
    """Solve any IK Mode over any Tracking Mode A-E output without touching existing verified mapping."""
    if ik_mode not in ALL_IK_MODES:
        raise ValueError(f"Unsupported ik_mode {ik_mode!r}; choose from {ALL_IK_MODES}")

    n = len(observations)
    if n < 2:
        raise ValueError("Need >= 2 frames for IK planning")
    scene = load_obstacles(obstacles) if isinstance(obstacles, (str, Path)) else (obstacles or [])
    robot_cfg = {
        **config["robot"],
        "fixed_gripper_tcp": True,
        "start_pose": config["robot"].get("retarget_start_pose", "neutral"),
        "max_joint_step_deg": config["robot"].get("preview_max_joint_step_deg", 20.0),
    }

    # Delegate legacy IK modes cleanly when requested, or use Temporal7DoF / TrajectoryOpt
    sim = FullMujocoSimulation(robot_cfg, gui=False, obstacles=scene)
    try:
        inactive = set(SIDES) - set(active_sides)
        park_arr = np.asarray(park_deg if park_deg is not None else np.zeros(8), dtype=float)
        parked = dict.fromkeys(inactive, park_arr)
        parked_targets = {}
        for s, q in parked.items():
            p, rq = sim.arms[s].solver.fk_solver.compute(q)
            parked_targets[s] = pose(p, rq)

        # Build targets_seq & optional elbows_seq
        targets_seq: list[dict[str, np.ndarray]] = []
        elbows_seq: list[dict[str, np.ndarray]] = []
        grippers_seq: list[dict[str, float]] = []
        posture_maps: dict[str, ArmPostureRetarget] = {}
        last_valid_targets = {s: parked_targets.get(s, sim.initial_ee[s]) for s in SIDES}

        for obs in observations:
            t_map: dict[str, np.ndarray] = dict(parked_targets)
            for s in active_sides:
                if obs.valid.get(s) and obs.robot_from_tcp.get(s) is not None:
                    t_map[s] = validate_pose(obs.robot_from_tcp[s])
                    last_valid_targets[s] = t_map[s]
                else:
                    # Hold last valid TCP target when tracking is lost
                    t_map[s] = last_valid_targets[s]
            targets_seq.append(t_map)
            grippers_seq.append({s: float(obs.jaw_cad_deg.get(s, 0.0)) for s in SIDES})

            e_map: dict[str, np.ndarray] = {}
            if obs.mocopi_bones:
                for s in active_sides:
                    sh_k, el_k = legacy_pipeline.LANDMARKS[s]
                    if sh_k in obs.mocopi_bones and el_k in obs.mocopi_bones:
                        if s not in posture_maps:
                            posture_maps[s] = ArmPostureRetarget(
                                obs.mocopi_bones[sh_k],
                                obs.mocopi_bones[el_k],
                                sim.arms[s].solver.arm_state(sim.arms[s].last_valid_target),
                                np.eye(3),
                                gain=config["retarget"]["arm_posture_gain"],
                            )
                        e_map[s] = posture_maps[s].target(obs.mocopi_bones[sh_k], obs.mocopi_bones[el_k]).elbow
            elbows_seq.append(e_map)

        if ik_mode in ("temporal-7dof", "trajectory-opt"):
            ik_cfg = temporal_ik_config or TemporalIKConfig(
                position_tolerance_m=float(config["robot"]["position_tolerance_m"]),
                orientation_tolerance_deg=float(config["robot"].get("ik_orientation_tolerance_deg", 15.0)),
                max_joint_step_deg=float(config["robot"].get("preview_max_joint_step_deg", 15.0)),
                joint_limits_by_side=joint_limits_by_side,
            )
            if ik_mode == "trajectory-opt":
                step_results = optimize_episode_trajectory(
                    sim,
                    float(fps),
                    targets_seq,
                    active_sides=active_sides,
                    elbows_seq=elbows_seq,
                    grippers_seq=grippers_seq,
                    parked_deg=parked,
                    config=ik_cfg,
                )
            else:
                solver = Temporal7DoFIK(sim, float(fps), active_sides=active_sides, config=ik_cfg)
                try:
                    step_results = [
                        solver.step(
                            targets_seq[k],
                            elbows=elbows_seq[k],
                            grippers_deg=grippers_seq[k],
                            parked_deg=parked,
                            is_initial=(k == 0),
                        )
                        for k in range(n)
                    ]
                finally:
                    solver.close()
        else:
            # Existing IK modes ("default", "position-only", "hand-6dof", "hand-6dof-upper-arm", "collision-aware")
            sim.close()
            base_mode = "hand-6dof-upper-arm" if ik_mode == legacy_pipeline.COLLISION_IK else ik_mode
            sim = FullMujocoSimulation({**robot_cfg, "ik_mode": base_mode}, gui=False, obstacles=scene)
            from .contact_ik import ContactIK
            from .replay import _align_initial_targets

            refiner = (
                ContactIK(
                    sim,
                    robot_cfg["position_tolerance_m"],
                    robot_cfg.get("ik_orientation_tolerance_deg", 15.0),
                    robot_cfg["max_joint_step_deg"],
                    active_sides,
                )
                if ik_mode == legacy_pipeline.COLLISION_IK
                else None
            )
            step_results = []
            prev_row = None
            try:
                for k in range(n):
                    t_map = targets_seq[k]
                    posture_t = (
                        {
                            s: posture_maps[s].target(
                                observations[k].mocopi_bones[legacy_pipeline.LANDMARKS[s][0]],
                                observations[k].mocopi_bones[legacy_pipeline.LANDMARKS[s][1]],
                            )
                            for s in active_sides
                            if s in posture_maps
                        }
                        if base_mode in ("default", "hand-6dof-upper-arm")
                        else None
                    )
                    if k == 0:
                        if base_mode == "hand-6dof-upper-arm":
                            for arm in sim.arms.values():
                                arm.posture_optional = True
                        aligned = _align_initial_targets(sim, t_map)
                        if base_mode == "hand-6dof-upper-arm":
                            for arm in sim.arms.values():
                                arm.posture_optional = False
                                arm.posture_solver = None
                    else:
                        sim.update(t_map, True, posture_t)
                    joints = {
                        s: np.r_[sim.arms[s].last_valid_target[:7], grippers_seq[k][s]]
                        for s in active_sides
                    }
                    joints.update(parked)
                    ref = None
                    if refiner is not None:
                        joints, ref = refiner.refine(joints, t_map, elbows_seq[k])
                        if ref["accepted"]:
                            for s in active_sides:
                                sim.arms[s].last_valid_target = np.r_[joints[s][:7], 0.0]
                    set_angles(sim, joints)
                    hits = contact_details(sim)
                    sweep = swept_contact(sim, prev_row, joints) if prev_row is not None else None
                    prev_row = {s: joints[s].copy() for s in SIDES}
                    arms_diag = {}
                    all_ok = not hits and not sweep
                    for s in SIDES:
                        arm = sim.arms[s]
                        p_fk, q_fk = arm.solver.fk_solver.compute(joints[s][:7])
                        pos_e = float(np.linalg.norm(p_fk - t_map[s][:3, 3]))
                        ori_e = float(
                            np.rad2deg(
                                (Rotation.from_quat(q_fk).inv() * Rotation.from_matrix(t_map[s][:3, :3])).magnitude()
                            )
                        )
                        v_ok = bool(
                            s in inactive
                            or (ref["accepted"] if ref is not None else arm.valid and (aligned or k > 0))
                        )
                        all_ok = all_ok and v_ok
                        arms_diag[s] = {
                            "valid": v_ok,
                            "ik_status": "parked" if s in inactive else arm.status,
                            "failure_kind": getattr(arm, "last_solve", {}).get("failure_kind"),
                            "position_error_m": pos_e,
                            "orientation_error_deg": ori_e,
                        }
                    step_results.append(
                        {
                            "joints_deg": joints,
                            "arms": arms_diag,
                            "all_valid": all_ok,
                            "collisions": hits,
                            "swept_contact": sweep,
                        }
                    )
            finally:
                if refiner:
                    refiner.close()

        # Package unified frames & compute FK poses
        frames: list[dict[str, Any]] = []
        for k, (obs, step) in enumerate(zip(observations, step_results, strict=True)):
            set_angles(sim, step["joints_deg"])
            arms_out = {}
            for s in SIDES:
                p_fk, q_fk = sim.arms[s].solver.fk_solver.compute(step["joints_deg"][s][:7])
                fk_mat = pose(p_fk, q_fk)
                arms_out[s] = {
                    **step["arms"][s],
                    "joint_deg": np.asarray(step["joints_deg"][s], dtype=float).tolist(),
                    "target_pose": _pose_vec(targets_seq[k][s]),
                    "fk_pose": _pose_vec(fk_mat),
                    "position_error_m": float(np.linalg.norm(p_fk - targets_seq[k][s][:3, 3])),
                    "orientation_error_deg": float(np.rad2deg((Rotation.from_quat(q_fk).inv()
                        * Rotation.from_matrix(targets_seq[k][s][:3, :3])).magnitude())),
                }
            frames.append(
                {
                    "index": k,
                    "time_s": float(k / fps),
                    "source_time_s": float(obs.timestamp_s),
                    "arms": arms_out,
                    "tracking": {
                        "state": {s: obs.state[s].value for s in active_sides},
                        "valid": dict(obs.valid),
                        "confidence": dict(obs.confidence),
                        "reprojection_rmse_px": dict(obs.reprojection_rmse_px),
                        "visible_marker_ids": dict(obs.visible_marker_ids),
                        "camera_monitor": obs.camera_monitor,
                        "encoder_angle_available": {s: s in obs.jaw_cad_deg for s in active_sides},
                        "raw_mocopi_wrist": {s: _pose_vec(tf) if tf is not None else None for s, tf in obs.mocopi_raw_wrist.items()},
                        "table_from_mocopi_wrist": {s: _pose_vec(tf) if tf is not None else None for s, tf in obs.table_from_wrist.items()},
                        "table_from_tcp": {s: _pose_vec(tf) if tf is not None else None for s, tf in obs.table_from_tcp.items()},
                        "wrist_from_tcp": {s: _pose_vec(tf) if tf is not None else None for s, tf in obs.wrist_from_tcp.items()},
                        "registered_mocopi_robot_base": {key: _pose_vec(tf) for key, tf in obs.mocopi_bones.items()},
                        "world_from_body": {
                            s: (obs.world_from_body[s].tolist() if obs.world_from_body.get(s) is not None else None)
                            for s in active_sides
                        },
                        "apriltag_body": {
                            s: (obs.apriltag_body[s].tolist() if obs.apriltag_body.get(s) is not None else None)
                            for s in active_sides
                        },
                        "imu_prediction_body": {
                            s: (
                                obs.imu_prediction_body[s].tolist()
                                if obs.imu_prediction_body.get(s) is not None
                                else None
                            )
                            for s in active_sides
                        },
                    },
                    "collision": {"count": len(step["collisions"]), "contacts": step["collisions"]},
                    "swept_contact": step["swept_contact"],
                }
            )

        return {
            "schema": UNIFIED_PLAN_SCHEMA,
            "fps": int(fps),
            "tracking_mode": tracking_mode,
            "ik_mode": ik_mode,
            "active_sides": list(active_sides),
            "robot": bundle.model_identity(config),
            "obstacles": sim.obstacles,
            "frames": frames,
        }
    finally:
        sim.close()


def render_mujoco_frame_rgb(
    sim: FullMujocoSimulation,
    renderer: Any,
    frame: dict[str, Any],
    *,
    camera: str | None = None,
) -> np.ndarray:
    """Render one synchronized MuJoCo RGB frame with target/FK overlays."""
    joints = {s: frame["arms"][s]["joint_deg"] for s in SIDES}
    set_angles(sim, joints)
    for s in SIDES:
        t_vec = frame["arms"][s]["target_pose"]
        t_mat = pose(t_vec[:3], t_vec[3:])
        marker = sim.model.body(f"{s}/target").mocapid[0]
        sim.data.mocap_pos[marker] = t_mat[:3, 3]
        sim.data.mocap_quat[marker] = Rotation.from_matrix(t_mat[:3, :3]).as_quat()[[3, 0, 1, 2]]
    sim.mujoco.mj_forward(sim.model, sim.data)
    if camera:
        renderer.update_scene(sim.data, camera=camera)
    else:
        cam = sim.mujoco.MjvCamera()
        cam.lookat[:] = [0.0, 0.14, 0.18]
        cam.distance = 0.85
        cam.azimuth = 135.0
        cam.elevation = -28.0
        renderer.update_scene(sim.data, camera=cam)
    return renderer.render().copy()


def export_synchronized_comparison_video(
    config: dict[str, Any],
    plan: dict[str, Any],
    output_mp4: str | Path,
    *,
    human_images: list[np.ndarray] | None = None,
    tile_width: int = 640,
    tile_height: int = 480,
    cancel=None,
) -> Path:
    """Export side-by-side Human Camera + MuJoCo Replay MP4 annotated with Tracking/IK modes and errors."""
    import av

    sim = FullMujocoSimulation(
        {**config["robot"], "fixed_gripper_tcp": True}, gui=False, obstacles=plan.get("obstacles", [])
    )
    renderer = sim.mujoco.Renderer(sim.model, height=tile_height, width=tile_width)
    out = Path(output_mp4)
    temporary = out.with_name(f".{out.stem}.partial{out.suffix}")
    out.parent.mkdir(parents=True, exist_ok=True)
    fps = int(plan["fps"])
    total_w = tile_width * (2 if human_images is not None else 1)

    try:
        with av.open(str(temporary), mode="w", options={"movflags": "faststart"}) as container:
            stream = container.add_stream("libx264", rate=fps, options={"preset": "veryfast", "crf": "20"})
            stream.width = total_w
            stream.height = tile_height
            stream.pix_fmt = "yuv420p"

            for idx, fr in enumerate(plan["frames"]):
                if cancel is not None and cancel():
                    break
                mj_rgb = render_mujoco_frame_rgb(sim, renderer, fr)
                mj_bgr = cv2.cvtColor(mj_rgb, cv2.COLOR_RGB2BGR)
                # Overlay status banner
                t_mode = plan.get("tracking_mode", "unknown")
                i_mode = plan.get("ik_mode", plan.get("mode", "unknown"))
                col_cnt = fr.get("collision", {}).get("count", 0)
                errs = [
                    f"{s[0].upper()}:{fr['arms'][s]['position_error_m']*1000:.1f}mm/{fr['arms'][s]['orientation_error_deg']:.1f}deg"
                    for s in plan.get("active_sides", SIDES)
                ]
                cv2.rectangle(mj_bgr, (0, 0), (tile_width, 46), (18, 22, 28), -1)
                cv2.putText(
                    mj_bgr,
                    f"Frame {idx:04d} | Track: {t_mode} | IK: {i_mode}",
                    (10, 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.46,
                    (240, 244, 248),
                    1,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    mj_bgr,
                    f"TCP: {plan.get('tcp_calibration_mode', 'legacy')} | {' '.join(errs)} | Col:{col_cnt}",
                    (10, 38),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.44,
                    (110, 231, 183) if col_cnt == 0 else (80, 100, 255),
                    1,
                    cv2.LINE_AA,
                )

                if human_images is not None and idx < len(human_images):
                    hum = cv2.resize(human_images[idx], (tile_width, tile_height))
                    cv2.rectangle(hum, (0, 0), (260, 26), (18, 22, 28), -1)
                    cv2.putText(hum, "Human Head Camera", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 244, 248), 1, cv2.LINE_AA)
                    combined = np.hstack((hum, mj_bgr))
                else:
                    combined = mj_bgr
                container.mux(stream.encode(av.VideoFrame.from_ndarray(combined, format="bgr24")))
            container.mux(stream.encode())
        if cancel is not None and cancel():
            temporary.unlink(missing_ok=True)
        else:
            temporary.replace(out)
    finally:
        renderer.close()
        sim.close()
    return out


def export_unified_dataset(
    config: dict[str, Any],
    plan: dict[str, Any],
    observations: list[FrameTrackingObservation],
    *,
    output_dir: str | Path,
    repo_id: str,
    task: str,
    camera_images: dict[str, list[np.ndarray]],
    calibration_id: str,
    tracking_profile_id: str | None = None,
    raw_session_meta: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Write a 16-channel LeRobot v3 dataset compatible with existing policy training & verification,
    storing tracking confidence, validity and provenance in the plan and metadata.
    """
    import pyarrow.parquet as pq

    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(output_dir).resolve()
    if root.exists():
        raise FileExistsError(f"Dataset output already exists: {root}")
    if not observations or len(plan["frames"]) != len(observations):
        raise ValueError("Plan frames and tracking observations must match")
    if int(plan["fps"]) != 30:
        raise ValueError("Training dataset output uses the existing 30 FPS contract")

    root.parent.mkdir(parents=True, exist_ok=True)
    active_sides = tuple(plan.get("active_sides", SIDES))
    recorded_sides = [s for s in legacy_pipeline.ROBOT_ORDER if s in active_sides]
    if plan.get("tcp_calibration_mode") == "zero_offset":
        raise ValueError("Zero Offset is a diagnostic TCP and cannot be exported for learning")
    if not recorded_sides or not all(s in frame.jaw_cad_deg for frame in observations for s in recorded_sides):
        raise ValueError("Dataset export needs synchronized calibrated encoder angles for every active gripper")
    for idx, frame in enumerate(plan["frames"]):
        if frame["collision"]["count"] or frame.get("swept_contact"):
            raise ValueError(f"Dataset export refused because frame {idx} contains a collision")
        if any(not observations[idx].valid.get(s) or not frame["arms"][s]["valid"] for s in recorded_sides):
            raise ValueError(f"Dataset export refused because tracking or IK failed at frame {idx}")
    for side in recorded_sides:
        arm = [frame["arms"][side] for frame in plan["frames"]]
        if (errors([row["position_error_m"] for row in arm])["rmse"] > 0.005
                or errors([row["orientation_error_deg"] for row in arm])["rmse"] > 5.0):
            raise ValueError(f"{side} replay exceeds the 5 mm / 5° episode IK RMSE goals")
    features: dict[str, dict[str, Any]] = {}
    for cam_name, imgs in camera_images.items():
        if len(imgs) != len(observations):
            raise ValueError(f"Camera {cam_name} frame count differs from observations")
        h, w = imgs[0].shape[:2]
        features[f"observation.images.{cam_name}"] = {
            "dtype": "video",
            "shape": (3, h, w),
            "names": ["channels", "height", "width"],
        }

    for key in ("action", "observation.state"):
        features[key] = {"dtype": "float32", "shape": (16,), "names": legacy_pipeline.JOINTS}

    with TemporaryDirectory(prefix=".unified-ds-", dir=root.parent) as tmp:
        staged = Path(tmp) / "dataset"
        dataset = LeRobotDataset.create(
            repo_id=repo_id,
            fps=int(plan["fps"]),
            root=staged,
            features=features,
            robot_type="dual_scorpion_kinematic",
            use_videos=True,
            rgb_encoder=RGBEncoderConfig(vcodec="h264"),
            image_writer_threads=2,
        )
        try:
            frames = plan["frames"]
            for idx in range(len(frames) - 1):
                cur = frames[idx]
                nxt = frames[idx + 1]
                row: dict[str, Any] = {"task": task}
                for cam_name, imgs in camera_images.items():
                    row[f"observation.images.{cam_name}"] = cv2.cvtColor(imgs[idx], cv2.COLOR_BGR2RGB)
                row.update(
                    {
                        "observation.state": np.concatenate(
                            [cur["arms"][s]["joint_deg"] for s in legacy_pipeline.ROBOT_ORDER]
                        ).astype(np.float32),
                        "action": np.concatenate(
                            [nxt["arms"][s]["joint_deg"] for s in legacy_pipeline.ROBOT_ORDER]
                        ).astype(np.float32),
                    }
                )
                dataset.add_frame(row)
            dataset.save_episode()
        finally:
            dataset.finalize()

        stored = pq.read_table(staged / "data", columns=["frame_index", "observation.state", "action"])
        rows = sorted(stored.to_pylist(), key=lambda row: row["frame_index"])
        if len(rows) != len(plan["frames"]) - 1:
            raise ValueError("Stored dataset frame count differs from the verified trajectory")
        simulation = FullMujocoSimulation({**config["robot"], "fixed_gripper_tcp": True}, gui=False)
        fk_errors = {}
        stored_fk = {}
        try:
            for index, side in enumerate(legacy_pipeline.ROBOT_ORDER):
                fk = FullModelFK(simulation.model, side, simulation.mujoco)
                state_errors, orientation_errors = [], []
                stored_fk[side] = []
                window = slice(8 * index, 8 * (index + 1))
                for row, frame, next_frame in zip(rows, plan["frames"][:-1], plan["frames"][1:], strict=True):
                    target = frame["arms"][side]["fk_pose"]
                    p, q = fk.compute(row["observation.state"][window])
                    stored_fk[side].append(np.r_[p, q].tolist())
                    state_errors.append(float(np.linalg.norm(p - target[:3])))
                    orientation_errors.append(float(np.rad2deg((Rotation.from_quat(q).inv()
                        * Rotation.from_quat(target[3:])).magnitude())))
                    if not np.allclose(row["action"][window], next_frame["arms"][side]["joint_deg"], atol=1e-5, rtol=0):
                        raise ValueError("Stored next-frame action differs from the checked CAD joint command")
                fk_errors[side] = {"position_m": errors(state_errors), "orientation_deg": errors(orientation_errors)}
                if max(state_errors) > 1e-6 or max(orientation_errors) > 1e-4:
                    raise ValueError(f"Stored {side} joint FK differs from the validated trajectory")
        finally:
            simulation.close()

        manifest = {
            "schema": legacy_pipeline.DATASET_SCHEMA,
            "repo_id": repo_id,
            "calibration_id": calibration_id,
            "tracking_profile_id": tracking_profile_id,
            "tracking_mode": plan["tracking_mode"],
            "ik_mode": plan["ik_mode"],
            "tcp_calibration_mode": plan.get("tcp_calibration_mode"),
            "robot": plan["robot"],
            "capture_source": (raw_session_meta or {}).get("source", "unknown"),
            "state_semantics": "synthetic MuJoCo kinematics in CAD degrees, no physical robot feedback",
            "action_semantics": "next-frame CAD joint targets in degrees, apply verified motor mapping before execution",
            "full_plan_sha256": hashlib.sha256(json.dumps(plan, sort_keys=True).encode()).hexdigest(),
            "state_action_names": legacy_pipeline.JOINTS,
            "gripper_recorded": True,
            "stored_joint_fk": fk_errors,
            "active_sides": recorded_sides,
            "contact_dynamics_verified": False,
        }
        if "model_provenance" in plan:
            manifest["model_provenance"] = plan["model_provenance"]
        bundle.write_new_json(staged / "meta/human_gripper_dataset.json", manifest)
        bundle.write_new_json(staged / "meta/tracking_plan.json", plan)
        bundle.write_new_json(staged / "meta/tracking_dataset_fk.json", stored_fk)
        staged.rename(root)
    return manifest


def export_plan_artifacts(plan: dict[str, Any], output_dir: str | Path) -> dict[str, str]:
    """Write JSON, JSONL, and CSV exports of a unified tracking/IK plan."""
    import csv

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    plan_json = out / "replay_plan.json"
    frames_jsonl = out / "frames.jsonl"
    frames_csv = out / "frames.csv"
    plan_json.write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
    with frames_jsonl.open("w", encoding="utf-8") as jl, frames_csv.open("w", newline="", encoding="utf-8") as cf:
        writer = csv.writer(cf)
        writer.writerow(
            [
                "frame",
                "time_s",
                "tracking_mode",
                "ik_mode",
                "left_valid",
                "left_conf",
                "left_pos_err_mm",
                "left_ori_err_deg",
                "right_valid",
                "right_conf",
                "right_pos_err_mm",
                "right_ori_err_deg",
                "collision_count",
            ]
        )
        for fr in plan["frames"]:
            jl.write(json.dumps(fr) + "\n")
            tr = fr.get("tracking", {})
            writer.writerow(
                [
                    fr["index"],
                    fr["time_s"],
                    plan.get("tracking_mode"),
                    plan.get("ik_mode"),
                    (tr.get("valid") or {}).get("left"),
                    (tr.get("confidence") or {}).get("left"),
                    round(fr["arms"]["left"]["position_error_m"] * 1000.0, 3),
                    round(fr["arms"]["left"]["orientation_error_deg"], 3),
                    (tr.get("valid") or {}).get("right"),
                    (tr.get("confidence") or {}).get("right"),
                    round(fr["arms"]["right"]["position_error_m"] * 1000.0, 3),
                    round(fr["arms"]["right"]["orientation_error_deg"], 3),
                    fr.get("collision", {}).get("count", 0),
                ]
            )
    return {
        "replay_plan_json": str(plan_json),
        "frames_jsonl": str(frames_jsonl),
        "frames_csv": str(frames_csv),
    }


def trajectory_review(plan: dict[str, Any], side: str, dataset_fk: dict | None = None) -> dict[str, Any]:
    """Downsample for review after computing derivatives on the full clock grid."""
    frames = plan["frames"]
    fps = plan["fps"]
    stride = max(1, int(np.ceil(len(frames) / 600)))
    indices = list(range(0, len(frames), stride))
    if indices[-1] != len(frames) - 1:
        indices.append(len(frames) - 1)
    robot_from_table = np.asarray(plan.get("robot_from_table", np.eye(4)))
    traces = {
        "IK Target TCP": [row["arms"][side]["target_pose"] if row["tracking"]["valid"].get(side) else None for row in frames],
        "IK FK TCP": [row["arms"][side]["fk_pose"] for row in frames],
    }
    if dataset_fk and side in dataset_fk and len(dataset_fk[side]) == len(frames) - 1:
        traces["Dataset FK TCP"] = [*dataset_fk[side], None]
    for key, label in (
        ("table_from_mocopi_wrist", "Registered mocopi wrist"), ("apriltag_body", "AprilTag body"),
        ("world_from_body", "Tracked body"), ("imu_prediction_body", "IMU prediction"), ("table_from_tcp", "Calibrated TCP"),
    ):
        series = []
        for fr in frames:
            value = fr["tracking"].get(key, {}).get(side)
            if value is None:
                series.append(None)
            else:
                data = np.asarray(value, dtype=float)
                series.append(_pose_vec(robot_from_table @ (data if data.shape == (4, 4) else pose(data[:3], data[3:]))))
        if any(item is not None for item in series):
            traces[label] = series
    raw_wrist = [row["tracking"].get("raw_mocopi_wrist", {}).get(side) for row in frames]
    joints = np.asarray([fr["arms"][side]["joint_deg"] for fr in frames])
    velocities = np.diff(joints, prepend=joints[:1], axis=0) * fps
    accelerations = np.diff(velocities, prepend=velocities[:1], axis=0) * fps
    jerks = np.diff(accelerations, prepend=accelerations[:1], axis=0) * fps
    signals = {
        "joint_deg": joints.tolist(), "velocity": velocities.tolist(), "acceleration": accelerations.tolist(),
        "jerk": jerks.tolist(), "wrist_from_tcp": [fr["tracking"].get("wrist_from_tcp", {}).get(side) for fr in frames],
        "confidence": [fr["tracking"]["confidence"].get(side) for fr in frames],
        "reprojection": [fr["tracking"]["reprojection_rmse_px"].get(side) for fr in frames],
        "camera_sync_ms": [fr.get("camera_sync_error_ms") for fr in frames],
        "raw_wrist": raw_wrist,
    }

    def selected(series):
        return [series[i] for i in indices]

    path_length = {}
    for name, values in traces.items():
        cumulative = 0.0
        result = []
        previous = None
        for value in values:
            if value is not None and previous is not None:
                cumulative += float(np.linalg.norm(np.asarray(value[:3]) - np.asarray(previous[:3])) * 1000)
            result.append(cumulative if value is not None else None)
            previous = value
        path_length[name] = selected(result)

    return {
        "fps": fps, "frame_indices": indices, "time_s": [frames[index]["time_s"] for index in indices],
        "total_frames": len(frames), "traces": {name: selected(values) for name, values in traces.items()},
        "path_length_mm": path_length,
        "signals": {name: selected(values) for name, values in signals.items()},
        "table_region": plan.get("table_region_robot_m", []),
        "registered_bones": [frames[index]["tracking"].get("registered_mocopi_robot_base", {}) for index in indices],
        "robot_deg": [{arm: frames[index]["arms"][arm]["joint_deg"] for arm in SIDES} for index in indices],
    }
