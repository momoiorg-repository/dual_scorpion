"""Replay human-pose datasets using a selected robot model, with metrics."""

import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import full_model_path
from ..geometry import MocopiSample, pose, world_arm_landmarks, world_hands
from ..obstacles import load_obstacles, obstacles_sha256
from ..runtime import TrackingGate
from .evaluate import _summary
from .fingerprint import dataset_fingerprint, file_sha256
from .session import POSE_BONES


def _file_hash(path):
    return file_sha256(path)


def model_fingerprint(config):
    """Identify the exact per-arm URDFs used for FK/IK, not a hard-coded revision."""
    return {side: _file_hash(path) for side, path in config["robot"]["urdf"].items()}


def _sample(state, timestamp):
    state = np.asarray(state, dtype=float)
    if state.shape != (49,) or not np.isfinite(state).all():
        raise ValueError("Expected 49 finite mocopi pose values")
    bones = {0: np.eye(4)}
    for index, (_, bone) in enumerate(POSE_BONES):
        value = state[index * 7 : (index + 1) * 7]
        bones[bone] = pose(value[:3], value[3:])
    return MocopiSample(timestamp, bones)


def _pose_vector(frame):
    return np.r_[frame[:3, 3], Rotation.from_matrix(frame[:3, :3]).as_quat()].tolist()


def _align_initial_targets(simulation, targets):
    """Solve the initial pose without applying the per-frame preview rate cap."""
    saved = []
    for arm in simulation.arms.values():
        saved.append((arm, arm.max_step, getattr(arm.solver, "max_step", None)))
        arm.max_step = 180.0
        if hasattr(arm.solver, "max_step"):
            arm.solver.max_step = 180.0
    try:
        simulation.update(targets, True, None)
        return all(arm.valid for arm in simulation.arms.values())
    finally:
        for arm, arm_step, solver_step in saved:
            arm.max_step = arm_step
            if solver_step is not None:
                arm.solver.max_step = solver_step


def replay_sim(
    config,
    dataset_path,
    episode=0,
    *,
    gui=True,
    realtime=True,
    show_camera=True,
    slowdown=1,
    sim_model="legacy",
    start_pose=None,
    obstacles=None,
    preview_max_step_deg=None,
    ik_mode="default",
    arm_posture=None,
    orientation_tolerance_deg=None,
):
    """Play an episode, returning a reviewable joint plan and simulation metrics."""
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    from ..__main__ import anchors

    if sim_model == "full":
        from ..full_mujoco import FullMujocoSimulation as Simulation
    elif sim_model == "legacy":
        from ..mujoco_sim import MujocoSimulation as Simulation
    else:
        raise ValueError("sim_model must be full or legacy")

    if not isinstance(slowdown, int) or not 1 <= slowdown <= 10:
        raise ValueError("slowdown must be an integer from 1 to 10")
    if ik_mode not in ("default", "position-only", "hand-6dof", "hand-6dof-upper-arm"):
        raise ValueError(f"Unsupported ik_mode: {ik_mode}")
    if ik_mode != "default" and sim_model != "full":
        raise ValueError("Non-default IK comparison modes require the Full MuJoCo model")
    retarget_config = dict(config["retarget"])
    if ik_mode == "default":
        if arm_posture is not None:
            retarget_config["arm_posture"] = arm_posture
    else:
        if ik_mode in ("position-only", "hand-6dof") and arm_posture not in (None, "hand-only"):
            raise ValueError(f"--ik-mode {ik_mode} conflicts with --arm-posture {arm_posture}")
        if ik_mode == "hand-6dof-upper-arm" and arm_posture not in (None, "upper-arm"):
            raise ValueError("--ik-mode hand-6dof-upper-arm requires --arm-posture upper-arm or no override")
        retarget_config["arm_posture"] = "upper-arm" if ik_mode == "hand-6dof-upper-arm" else "hand-only"
        retarget_config["orientation_enabled"] = ik_mode != "position-only"
    config = {**config, "retarget": retarget_config}
    print(f"IK mode: {ik_mode}; retarget arm_posture: {retarget_config['arm_posture']}")
    obstacle_scene = [] if obstacles is None else load_obstacles(obstacles)
    if obstacle_scene and sim_model != "full":
        raise ValueError("Obstacle scenes require the full MuJoCo model")
    home_start_pose = config["robot"].get("start_pose", "config")
    selected_start_pose = start_pose or config["robot"].get("retarget_start_pose", home_start_pose)
    if selected_start_pose not in ("work", "backwards", "neutral", "config"):
        raise ValueError("start_pose must be work, backwards, neutral or config")
    robot_config = config["robot"]
    if start_pose is not None and start_pose != robot_config.get("start_pose", "config"):
        robot_config = {**robot_config, "start_pose": start_pose}
    preview_step = (
        float(preview_max_step_deg)
        if preview_max_step_deg is not None
        else float(robot_config.get("preview_max_joint_step_deg", robot_config["max_joint_step_deg"]))
        if sim_model == "full"
        else float(robot_config["max_joint_step_deg"])
    )
    if not np.isfinite(preview_step) or preview_step <= 0:
        raise ValueError("preview_max_step_deg must be positive")
    simulation_robot_config = {
        **robot_config,
        "start_pose": selected_start_pose,
        "max_joint_step_deg": preview_step,
        "ik_mode": ik_mode,
        "ik_orientation_tolerance_deg": float(
            orientation_tolerance_deg
            if orientation_tolerance_deg is not None
            else robot_config.get("ik_orientation_tolerance_deg", 15.0)
        ),
    }
    root = Path(dataset_path)
    manifest_path = root / "meta" / "mocopi_dataset.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("schema") != "dual_scorpion.mocopi.lerobot.v1" or manifest.get("gripper_recorded"):
        raise ValueError("Unsupported mocopi dataset schema")
    content_hash = dataset_fingerprint(root)
    dataset = LeRobotDataset(manifest["repo_id"], root=root, video_backend="pyav")
    primary_image = "observation.images." + manifest.get("camera_role", "head")
    if not 0 <= episode < dataset.num_episodes:
        raise ValueError(f"Episode must be between 0 and {dataset.num_episodes - 1}")
    episode_meta = dataset.meta.episodes[episode]
    start, end = int(episode_meta["dataset_from_index"]), int(episode_meta["dataset_to_index"])
    source = manifest["sessions"][manifest["episodes"][episode]["source_session"]]["source"]
    plan = {
        "schema": "dual_scorpion.mocopi.robot_plan.v1",
        "dataset_manifest_sha256": _file_hash(manifest_path),
        "dataset_content_sha256": content_hash,
        "episode": episode,
        "task": episode_meta["tasks"][0],
        "source": source,
        "fps": dataset.fps,
        "slowdown": slowdown,
        "expected_frames": (end - start) * slowdown,
        "model_kind": "full_mujoco" if sim_model == "full" else "legacy_urdf",
        "start_pose": selected_start_pose,
        "retarget_start_pose": selected_start_pose,
        "home_start_pose": home_start_pose,
        "hardware_replay_allowed": sim_model == "legacy",
        "mujoco_model_sha256": _file_hash(full_model_path(config["robot"])) if sim_model == "full" else None,
        "obstacles": obstacle_scene,
        "obstacles_sha256": obstacles_sha256(obstacle_scene),
        "obstacle_count": len(obstacle_scene),
        "urdf_sha256": model_fingerprint(config) if sim_model == "legacy" else None,
        "joint_names": [f"joint{i}" for i in range(7)],
        "gripper_included": False,
        "max_joint_step_deg": preview_step,
        "preview_max_joint_step_deg": preview_step,
        "hardware_max_joint_step_deg": float(config["robot"]["max_joint_step_deg"]),
        "position_tolerance_m": float(config["robot"]["position_tolerance_m"]),
        "ik_orientation_weight": float(robot_config.get("ik_orientation_weight", 0.08)),
        "ik_mode": ik_mode,
        "ik_orientation_tolerance_deg": simulation_robot_config["ik_orientation_tolerance_deg"],
        "arm_posture": retarget_config["arm_posture"],
        "coordinate_frame": manifest.get("coordinate_frame"),
        "raw_mocopi_coordinate_frame": manifest.get("raw_mocopi_coordinate_frame"),
        "quaternion_order": manifest.get("quaternion_order"),
        "retarget": config["retarget"],
        "tcp": {
            "left": {"link": "l_link_8", "joint": "joint7_L", "origin": "link_frame"},
            "right": {"link": "r_link_8", "joint": "joint7_R", "origin": "link_frame"},
            "joint7_semantics": "gripper; fixed at zero and excluded from robot actions",
        },
        "frames": [],
        "failures": [],
    }
    errors = {
        side: {
            "position_m": [],
            "orientation_deg": [],
            "max_joint_step_deg": [],
            "joint_limit_margin_deg": [],
        }
        for side in ("left", "right")
    }
    collision_contacts = 0
    collision_frames = 0
    collision_max_penetration_m = 0.0
    collision_body_pairs = {}
    simulation = Simulation(
        simulation_robot_config,
        gui=gui,
        **({"obstacles": obstacle_scene} if sim_model == "full" else {}),
    )
    camera_window = None
    try:
        if gui and show_camera:
            from .video_view import CameraWindow

            camera_window = CameraWindow()
        first = _sample(dataset.hf_dataset[start]["observation.state"], 0)
        head = first.bones[10]
        initial_hands = world_hands(head, first)
        mappings = anchors(
            config,
            simulation,
            initial_hands,
            head,
            first,
            initial_anchor=sim_model == "full",
        )
        initial_targets = {side: mapping.target(initial_hands[side]) for side, mapping in mappings.items()}
        # The initial pose is solved with the same 6-DoF target for both
        # hand-6dof and hand-6dof-upper-arm.  Upper-arm guidance starts on the
        # first recorded frame so the two research conditions share an initial
        # joint configuration and motion limits.
        if sim_model == "full":
            posture_optional = ik_mode == "hand-6dof-upper-arm"
            if posture_optional:
                for arm in simulation.arms.values():
                    arm.posture_optional = True
            try:
                aligned = _align_initial_targets(simulation, initial_targets)
            finally:
                if posture_optional:
                    for arm in simulation.arms.values():
                        arm.posture_optional = False
                        arm.posture_solver = None
            if not aligned:
                raise RuntimeError(
                    "Cannot align Full-model initial TCP pose to the measured human start pose"
                )
        if sim_model == "full" and not obstacle_scene and simulation.collision_report()["count"]:
            raise RuntimeError("Measured human start pose causes a modeled robot self-collision")
        gate = TrackingGate(config["tracking"])
        start_wall = time.monotonic()
        for step in range((end - start) * slowdown):
            index = start + step // slowdown
            if not simulation.is_running():
                plan["failures"].append({"frame": index - start, "reason": "viewer closed"})
                break
            sample = _sample(dataset.hf_dataset[index]["observation.state"], (index - start) / dataset.fps)
            accepted = gate.accept((sample, None), sample.timestamp)
            if accepted is None:
                plan["failures"].append({"frame": index - start, "reason": gate.reason})
                break
            head, hands = accepted
            landmarks = world_arm_landmarks(head, sample)
            targets = {side: mapping.target(hands[side]) for side, mapping in mappings.items()}
            postures = {side: mapping.posture_target(landmarks, side) for side, mapping in mappings.items()}
            previous_joints = {side: arm.last_valid_target.copy() for side, arm in simulation.arms.items()}
            simulation.update(targets, True, postures)
            frame = {"time_s": step / dataset.fps, "source_frame": index - start, "arms": {}}
            collision = simulation.collision_report() if sim_model == "full" else None
            if collision is not None:
                collision_contacts += collision["count"]
                if collision["count"]:
                    collision_frames += 1
                    collision_max_penetration_m = max(
                        collision_max_penetration_m, collision["max_penetration_m"]
                    )
                    for pair, count in collision["body_pairs"].items():
                        collision_body_pairs[pair] = collision_body_pairs.get(pair, 0) + count
                frame["collision"] = {
                    "count": collision["count"],
                    "max_penetration_m": collision["max_penetration_m"],
                }
            for side, arm in simulation.arms.items():
                position, quaternion = arm.solver.fk_solver.compute(arm.last_valid_target)
                actual = pose(position, quaternion)
                position_error = float(np.linalg.norm(position - targets[side][:3, 3]))
                orientation_error = float(
                    np.rad2deg(Rotation.from_matrix(targets[side][:3, :3] @ actual[:3, :3].T).magnitude())
                )
                errors[side]["position_m"].append(position_error)
                errors[side]["orientation_deg"].append(orientation_error)
                errors[side]["max_joint_step_deg"].append(
                    float(np.max(np.abs(arm.last_valid_target[:7] - previous_joints[side][:7])))
                )
                if sim_model == "legacy":
                    errors[side]["joint_limit_margin_deg"].append(
                        float(
                            np.min(
                                np.r_[
                                    arm.last_valid_target[:7] - arm.lower[:7],
                                    arm.upper[:7] - arm.last_valid_target[:7],
                                ]
                            )
                        )
                    )
                if not arm.valid:
                    plan["failures"].append(
                        {
                            "frame": index - start,
                            "side": side,
                            "reason": arm.status,
                            "failure_kind": getattr(arm, "last_solve", {}).get("failure_kind"),
                        }
                    )
                arm_entry = {
                    "joint_deg": arm.last_valid_target[:7].tolist(),
                    "target_pose": _pose_vector(targets[side]),
                    "simulated_pose": _pose_vector(actual),
                    "valid": arm.valid,
                    "workspace_clamped": bool(arm.solver.last_solve_info.get("workspace_clamped", False)),
                    "retarget_clamped": bool(
                        np.linalg.norm(
                            mappings[side].scale
                            * mappings[side].rotation
                            @ (hands[side][:3, 3] - mappings[side].human[:3, 3])
                        )
                        > mappings[side].limit
                    ),
                }
                if ik_mode != "default":
                    arm_entry.update(
                        {
                            "ik_status": arm.status,
                            "solver_info": arm.solver.last_solve_info,
                            "posture_info": arm.posture_info,
                            "research_ik": getattr(arm, "last_solve", {}),
                        }
                    )
                if arm.solver.last_solve_info.get("used_position_only", False):
                    arm_entry["fallback"] = True
                frame["arms"][side] = arm_entry
            plan["frames"].append(frame)
            if camera_window:
                image = dataset[index][primary_image].permute(1, 2, 0).numpy()
                if not camera_window.show(image):
                    plan["failures"].append({"frame": index - start, "reason": "user stopped playback"})
                    break
            if realtime:
                time.sleep(max(0, start_wall + (step + 1) / dataset.fps - time.monotonic()))
    finally:
        if camera_window:
            camera_window.close()
        simulation.close()
    if dataset_fingerprint(root) != content_hash:
        raise ValueError("Source dataset changed during replay; create a new plan")

    def worst(values):
        return float(np.max(values)) if values else None

    position_tolerance = float(config["robot"]["position_tolerance_m"])
    step_limit = preview_step
    collision_scope = (
        "Native MJCF floor, non-adjacent robot bodies, and operator-declared obstacles"
        if sim_model == "full" and obstacle_scene
        else "Native MJCF floor and non-adjacent robot bodies; external obstacles are not modeled"
        if sim_model == "full"
        else "Not evaluated by the legacy kinematic preview"
    )
    feasibility = {
        "criteria": (
            "no IK failures, position error <= robot.position_tolerance_m, and joint step <= "
            "the simulation preview step limit"
            + (", and no modeled collisions" if sim_model == "full" else "")
        ),
        "position_tolerance_m": position_tolerance,
        "max_joint_step_limit_deg": step_limit,
        "hardware_max_joint_step_deg": float(config["robot"]["max_joint_step_deg"]),
        "ik_failures": len(plan["failures"]),
        "max_position_error_m": worst([value for side in errors for value in errors[side]["position_m"]]),
        "max_orientation_error_deg": worst(
            [value for side in errors for value in errors[side]["orientation_deg"]]
        ),
        "max_joint_step_observed_deg": worst(
            [value for side in errors for value in errors[side]["max_joint_step_deg"]]
        ),
        "modeled_collision_frames": collision_frames if sim_model == "full" else None,
        "scope": (
            "Model-based kinematic check; not a collision or hardware safety check"
            if sim_model == "legacy"
            else "Model-based kinematic and native-collision check; not an external-obstacle or "
            "hardware safety check"
        ),
    }
    feasibility["within_preview_tolerance"] = bool(
        not plan["failures"]
        and feasibility["max_position_error_m"] is not None
        and feasibility["max_position_error_m"] <= position_tolerance
        and feasibility["max_joint_step_observed_deg"] is not None
        and feasibility["max_joint_step_observed_deg"] <= step_limit + 1e-6
        and (sim_model == "legacy" or collision_frames == 0)
    )
    report = {
        "schema": "dual_scorpion.mocopi.simulation_metrics.v1",
        "frames": len(plan["frames"]),
        "requested_frames": (end - start) * slowdown,
        "source_frames": end - start,
        "slowdown": slowdown,
        "fps": dataset.fps,
        "source": source,
        "episode": episode,
        "task": plan["task"],
        "model_kind": plan["model_kind"],
        "ik_mode": plan["ik_mode"],
        "arm_posture": plan["arm_posture"],
        "ik_orientation_tolerance_deg": plan["ik_orientation_tolerance_deg"],
        "start_pose": plan["start_pose"],
        "retarget_start_pose": plan.get("retarget_start_pose", plan["start_pose"]),
        "home_start_pose": plan.get("home_start_pose"),
        "hardware_replay_allowed": plan["hardware_replay_allowed"],
        "joint_limit_source": "unmeasured" if sim_model == "full" else "legacy_urdf",
        "mujoco_model_sha256": plan["mujoco_model_sha256"],
        "obstacles_sha256": plan["obstacles_sha256"],
        "obstacle_count": plan["obstacle_count"],
        "urdf_sha256": plan["urdf_sha256"],
        "ik_failures": plan["failures"],
        "tracking": {
            side: {key: _summary(values) for key, values in info.items()} for side, info in errors.items()
        },
        # The full-model preview has no reachable-workspace clamp stage, so an
        # aggregate of zero would be read as "no workspace violations". Report
        # "not evaluated" instead; reachability shows up there as IK failure or
        # position error.
        "workspace_clamp_measured": sim_model == "legacy",
        "workspace_clamped_frames": None
        if sim_model == "full"
        else {
            side: sum(frame["arms"][side]["workspace_clamped"] for frame in plan["frames"])
            for side in ("left", "right")
        },
        "retarget_clamped_frames": {
            side: sum(frame["arms"][side]["retarget_clamped"] for frame in plan["frames"])
            for side in ("left", "right")
        },
        "collision_check": {
            "measured": sim_model == "full",
            "frames_with_collisions": collision_frames if sim_model == "full" else None,
            "contact_count": collision_contacts if sim_model == "full" else None,
            "max_penetration_m": collision_max_penetration_m if sim_model == "full" else None,
            "body_pairs": collision_body_pairs if sim_model == "full" else None,
            "obstacle_names": (
                [obstacle["name"] for obstacle in obstacle_scene] if sim_model == "full" else None
            ),
            "scope": collision_scope,
        },
        "feasibility": feasibility,
        "limits": (
            "Kinematic FK comparison only; does not measure physical robot error or collisions"
            if sim_model == "legacy"
            else "Kinematic FK and modeled-collision comparison; does not measure physical robot error, "
            "external obstacles, or hardware safety"
        ),
    }
    return plan, report
