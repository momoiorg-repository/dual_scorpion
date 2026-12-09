"""Absolute, calibrated HumanGripper trajectories and offline replay."""

import csv
import json
import time
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import FullMujocoSimulation
from ..ik_temporal import Temporal7DoFIK, TemporalIKConfig, optimize_episode_trajectory
from ..obstacles import load_obstacles
from ..posture import ArmPostureRetarget
from . import gripper_bundle as bundle
from .contact_ik import CollisionDistance, ContactIK, contact_details, set_angles, swept_contact
from .gripper_calibration import BONES, SIDES, errors, interval, map_gripper, nominal_gripper_inverted
from .replay import _align_initial_targets
from .session import (
    POSE_BONES,
    STATE_NAMES,
    Session,
    accessory_stream as _stream,
    camera_profiles,
    camera_streams,
    common_stream_end,
    nearest_index,
    pose_vectors,
)

DATASET_SCHEMA = "dual_scorpion.human_gripper.dataset.v1"
PLAN_SCHEMA = "dual_scorpion.human_gripper.plan.v1"
IK_MODES = ("default", "position-only", "hand-6dof", "hand-6dof-upper-arm")
COLLISION_IK = "collision-aware"
TEMPORAL_IK_MODES = ("temporal-7dof", "trajectory-opt")
SUPPORTED_IK_MODES = (*IK_MODES, COLLISION_IK, *TEMPORAL_IK_MODES)
ROBOT_ORDER = ("right", "left")
JOINTS = [
    name
    for side in ROBOT_ORDER
    for name in (*[f"{side}_joint{i}.pos" for i in range(7)], f"{side}_gripper.pos")
]
POSE_NAMES = [
    f"{side}.{component}"
    for side in ROBOT_ORDER
    for component in ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")
]
LANDMARKS = {"left": ("12", "13"), "right": ("16", "17")}


def _pose_vector(matrix):
    return np.r_[matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_quat()]


def reference_position(bones, calibration, side):
    tcp = bundle.absolute_targets(bones, calibration)[side]
    if calibration.get("method") == "with_camera_table":
        from .table_calibration import contact_from_tcp

        return contact_from_tcp(tcp, calibration["sides"][side])
    return tcp[:3, 3]


def _verify_reference(session, calibration, path, config):
    if path is None:
        raise ValueError(
            "Provide a same-session --reference-check to verify that the world origin has not shifted"
        )
    check = json.loads(Path(path).read_text())
    if check["mocopi_sha256"] != bundle.digest(session.root / "mocopi.jsonl"):
        raise ValueError("Reference check belongs to a different capture")
    if (
        calibration.get("registration", {}).get("mode") == "neutral_pose"
        and check.get("point_kind") == "neutral_pose"
    ):
        return {"mode": "neutral_pose", "samples": 0, "rmse": 0.0, "median": 0.0, "p95": 0.0, "max": 0.0}
    if calibration.get("method") == "with_camera_table" and check.get("point_kind") != "contact":
        raise ValueError("Table calibration reference must declare point_kind: contact")
    expected, residual = [], []
    for point in check["points"]:
        side, stamp = point["side"], point["timestamp_s"]
        # Read both sides with the same clock and world transform as the demonstration.
        bones, _ = bundle.world_bones_at(session, stamp, config["tracking"]["max_pair_dt_s"], BONES.values())
        target = reference_position(bones, calibration, side)
        known = np.asarray(point["robot_point_m"], dtype=float)
        if known.shape != (3,) or not np.isfinite(known).all():
            raise ValueError("Expected a measured robot-base xyz in metres")
        expected.append(known)
        residual.append(np.linalg.norm(target - known))
    expected = np.asarray(expected)
    if len(expected) < 3 or np.linalg.matrix_rank(expected - expected.mean(axis=0), tol=1e-4) < 2:
        raise ValueError("Session reference check needs three noncollinear measured points")
    metric = errors(residual)
    if metric["max"] > calibration["registration"]["threshold_m"]:
        raise ValueError("Session reference check failed. Renew world registration")
    return metric


def _camera_at(root, rows, stamps, when, gap):
    index = nearest_index(stamps, when)
    stamp = stamps[index]
    if abs(stamp - when) > gap:
        raise ValueError("Camera did not provide frames around the target timestamp")
    path = (root / rows[index]["file"]).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError("Invalid recorded camera path")
    return {"file": rows[index]["file"], "time_s": float(stamp), "index": index}


def synchronize(
    session, calibration, config, *, fps, gap, start=None, end=None, active=SIDES, mocopi_gap_s=None
):
    gaps = [gap] if mocopi_gap_s is None else [gap, mocopi_gap_s]
    if not isinstance(fps, int) or not 0 < fps <= 120 or not np.isfinite(gaps).all() or min(gaps) <= 0:
        raise ValueError("FPS must be 1..120 and synchronization tolerances must be positive")
    if not session.meta.get("gripper_recorded") or "accessories" not in session.meta:
        raise ValueError("This recording has no HumanGripper encoder streams")
    if (
        bundle.world_context(session) != calibration["world"]
        or session.meta["source"] != calibration["evidence"]
    ):
        raise ValueError("Capture and calibration world epoch or evidence do not match")
    bundle.check_sequence(session.motion)
    grippers = {}
    for side in active:
        profile = calibration["sides"][side]
        name = f"gripper_{side}"
        meta = session.meta["accessories"][name]
        if any(meta[key] != profile[key] for key in ("sensor_id", "mount_id")):
            raise ValueError(f"{side} sensor or mount changed")
        if meta["calibration_sha256"] != profile["gripper"]["human_calibration_sha256"]:
            raise ValueError(f"{side} encoder motor calibration changed")
        mapping = profile["gripper"]
        invert = meta.get("invert", "working_closed_count" in mapping and nominal_gripper_inverted(mapping))
        if type(invert) is not bool:
            raise ValueError(f"{side} recording must declare gripper inversion as true or false")
        rows, stamps = _stream(session, name)
        grippers[side] = rows, stamps, invert
    cameras = camera_streams(session)
    start = float(session.camera_times[0] if start is None else start)
    end = common_stream_end(session, gap) if end is None else float(end)
    if (
        not np.isfinite([start, end]).all()
        or not session.camera_times[0] <= start < end <= session.camera_times[-1]
    ):
        raise ValueError("Crop must be inside the usable head camera interval")
    steps = int(np.floor((end - start) * fps + 1e-8)) + 1
    if steps < 2:
        raise ValueError("Need at least two synchronized frames")
    previous = None
    for index in range(steps):
        stamp = start + index / fps
        try:
            bones, motion = bundle.world_bones_at(
                session, stamp, gap, [str(bone) for _, bone in POSE_BONES], mocopi_gap_s=mocopi_gap_s
            )
            bundle.check_pose_step(previous, bones, config["tracking"])
            measured = {}
            for side, (rows, stamps, invert) in grippers.items():
                a, b, alpha = interval(stamps, stamp, gap)
                if max(rows[k].get("read_duration_s", 0) for k in (a, b)) > gap:
                    raise ValueError(f"{side} encoder read latency exceeds synchronization tolerance")
                # Reject invalid endpoints before interpolation so a transient cannot be hidden.
                calibration_map = calibration["sides"][side]["gripper"]
                for k in (a, b):
                    map_gripper(calibration_map, rows[k]["count"], invert=invert)
                count = (1 - alpha) * rows[a]["count"] + alpha * rows[b]["count"]
                physical, angle = map_gripper(calibration_map, count, invert=invert)
                measured[side] = {
                    "count": count,
                    "physical_deg": physical,
                    "joint_deg": angle,
                    "times_s": [float(stamps[a]), float(stamps[b])],
                    "indices": [a, b],
                }
            images = {
                name: _camera_at(session.root, rows, stamps, stamp, gap)
                for name, (rows, stamps) in cameras.items()
            }
        except (ValueError, KeyError) as exc:
            raise ValueError(f"Frame {index} at {stamp:.3f} s: {exc}") from exc
        previous = bones
        yield {
            "index": index,
            "source_time_s": stamp,
            "time_s": index / fps,
            "motion": motion,
            "motion_times_s": [float(session.motion_times[i]) for i in motion[:2]],
            "bones": bones,
            "grippers": measured,
            "images": images,
        }


def _preview_angles(sim, joints):
    sim.data.qpos[:] = 0
    for side in SIDES:
        sim.data.qpos[sim.qpos_indices[side]] = np.deg2rad(joints[side])
    sim.mujoco.mj_forward(sim.model, sim.data)
    result = {}
    for side in SIDES:
        site = sim.data.site(f"{side}/tcp_site")
        result[side] = np.r_[site.xpos, Rotation.from_matrix(site.xmat.reshape(3, 3)).as_quat()]
    return result


def make_plan(
    config,
    samples,
    calibration,
    *,
    fps,
    mode,
    obstacles=None,
    active=SIDES,
    park=None,
    measure_clearance=False,
    joint_limits_by_side=None,
):
    if mode in TEMPORAL_IK_MODES:
        robot = {
            **config["robot"],
            "fixed_gripper_tcp": True,
            "start_pose": config["robot"].get("retarget_start_pose", config["robot"]["start_pose"]),
            "max_joint_step_deg": config["robot"].get("preview_max_joint_step_deg", 20.0),
        }
        sim = FullMujocoSimulation(robot, gui=False, obstacles=obstacles)
        clearance = CollisionDistance(sim) if measure_clearance else None
        inactive = set(SIDES) - set(active)
        parked = {side: np.asarray(park, dtype=float) for side in inactive}
        parked_targets = {}
        for side, q in parked.items():
            p, r = sim.arms[side].solver.fk_solver.compute(q)
            target = np.eye(4)
            target[:3, 3], target[:3, :3] = p, Rotation.from_quat(r).as_matrix()
            parked_targets[side] = target
        anchor = None
        posture_maps = {}
        targets_seq, elbows_seq, grippers_seq = [], [], []
        try:
            for sample in samples:
                bones = sample["bones"]
                if sample["index"] == 0:
                    anchor = bundle.neutral_anchor(calibration, bones)
                    for side in active:
                        shoulder, elbow = LANDMARKS[side]
                        arm = sim.arms[side]
                        world_rot = (
                            anchor[side][0][:3, :3]
                            if anchor is not None and side in anchor
                            else np.asarray(calibration["robot_from_world"])[:3, :3]
                        )
                        posture_maps[side] = ArmPostureRetarget(
                            bones[shoulder],
                            bones[elbow],
                            arm.solver.arm_state(arm.last_valid_target),
                            world_rot,
                            gain=config["retarget"]["arm_posture_gain"],
                        )
                targets_seq.append({**bundle.absolute_targets(bones, calibration, anchor=anchor), **parked_targets})
                elbows_seq.append(
                    {side: mapping.target(*(bones[k] for k in LANDMARKS[side])).elbow for side, mapping in posture_maps.items()}
                )
                grippers_seq.append({side: sample["grippers"][side]["joint_deg"] for side in active})

            ik_cfg = TemporalIKConfig(
                position_tolerance_m=float(robot["position_tolerance_m"]),
                orientation_tolerance_deg=float(robot.get("ik_orientation_tolerance_deg", 15)),
                max_joint_step_deg=float(robot["max_joint_step_deg"]),
                joint_limits_by_side=joint_limits_by_side,
            )
            begin = time.perf_counter()
            if mode == "trajectory-opt":
                step_results = optimize_episode_trajectory(
                    sim, float(fps), targets_seq, active_sides=active, elbows_seq=elbows_seq, grippers_seq=grippers_seq, parked_deg=parked, config=ik_cfg
                )
            else:
                solver = Temporal7DoFIK(sim, float(fps), active_sides=active, config=ik_cfg)
                try:
                    step_results = [
                        solver.step(
                            targets_seq[k],
                            elbows=elbows_seq[k],
                            grippers_deg=grippers_seq[k],
                            parked_deg=parked,
                            is_initial=(k == 0),
                        )
                        for k in range(len(samples))
                    ]
                finally:
                    solver.close()
            total_s = time.perf_counter() - begin
            frames = []
            for k, (sample, step) in enumerate(zip(samples, step_results, strict=True)):
                bones = sample["bones"]
                joints = step["joints_deg"]
                set_angles(sim, joints)
                actual = _preview_angles(sim, joints)
                hits = step["collisions"]
                collision = {"count": len(hits), "contacts": hits}
                if clearance is not None:
                    collision["minimum_distance_m"] = clearance.measure(hits)
                arms = {}
                for side in SIDES:
                    desired = _pose_vector(targets_seq[k][side])
                    angular = (
                        Rotation.from_quat(actual[side][3:]).inv() * Rotation.from_quat(desired[3:])
                    ).magnitude()
                    shoulder, elbow, _ = sim.arms[side].solver.arm_state(joints[side])
                    hs, he = (bones[key][:3, 3] for key in LANDMARKS[side])
                    human_dir = np.asarray(calibration["robot_from_world"])[:3, :3] @ (he - hs)
                    human_elbow = (calibration["robot_from_world"] @ np.r_[he, 1])[:3]
                    robot_dir = elbow - shoulder
                    angular_arm = np.rad2deg(
                        np.arccos(
                            np.clip(
                                human_dir
                                @ robot_dir
                                / max(np.linalg.norm(human_dir) * np.linalg.norm(robot_dir), 1e-12),
                                -1,
                                1,
                            )
                        )
                    )
                    diag = step["arms"][side]
                    arms[side] = {
                        "valid": bool(diag["valid"]),
                        "ik_status": diag["ik_status"],
                        "failure_kind": diag["failure_kind"],
                        "workspace_clamped": False,
                        "joint_deg": np.asarray(joints[side]).tolist(),
                        "target_pose": desired.tolist(),
                        "fk_pose": actual[side].tolist(),
                        "position_error_m": float(np.linalg.norm(actual[side][:3] - desired[:3])),
                        "orientation_error_deg": float(np.rad2deg(angular)),
                        "upper_arm_direction_error_deg": float(angular_arm),
                        "elbow_error_m": float(np.linalg.norm(elbow - human_elbow)),
                    }
                frames.append(
                    {
                        **{key: val for key, val in sample.items() if key != "bones"},
                        "world_bones": {key: value.tolist() for key, value in bones.items()},
                        "arms": arms,
                        "collision": collision,
                        "swept_contact": step["swept_contact"],
                        "collision_ik": None,
                        "ik_time_s": total_s / max(len(samples), 1),
                    }
                )
            return {
                "schema": PLAN_SCHEMA,
                "fps": fps,
                "mode": mode,
                "calibration_id": calibration["calibration_id"],
                "robot": calibration["robot"],
                "obstacles": sim.obstacles,
                "active_sides": list(active),
                **({"model_provenance": calibration["model_provenance"]} if "model_provenance" in calibration else {}),
                "frames": frames,
            }
        finally:
            sim.close()

    base_mode = "hand-6dof-upper-arm" if mode == COLLISION_IK else mode
    robot = {
        **config["robot"],
        "fixed_gripper_tcp": True,
        "ik_mode": base_mode,
        "start_pose": config["robot"].get("retarget_start_pose", config["robot"]["start_pose"]),
        "max_joint_step_deg": config["robot"].get("preview_max_joint_step_deg", 20.0),
    }
    sim = FullMujocoSimulation(robot, gui=False, obstacles=obstacles)
    clearance = CollisionDistance(sim) if measure_clearance else None
    frames, posture_maps = [], {}
    inactive = set(SIDES) - set(active)
    parked = {side: np.asarray(park, dtype=float) for side in inactive}
    parked_targets = {}
    for side, q in parked.items():
        p, r = sim.arms[side].solver.fk_solver.compute(q)
        target = np.eye(4)
        target[:3, 3], target[:3, :3] = p, Rotation.from_quat(r).as_matrix()
        parked_targets[side] = target
    refiner = (
        ContactIK(
            sim,
            robot["position_tolerance_m"],
            robot.get("ik_orientation_tolerance_deg", 15),
            robot["max_joint_step_deg"],
            active,
        )
        if mode == COLLISION_IK
        else None
    )
    previous = None
    anchor = None
    try:
        for sample in samples:
            bones = sample["bones"]
            if sample["index"] == 0:
                anchor = bundle.neutral_anchor(calibration, bones)
            target = {**bundle.absolute_targets(bones, calibration, anchor=anchor), **parked_targets}
            begin = time.perf_counter()
            if sample["index"] == 0:
                for arm in sim.arms.values():
                    if base_mode == "hand-6dof-upper-arm":
                        arm.posture_optional = True
                aligned = _align_initial_targets(sim, target)
                for arm in sim.arms.values():
                    if base_mode == "hand-6dof-upper-arm":
                        arm.posture_optional = False
                        arm.posture_solver = None
                if base_mode in ("hand-6dof-upper-arm", "default"):
                    for side in active:
                        shoulder, elbow = LANDMARKS[side]
                        arm = sim.arms[side]
                        world_rot = (
                            anchor[side][0][:3, :3]
                            if anchor is not None and side in anchor
                            else np.asarray(calibration["robot_from_world"])[:3, :3]
                        )
                        posture_maps[side] = ArmPostureRetarget(
                            bones[shoulder],
                            bones[elbow],
                            arm.solver.arm_state(arm.last_valid_target),
                            world_rot,
                            gain=config["retarget"]["arm_posture_gain"],
                        )
            posture = {
                side: mapping.target(*(bones[key] for key in LANDMARKS[side]))
                for side, mapping in posture_maps.items()
            }
            if sample["index"] != 0:
                sim.update(target, True, posture)
            ik_time_s = time.perf_counter() - begin
            joints = {
                side: [*sim.arms[side].last_valid_target[:7], sample["grippers"][side]["joint_deg"]]
                for side in active
            }
            joints.update(parked)
            refinement = None
            if refiner:
                joints, refinement = refiner.refine(joints, target, {s: p.elbow for s, p in posture.items()})
                if refinement["accepted"]:
                    for side in active:
                        sim.arms[side].last_valid_target = np.r_[joints[side][:7], 0.0]
            sweep = swept_contact(sim, previous, joints) if previous is not None else None
            previous = joints
            actual = _preview_angles(sim, joints)
            hits = contact_details(sim)
            collision = {"count": len(hits), "contacts": hits}
            ik_time_s = time.perf_counter() - begin
            if clearance is not None:
                collision["minimum_distance_m"] = clearance.measure(hits)
            arms = {}
            for side in SIDES:
                arm = sim.arms[side]
                desired = _pose_vector(target[side])
                angular = (
                    Rotation.from_quat(actual[side][3:]).inv() * Rotation.from_quat(desired[3:])
                ).magnitude()
                shoulder, elbow, _ = arm.solver.arm_state(joints[side])
                hs, he = (bones[key][:3, 3] for key in LANDMARKS[side])
                human_dir = np.asarray(calibration["robot_from_world"])[:3, :3] @ (he - hs)
                human_elbow = (calibration["robot_from_world"] @ np.r_[he, 1])[:3]
                robot_dir = elbow - shoulder
                angular_arm = np.rad2deg(
                    np.arccos(
                        np.clip(
                            human_dir
                            @ robot_dir
                            / max(np.linalg.norm(human_dir) * np.linalg.norm(robot_dir), 1e-12),
                            -1,
                            1,
                        )
                    )
                )
                arms[side] = {
                    "valid": bool(
                        side in inactive
                        or (
                            refinement["accepted"]
                            if refinement is not None
                            else arm.valid and (aligned or sample["index"] > 0)
                        )
                    ),
                    "ik_status": "parked" if side in inactive else arm.status,
                    "failure_kind": getattr(arm, "last_solve", {}).get("failure_kind"),
                    "workspace_clamped": bool(arm.solver.last_solve_info.get("workspace_clamped")),
                    "joint_deg": np.asarray(joints[side]).tolist(),
                    "target_pose": desired.tolist(),
                    "fk_pose": actual[side].tolist(),
                    "position_error_m": float(np.linalg.norm(actual[side][:3] - desired[:3])),
                    "orientation_error_deg": float(np.rad2deg(angular)),
                    "upper_arm_direction_error_deg": float(angular_arm),
                    "elbow_error_m": float(np.linalg.norm(elbow - human_elbow)),
                }
            frames.append(
                {
                    **{k: v for k, v in sample.items() if k != "bones"},
                    "world_bones": {key: value.tolist() for key, value in bones.items()},
                    "arms": arms,
                    "collision": collision,
                    "swept_contact": sweep,
                    "collision_ik": refinement,
                    "ik_time_s": ik_time_s,
                }
            )
        return {
            "schema": PLAN_SCHEMA,
            "fps": fps,
            "mode": mode,
            "calibration_id": calibration["calibration_id"],
            "robot": calibration["robot"],
            "obstacles": sim.obstacles,
            "active_sides": list(active),
            **(
                {"model_provenance": calibration["model_provenance"]}
                if "model_provenance" in calibration
                else {}
            ),
            "frames": frames,
        }
    finally:
        if refiner:
            refiner.close()
        sim.close()


def plan_metrics(plan, phases=None):
    frames, fps = plan["frames"], plan["fps"]
    summary = {
        "samples": len(frames),
        "collision_frames": sum(row["collision"]["count"] > 0 for row in frames),
        "swept_collision_segments": sum(bool(row.get("swept_contact")) for row in frames),
        "ik_time_ms": errors([row["ik_time_s"] * 1000 for row in frames[1:]]),
        "arms": {},
    }
    summary["collision_rate"] = summary["collision_frames"] / len(frames)
    if "minimum_distance_m" in frames[0]["collision"]:
        summary["minimum_collision_distance_m"] = min(f["collision"]["minimum_distance_m"] for f in frames)
        summary["clearance_search_limit_m"] = CollisionDistance.limit_m
    if phases:
        summary["phases"] = {}
        for name, (start, end) in phases.items():
            window = [f for f in frames if start <= f["source_time_s"] <= end]
            if not window:
                raise ValueError(f"No output frames in phase {name}")
            summary["phases"][name] = {
                "frames": len(window),
                "collision_frames": sum(f["collision"]["count"] > 0 for f in window),
                "arms": {
                    side: {
                        k: errors([f["arms"][side][k] for f in window])
                        for k in ("position_error_m", "orientation_error_deg")
                    }
                    for side in plan.get("active_sides", SIDES)
                },
            }
    for side in SIDES:
        data = [row["arms"][side] for row in frames]
        joints = np.asarray([row["joint_deg"] for row in data])
        result = {
            "success_rate": sum(row["valid"] for row in data) / len(data),
            "workspace_clamp_rate": sum(row["workspace_clamped"] for row in data) / len(data),
            "unreachable_rate": sum(row["failure_kind"] == "unreachable" for row in data) / len(data),
            "limit_violation_frames": int(
                np.count_nonzero(np.any(np.abs(joints[:, :7]) > 180 + 1e-8, axis=1))
            ),
        }
        for metric in (
            "position_error_m",
            "orientation_error_deg",
            "upper_arm_direction_error_deg",
            "elbow_error_m",
        ):
            values = [row[metric] for row in data if row[metric] is not None]
            result[metric] = errors(values) if values else None
        for order, unit in enumerate(("velocity_deg_s", "acceleration_deg_s2", "jerk_deg_s3"), 1):
            values = np.diff(joints, n=order, axis=0) * fps**order
            result[unit] = errors(np.abs(values).ravel()) if values.size else None
        summary["arms"][side] = result
    return summary


def _blocking_reasons(plan, config):
    reasons = []
    for frame in plan["frames"]:
        if frame["collision"]["count"]:
            reasons.append({"frame": frame["index"], "reason": "modeled contact"})
        if frame.get("swept_contact"):
            reasons.append({"frame": frame["index"], "reason": "interpolated modeled contact"})
        if frame.get("collision_ik") and not frame["collision_ik"]["accepted"]:
            reasons.append({"frame": frame["index"], "reason": frame["collision_ik"]["reason"]})
        for side, arm in frame["arms"].items():
            if (
                not arm["valid"]
                or arm["position_error_m"] > config["robot"]["position_tolerance_m"]
                or (
                    plan["mode"] != "position-only"
                    and arm["orientation_error_deg"] > config["robot"].get("ik_orientation_tolerance_deg", 15)
                )
            ):
                reasons.append({"frame": frame["index"], "side": side, "reason": arm["ik_status"]})
    return reasons


def write_dataset(session, plan, root, repo_id, calibration):
    root = Path(root).resolve()
    if root.exists():
        raise FileExistsError(f"Dataset output already exists: {root}")
    root.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".human-gripper-", dir=root.parent) as staging:
        staged_dataset = Path(staging) / "dataset"
        manifest = _write_staged_dataset(session, plan, staged_dataset, repo_id, calibration)
        if root.exists():
            raise FileExistsError(f"Dataset output already exists: {root}")
        staged_dataset.rename(root)
    return manifest


def dataset_features(session, plan):
    profiles = camera_profiles(session)
    cameras = {key: profiles[key] for key in plan["frames"][0]["images"]}
    features = {
        f"observation.images.{name}": {
            "dtype": "video",
            "shape": (3, info["height"], info["width"]),
            "names": ["channels", "height", "width"],
        }
        for name, info in cameras.items()
    }
    recorded_sides = [s for s in ROBOT_ORDER if s in plan.get("active_sides", SIDES)]
    for key, names in (
        ("action", JOINTS),
        ("observation.state", JOINTS),
        ("observation.mocopi.raw_state", STATE_NAMES),
        ("observation.robot.target_pose", POSE_NAMES),
        ("observation.robot.tcp_pose", POSE_NAMES),
        ("observation.gripper.angle_deg", recorded_sides),
        ("observation.gripper.count", recorded_sides),
    ):
        features[key] = {"dtype": "float32", "shape": (len(names),), "names": names}
    features["observation.capture.time_s"] = {"dtype": "float64", "shape": (1,), "names": None}
    return features, cameras, recorded_sides


def append_episode(dataset, session, plan):
    import cv2

    _, cameras, recorded_sides = dataset_features(session, plan)
    frames = plan["frames"]
    previous = {}
    for current, following in zip(frames, frames[1:], strict=False):
        frame = {"task": session.meta["task"]}
        for name, image_meta in current["images"].items():
            image = cv2.imread(str(session.root / image_meta["file"]))
            if image is None or image.shape[:2] != (cameras[name]["height"], cameras[name]["width"]):
                raise ValueError(f"Unreadable or incompatible recorded {name} image")
            frame[f"observation.images.{name}"] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

        def joint_vector(row):
            return np.concatenate([row["arms"][side]["joint_deg"] for side in ROBOT_ORDER]).astype(np.float32)

        a, b, alpha = current["motion"]
        raw = pose_vectors(session.motion[a if alpha <= 0.5 else b], previous)
        frame.update(
            {
                "observation.state": joint_vector(current),
                "action": joint_vector(following),
                "observation.mocopi.raw_state": np.concatenate(list(raw.values())),
                "observation.robot.target_pose": np.concatenate(
                    [current["arms"][s]["target_pose"] for s in ROBOT_ORDER]
                ).astype(np.float32),
                "observation.robot.tcp_pose": np.concatenate(
                    [current["arms"][s]["fk_pose"] for s in ROBOT_ORDER]
                ).astype(np.float32),
                "observation.gripper.angle_deg": np.asarray(
                    [current["grippers"][s]["physical_deg"] for s in recorded_sides], dtype=np.float32
                ),
                "observation.gripper.count": np.asarray(
                    [current["grippers"][s]["count"] for s in recorded_sides], dtype=np.float32
                ),
                "observation.capture.time_s": np.asarray([current["source_time_s"]], dtype=np.float64),
            }
        )
        dataset.add_frame(frame)
    dataset.save_episode()


def episode_manifest(session, plan, repo_id, calibration):
    _, cameras, recorded_sides = dataset_features(session, plan)
    working_closed_counts = {
        side: calibration["sides"][side]["gripper"]["working_closed_count"]
        for side in recorded_sides
        if "working_closed_count" in calibration["sides"][side]["gripper"]
    }
    return {
        "schema": DATASET_SCHEMA,
        "repo_id": repo_id,
        "calibration_id": calibration["calibration_id"],
        "robot": calibration["robot"],
        **({"model_provenance": plan["model_provenance"]} if "model_provenance" in plan else {}),
        "capture_source": session.meta["source"],
        "cameras": cameras,
        "raw_mocopi_sha256": bundle.digest(session.root / "mocopi.jsonl"),
        "state_semantics": "synthetic MuJoCo kinematics in CAD degrees, no physical robot feedback",
        "action_semantics": "next-frame CAD joint targets in degrees, apply verified motor mapping before execution",
        "full_plan_sha256": bundle.signature(plan),
        "state_action_names": JOINTS,
        "gripper_recorded": True,
        "gripper_angle_source": {
            side: calibration["sides"][side]["gripper"].get("angle_source", "measured")
            for side in recorded_sides
        },
        **({"gripper_working_closed_counts": working_closed_counts} if working_closed_counts else {}),
        "active_sides": recorded_sides,
        "world": calibration["world"],
        "contact_dynamics_verified": False,
    }


def _write_staged_dataset(session, plan, root, repo_id, calibration):
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    features, _, _ = dataset_features(session, plan)
    dataset = LeRobotDataset.create(
        repo_id=repo_id,
        fps=plan["fps"],
        root=root,
        features=features,
        robot_type="dual_scorpion_kinematic",
        use_videos=True,
        rgb_encoder=RGBEncoderConfig(vcodec="h264"),
        image_writer_threads=2,
    )
    try:
        append_episode(dataset, session, plan)
    finally:
        dataset.finalize()
    manifest = episode_manifest(session, plan, repo_id, calibration)
    bundle.write_new_json(root / "meta/human_gripper_dataset.json", manifest)
    return manifest


def run(
    config,
    raw,
    calibration_path,
    report_dir,
    *,
    fps,
    gap,
    reference,
    start,
    end,
    obstacles,
    mode="hand-6dof",
    output=None,
    repo_id=None,
    compare=False,
    include_temporal=False,
    compare_modes=None,
    side=None,
    park=None,
    strict_sync=None,
    phases_path=None,
    mocopi_gap_s=None,
    progress_callback=None,
    joint_limits_by_side=None,
):
    session = Session(raw)
    calibration = bundle.load_calibration(calibration_path, config)
    if (
        calibration["evidence"] != session.meta["source"]
        or bundle.world_context(session) != calibration["world"]
    ):
        raise ValueError("Capture and calibration have different evidence or reference")
    active = SIDES if side is None else (side,)
    if set(active) - calibration["sides"].keys():
        raise ValueError("Calibrate each active arm or select the calibrated arm with --side")
    if side is not None and (
        np.shape(park) != (8,) or not np.isfinite(park).all() or np.max(np.abs(park)) > 180
    ):
        raise ValueError("A single-arm episode requires eight finite inactive-arm CAD degrees in --park-deg")
    if side is None and park is not None:
        raise ValueError("--park-deg requires --side")
    verification = _verify_reference(session, calibration, reference, config)
    directory = Path(report_dir)
    if output is not None and Path(output).exists():
        raise FileExistsError(f"Dataset output already exists: {output}")
    directory.mkdir(parents=True, exist_ok=False)
    from .gripper_quality import sync_failure_message, sync_report

    quality = sync_report(session, fps, start, end, max_gap_s=gap, mocopi_gap_s=mocopi_gap_s)
    bundle.write_new_json(directory / "sync.json", quality)
    if (fps == 30 if strict_sync is None else strict_sync) and not quality["passes"]:
        raise ValueError(sync_failure_message(quality))
    samples = list(
        synchronize(
            session,
            calibration,
            config,
            fps=fps,
            gap=gap,
            start=start,
            end=end,
            active=active,
            mocopi_gap_s=mocopi_gap_s,
        )
    )
    scene = load_obstacles(obstacles) if isinstance(obstacles, (str, Path)) else obstacles
    phases = None
    if phases_path:
        import yaml

        phases = yaml.safe_load(Path(phases_path).read_text())
        if not phases or set(phases) - {"pre_grasp", "grasp", "lift", "place"}:
            raise ValueError("Use source-time intervals for pre_grasp, grasp, lift or place")
        for first, last in phases.values():
            if (
                not np.isfinite([first, last]).all()
                or not samples[0]["source_time_s"] <= first <= last <= samples[-1]["source_time_s"]
            ):
                raise ValueError("Each phase must fall within the exported task's timestamp_s range")
    reports = {}
    if compare and compare_modes is not None:
        selected_modes = tuple(dict.fromkeys(compare_modes))
        if not selected_modes or any(item not in SUPPORTED_IK_MODES for item in selected_modes):
            raise ValueError("Select supported IK modes for comparison")
        iter_modes = selected_modes
    else:
        default_compare = SUPPORTED_IK_MODES if include_temporal else (*IK_MODES, COLLISION_IK)
        iter_modes = default_compare if compare else (mode,)
    for index, name in enumerate(iter_modes):
        if progress_callback is not None:
            progress_callback(index, len(iter_modes), name, "solving")
        plan = make_plan(
            config,
            samples,
            calibration,
            fps=fps,
            mode=name,
            obstacles=scene,
            active=active,
            park=park,
            measure_clearance=compare,
            joint_limits_by_side=joint_limits_by_side,
        )
        metrics = plan_metrics(plan, phases)
        rejected = _blocking_reasons(plan, config)
        plan.update(
            {
                "raw_mocopi_sha256": bundle.digest(session.root / "mocopi.jsonl"),
                "session_reference": verification,
                "blocking_reasons": rejected,
                "evidence": calibration["evidence"],
                "sync_quality": quality,
            }
        )
        bundle.write_new_json(directory / f"{name}.plan.json", plan)
        reports[name] = {**metrics, "blocking_frames": len({row["frame"] for row in rejected})}
        if progress_callback is not None:
            progress_callback(index + 1, len(iter_modes), name, "done")
        if output is not None:
            if rejected:
                bundle.write_new_json(directory / "summary.json", reports)
                raise ValueError(f"Export refused: {len(rejected)} failing checks. See the saved plan.")
            write_dataset(session, plan, output, repo_id, calibration)
    bundle.write_new_json(directory / "summary.json", reports)
    with (directory / "summary.csv").open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["mode", "side", "metric", "value", "rmse", "p95", "max"])
        for name, report in reports.items():
            for side, stats in {
                **report["arms"],
                "both": {
                    "collision_rate": report["collision_rate"],
                    "swept_collision_segments": report["swept_collision_segments"],
                    "ik_time_ms": report["ik_time_ms"],
                    "blocking_frames": report["blocking_frames"],
                    **(
                        {"minimum_collision_distance_m": report["minimum_collision_distance_m"]}
                        if "minimum_collision_distance_m" in report
                        else {}
                    ),
                },
            }.items():
                for metric, value in stats.items():
                    if isinstance(value, dict):
                        writer.writerow([name, side, metric, "", value["rmse"], value["p95"], value["max"]])
                    else:
                        writer.writerow([name, side, metric, value, "", "", ""])
    return reports


def load_plan(path, config):
    plan = json.loads(Path(path).read_text(encoding="utf-8"))
    if plan.get("schema") != PLAN_SCHEMA or plan.get("robot") != bundle.model_identity(config):
        raise ValueError("Unsupported plan or mismatched robot model")
    if "model_provenance" in plan:
        from .with_camera_cad import require_model

        if plan["model_provenance"] != require_model(config):
            raise ValueError("With Camera plan provenance does not match the model")
    frames = plan["frames"]
    if len(frames) < 2 or not isinstance(plan["fps"], int) or not 0 < plan["fps"] <= 120:
        raise ValueError("Plan has an invalid frame count or FPS")
    for index, row in enumerate(frames):
        if row["index"] != index or abs(row["time_s"] - index / plan["fps"]) > 1e-8:
            raise ValueError("Invalid plan timing or frame sequence")
        for side in SIDES:
            for key, length in (("joint_deg", 8), ("fk_pose", 7), ("target_pose", 7)):
                values = np.asarray(row["arms"][side][key], dtype=float)
                if values.shape != (length,) or not np.isfinite(values).all():
                    raise ValueError(f"Invalid plan {side} {key} at frame {index}")
    return plan


def replay(config, plan, *, gui=False):
    from ..geometry import pose

    sim = FullMujocoSimulation(
        {**config["robot"], "fixed_gripper_tcp": True}, gui=gui, obstacles=plan["obstacles"]
    )
    differences, angles, collisions = [], [], 0
    try:
        for frame in plan["frames"]:
            if not sim.is_running():
                break
            for side in SIDES:
                expected = frame["arms"][side]["target_pose"]
                sim.targets[side] = pose(expected[:3], expected[3:])
            # The legacy preview puts the marker transforms in mocap; update them for this saved plan.
            with sim.viewer.lock() if sim.viewer else nullcontext():
                for side in SIDES:
                    marker = sim.model.body(f"{side}/target").mocapid[0]
                    target = sim.targets[side]
                    sim.data.mocap_pos[marker] = target[:3, 3]
                    sim.data.mocap_quat[marker] = Rotation.from_matrix(target[:3, :3]).as_quat()[[3, 0, 1, 2]]
                actual = _preview_angles(sim, {s: frame["arms"][s]["joint_deg"] for s in SIDES})
            differences.append(
                max(np.linalg.norm(actual[s][:3] - frame["arms"][s]["fk_pose"][:3]) for s in SIDES)
            )
            angles.append(
                max(
                    (
                        Rotation.from_quat(actual[s][3:]).inv()
                        * Rotation.from_quat(frame["arms"][s]["fk_pose"][3:])
                    ).magnitude()
                    for s in SIDES
                )
            )
            collisions += bool(contact_details(sim))
            if sim.viewer:
                sim.viewer.sync()
                time.sleep(1 / plan["fps"])
    finally:
        sim.close()
    return {
        "frames": len(differences),
        "expected_frames": len(plan["frames"]),
        "collision_frames": collisions,
        "fk_repeatability_m": errors(differences) if differences else None,
        "orientation_repeatability_deg": errors(np.rad2deg(angles)) if angles else None,
        "mode": "kinematic",
        "success": bool(
            len(differences) == len(plan["frames"]) and max(differences) < 1e-8 and max(angles) < 1e-8
        ),
    }


def verify_dataset(root, *, config=None):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(root)
    manifest = json.loads((root / "meta/human_gripper_dataset.json").read_text())
    if (
        manifest.get("schema") != DATASET_SCHEMA
        or not manifest.get("gripper_recorded")
        or not manifest.get("calibration_id")
    ):
        raise ValueError("Invalid HumanGripper manifest")
    if "model_provenance" in manifest:
        from .with_camera_cad import MJCF, require_model

        config = config if config is not None else {"robot": {"mujoco_full_model": str(MJCF)}}
        if manifest["model_provenance"] != require_model(config):
            raise ValueError("Dataset With Camera model provenance does not match")
    dataset = LeRobotDataset(manifest["repo_id"], root=root, video_backend="pyav")
    if any(
        dataset.features[key]["names"] != JOINTS or tuple(dataset.features[key]["shape"]) != (16,)
        for key in ("action", "observation.state")
    ):
        raise ValueError("Invalid HumanGripper feature names or shape")
    actions = np.asarray(dataset.hf_dataset["action"])
    states = np.asarray(dataset.hf_dataset["observation.state"])
    if actions.shape != states.shape or not len(actions) or actions.shape[1] != 16:
        raise ValueError("Invalid state/action dimensions")
    indices = np.asarray(dataset.hf_dataset["episode_index"])
    same_episode = indices[:-1] == indices[1:]
    if not np.array_equal(np.unique(indices), np.arange(dataset.num_episodes)):
        raise ValueError("Invalid episode indices")
    if "episodes" in manifest and len(manifest["episodes"]) != dataset.num_episodes:
        raise ValueError("HumanGripper episode provenance count differs from the dataset")
    if (
        not np.isfinite(actions).all()
        or not np.isfinite(states).all()
        or not np.array_equal(actions[:-1][same_episode], states[1:][same_episode])
    ):
        raise ValueError("Invalid HumanGripper action/state alignment")
    camera_keys = [key for key in dataset.features if key.startswith("observation.images.")]
    for index in {0, len(actions) - 1}:
        frame = dataset[index]
        if any(tuple(frame[key].shape) != tuple(dataset.features[key]["shape"]) for key in camera_keys):
            raise ValueError("Dataset video is unreadable")
    return {
        "schema": DATASET_SCHEMA,
        "status": "verified",
        "checks": ["16 named channels", "action alignment", "video decoding"],
        "frames": len(actions),
        "episodes": dataset.num_episodes,
        "joint_unit": "degree",
        "state_semantics": manifest["state_semantics"],
        "calibration_id": manifest["calibration_id"],
    }


def preflight(
    config,
    plan,
    calibration,
    mapping_path,
    robot_id,
    calibration_dir,
    limits,
    *,
    speed_deg_s,
    gripper_speed_s,
    speed_factor=1.0,
):
    """Offline calibrated-range, slew and geometry report using the real follower convention."""
    import yaml

    from .gripper_calibration import _curve, _interpolate
    from .hardware_dataset import (
        PHYSICALLY_VERIFIED,
        load_mapping,
        map_joints,
        motor_pose_limit_violations,
        validate_mapping_for_robot,
    )
    from .real import arm_and_gripper_follower

    if (
        plan["calibration_id"] != calibration["calibration_id"]
        or plan.get("model_provenance") != calibration.get("model_provenance")
        or plan.get("evidence") != "real"
        or calibration.get("evidence") != "real"
        or _blocking_reasons(plan, config)
    ):
        raise ValueError("Physical preflight requires a passing plan and its validated real calibration")
    if (
        not np.isfinite([speed_deg_s, gripper_speed_s, speed_factor]).all()
        or min(speed_deg_s, gripper_speed_s) <= 0
        or not 0.1 <= speed_factor <= 1.0
    ):
        raise ValueError("Preflight speed limits must be finite and positive")
    if not plan["obstacles"]:
        raise ValueError("Add the measured static workcell to the plan before physical preflight")
    replay_check = replay(config, plan)
    if not replay_check["success"] or replay_check["collision_frames"]:
        raise ValueError("The saved joint trajectory did not reproduce a contact-free modeled FK")
    replay_limits = yaml.safe_load(Path(limits).read_text())
    document = load_mapping(mapping_path)["document"]
    robot = arm_and_gripper_follower(
        "/dev/not-used-left", "/dev/not-used-right", robot_id, 0.5, calibration_dir
    )
    identity = validate_mapping_for_robot(document, robot, model_sha256=plan["robot"]["mjcf_sha256"])
    if (
        identity["verification_status"] != PHYSICALLY_VERIFIED
        or replay_limits["calibration_sha256"] != identity["calibration_sha256"]
    ):
        raise ValueError("Require physically verified arm mapping and matching gripper measurement file")
    curves = {}
    for side in SIDES:
        row = replay_limits["sides"][side]
        if not row["measurement_basis"]:
            raise ValueError("Describe the independent native gripper measurement")
        curve = _curve(row["cad_deg_to_follower_percent"])
        safe = np.asarray(row["safe_percent"], dtype=float)
        if safe.shape != (2,) or not 0 <= safe[0] < safe[1] <= 100:
            raise ValueError("Invalid measured safe gripper window")
        for value in curve[:, 1]:
            if not safe[0] <= value <= safe[1]:
                raise ValueError("Gripper curve exceeds measured safe follower window")
        curves[side] = curve
    native, issues = [], []
    for index, frame in enumerate(plan["frames"]):
        mapped = {s: map_joints(document, s, frame["arms"][s]["joint_deg"][:7]) for s in SIDES}
        issues.extend(motor_pose_limit_violations(mapped, document, robot, pose_label=f"frame {index}"))
        native.append(
            {s: [*mapped[s], _interpolate(curves[s], frame["arms"][s]["joint_deg"][7])] for s in SIDES}
        )
    for side in SIDES:
        speed = (
            np.abs(np.diff(np.asarray([row[side] for row in native]), axis=0)) * plan["fps"] * speed_factor
        )
        if speed[:, :7].max() > speed_deg_s or speed[:, 7].max() > gripper_speed_s:
            issues.append({"side": side, "reason": "measured speed limit exceeded"})
    sim = FullMujocoSimulation(
        {**config["robot"], "fixed_gripper_tcp": True}, gui=False, obstacles=plan["obstacles"]
    )
    try:
        # Also check configurations between dataset samples at <=0.5° spacing.
        for i, pair in enumerate(zip(plan["frames"], plan["frames"][1:], strict=False)):
            a, b = ({side: np.asarray(row["arms"][side]["joint_deg"]) for side in SIDES} for row in pair)
            if hit := swept_contact(sim, a, b):
                issues.append({"frame": i, "reason": "interpolated modeled contact", **hit})
    finally:
        sim.close()
    return {
        "status": "failed" if issues else "offline_checks_passed",
        "issues": issues,
        "plan_sha256": bundle.signature(plan),
        "calibration_id": calibration["calibration_id"],
        "arm_unit": "degree",
        "gripper_unit": "calibrated percent",
        "hardware_execution_authorized": False,
        "limits": ["Live start pose", "force limits and grasp/object contact", "operator authorization"],
        "native_commands": native if not issues else None,
    }
