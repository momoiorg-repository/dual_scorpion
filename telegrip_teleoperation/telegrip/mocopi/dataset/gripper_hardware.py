"""Explicit operator-gated synchronized replay with bounded STS gripper commands."""

import json
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

from ..full_mujoco import FullMujocoSimulation
from . import gripper_bundle as bundle, gripper_pipeline as pipeline
from .contact_ik import SIDES, swept_contact
from .gripper_calibration import _curve, _interpolate
from .hardware_dataset import (
    JOINTS as ARM_JOINTS,
    _connect_checked_buses,
    load_mapping,
    motor_pose_limit_violations,
    unmap_joints,
    validate_mapping_for_robot,
)
from .real import arm_and_gripper_follower

MOTORS = (*ARM_JOINTS, "gripper")


def dataset_trajectory(dataset_root, plan):
    """Use the plan start and the Dataset Action stream at 1/fps, 2/fps, ..."""
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    root = Path(dataset_root)
    path = root / "meta/human_gripper_dataset.json"
    manifest = json.loads(path.read_text())
    signature = bundle.signature(plan)
    candidates = manifest.get("episodes")
    if candidates is not None:
        matches = [item for item in candidates if item.get("full_plan_sha256") == signature]
        if len(matches) != 1:
            raise ValueError("Select the saved Plan for exactly one Dataset episode")
        meta = matches[0]
        episode_index = meta.get("episode_index")
        if type(episode_index) is not int or episode_index < 0:
            raise ValueError("Dataset Plan has an invalid episode index")
    else:
        meta, episode_index = manifest, 0
    if (
        meta.get("schema") != pipeline.DATASET_SCHEMA
        or meta.get("full_plan_sha256") != signature
        or meta.get("calibration_id") != plan["calibration_id"]
        or meta.get("robot") != plan["robot"]
        or meta.get("model_provenance") != plan.get("model_provenance")
        or meta.get("capture_source") != plan.get("evidence")
    ):
        raise ValueError("Dataset provenance differs from the reviewed trajectory")
    dataset = LeRobotDataset(manifest["repo_id"], root=root, video_backend="pyav")
    expected = np.asarray(
        [
            np.concatenate([frame["arms"][side]["joint_deg"] for side in pipeline.ROBOT_ORDER])
            for frame in plan["frames"]
        ],
        dtype=np.float32,
    )
    for name in ("action", "observation.state"):
        feature = dataset.features[name]
        if tuple(feature["shape"]) != (16,) or feature["names"] != pipeline.JOINTS:
            raise ValueError("Expected the 16 named CAD-degree channels")
    records = dataset.hf_dataset
    episode = np.asarray(records["episode_index"])
    if candidates is None and np.any(episode != 0):
        raise ValueError("Non-indexed HumanGripper metadata requires a single episode")
    selection = episode == episode_index
    actions = np.asarray(records["action"], dtype=np.float32)[selection]
    states = np.asarray(records["observation.state"], dtype=np.float32)[selection]
    timestamp = np.asarray(records["timestamp"], dtype=float)[selection]
    times = np.arange(len(expected), dtype=float) / plan["fps"]
    if (
        dataset.fps != plan["fps"]
        or timestamp.shape != times[:-1].shape
        or not np.allclose(timestamp, times[:-1], atol=2e-5, rtol=0)
        or not np.array_equal(actions, expected[1:])
        or not np.array_equal(states, expected[:-1])
    ):
        raise ValueError(
            "Dataset Action, initial state, episode or timestamp alignment differs from the plan"
        )
    trajectory = np.vstack((expected[0], actions))
    return (
        times,
        trajectory,
        {
            "metadata_sha256": bundle.digest(path),
            "joint_trajectory_sha256": bundle.signature(trajectory.tolist()),
            "rows": len(actions),
            **({"episode_index": episode_index} if candidates is not None else {}),
            "first_action_time_s": float(times[1]),
            "last_action_time_s": float(times[-1]),
        },
    )


def safety_profile(path):
    doc = yaml.safe_load(Path(path).read_text())
    if not doc.get("physical_measurement_basis"):
        raise ValueError("Document site-measured force limits, their safe window and stop procedure")
    limits = {
        "max_start_arm_error_deg": (0, 10),
        "max_start_gripper_error_percent": (0, 10),
        "max_tracking_arm_error_deg": (0, 10),
        "max_tracking_gripper_error_percent": (0, 15),
        "max_bus_skew_s": (0, 0.035),
        "max_transaction_s": (0, 0.1),
    }
    for key, (lower, upper) in limits.items():
        val = doc[key]
        if not np.isfinite(val) or not lower < val <= upper:
            raise ValueError(f"Invalid {key}")
    for side in SIDES:
        row = doc["sides"][side]
        for key, cap in (("torque_limit_raw", 500), ("max_load_raw", 500), ("max_current_raw", 250)):
            if type(row[key]) is not int or not 0 < row[key] <= cap:
                raise ValueError(f"Invalid measured {side} {key}")
        c = _curve(row["cad_deg_to_follower_percent"])
        if not np.all(np.diff(c[:, 1]) > 0) and not np.all(np.diff(c[:, 1]) < 0):
            raise ValueError("Gripper CAD degree/percent mapping must be strictly monotonic")
        if type(row["closing_increases_percent"]) is not bool:
            raise ValueError("Measure and declare the native closing direction for each side")
        cad_closed = float(row["cad_closed_deg"])
        closed = _interpolate(c, cad_closed)
        if not isinstance(row["measurement_basis"], str) or not row["measurement_basis"].strip():
            raise ValueError("Describe how the physical gripper angles and load limits were measured")
        safe = np.asarray(row["safe_percent"], dtype=float)
        if safe.shape != (2,) or not np.isfinite(safe).all():
            raise ValueError("Invalid gripper safe window")
        endpoint = c[:, 1].max() if row["closing_increases_percent"] else c[:, 1].min()
        if abs(closed - endpoint) > 1e-6 or not safe[0] < safe[1] or not safe[0] <= closed <= safe[1]:
            raise ValueError("Declared closed safety stop does not match the measured gripper endpoint")
    return doc


def _native_sweep(sim, document, profile, initial, target):
    """Check actual native interpolation, splitting at gripper curve knots."""
    first, last = ({s: np.asarray(row[s], dtype=float) for s in SIDES} for row in (initial, target))
    curves = {s: _curve(profile["sides"][s]["cad_deg_to_follower_percent"])[:, ::-1] for s in SIDES}
    fractions = {0.0, 1.0}
    for side, curve in curves.items():
        curves[side] = curve[np.argsort(curve[:, 0])]
        a, b = first[side][7], last[side][7]
        if a != b:
            fractions.update(float((k - a) / (b - a)) for k in curve[:, 0] if min(a, b) < k < max(a, b))
    previous = None
    for fraction in sorted(fractions):
        row = {s: first[s] + (last[s] - first[s]) * fraction for s in SIDES}
        cad = {
            s: np.r_[unmap_joints(document, s, row[s][:7]), _interpolate(curves[s], row[s][7])] for s in SIDES
        }
        if previous is not None and (hit := swept_contact(sim, previous, cad)):
            return hit
        previous = cad
    return None


def prepare(
    config,
    plan,
    calibration,
    dataset,
    mapping,
    robot_id,
    calibration_dir,
    limits,
    *,
    speed_deg_s,
    gripper_speed_s,
    cube_report=None,
    speed_factor=1.0,
    rigidity_report=None,
):
    if not (0 < speed_deg_s <= 15 and 0 < gripper_speed_s <= 30):
        raise ValueError("Use an arm speed up to 15 deg/s and gripper speed up to 30 percent/s")
    times, _, evidence = dataset_trajectory(dataset, plan)
    profile = safety_profile(limits)
    table_method = calibration.get("method") == "with_camera_table"
    rigidity_sha = None
    acceleration_limit = profile.get("max_arm_acceleration_deg_s2")
    if table_method:
        for side, calibrated in calibration.get("sides", {}).items():
            if side not in plan.get("active_sides", SIDES):
                continue
            source = calibrated["gripper"]
            if (
                source.get("angle_source") == "nominal_cad"
                and abs(source["angle_to_robot_joint_deg"][0][1] - profile["sides"][side]["cad_closed_deg"])
                > 0.75
            ):
                raise ValueError(
                    f"{side}: saved CAD closure disagrees with the measured follower safety profile"
                )
        if not rigidity_report:
            raise ValueError("With Camera table preflight requires an independent --rigidity-report")
        rigid = json.loads(Path(rigidity_report).read_text())
        if (
            rigid.get("calibration_id") != calibration["calibration_id"]
            or rigid.get("evidence") != "real"
            or not rigid.get("passes")
        ):
            raise ValueError(
                "Independent physical table rigidity validation did not pass for this calibration"
            )
        for side in plan.get("active_sides", SIDES):
            rows = [row for row in rigid.get("conditions", {}).values() if row.get("side") == side]
            if len(rows) < 2 or any(
                not row.get("passes")
                or (row.get("independent_robot_point_error_m") or {}).get("samples", 0) < 3
                for row in rows
            ):
                raise ValueError(f"{side}: independently measure three Base contact points per condition")
        rigidity_sha = bundle.digest(rigidity_report)
        if acceleration_limit is None or not np.isfinite(acceleration_limit) or acceleration_limit <= 0:
            raise ValueError("Set a measured positive max_arm_acceleration_deg_s2 in the follower limits")
    report = pipeline.preflight(
        config,
        plan,
        calibration,
        mapping,
        robot_id,
        calibration_dir,
        limits,
        speed_deg_s=speed_deg_s,
        gripper_speed_s=gripper_speed_s,
        speed_factor=speed_factor,
    )
    acceleration = {}
    if acceleration_limit is not None and report["native_commands"] is not None:
        if not np.isfinite(acceleration_limit) or acceleration_limit <= 0:
            raise ValueError("Arm acceleration limit must be positive and finite")
        for side in SIDES:
            angles = np.asarray([row[side][:7] for row in report["native_commands"]])
            velocity = np.diff(angles, axis=0) * plan["fps"] * speed_factor
            changes = np.diff(velocity, axis=0, prepend=np.zeros((1, 7)), append=np.zeros((1, 7)))
            acceleration[side] = float(np.abs(changes).max() * plan["fps"] * speed_factor)
            if acceleration[side] > acceleration_limit:
                report["issues"].append({"side": side, "reason": "measured arm acceleration limit exceeded"})
        if report["issues"]:
            report["status"] = "failed"
            report["native_commands"] = None
    if report["native_commands"] is not None:
        document = load_mapping(mapping)["document"]
        sim = FullMujocoSimulation(
            {**config["robot"], "fixed_gripper_tcp": True}, gui=False, obstacles=plan["obstacles"]
        )
        try:
            native = report["native_commands"]
            for i, (first, last) in enumerate(zip(native, native[1:], strict=False)):
                if hit := _native_sweep(sim, document, profile, first, last):
                    report["issues"].append({"frame": i, "reason": "native interpolation contact", **hit})
        finally:
            sim.close()
        if report["issues"]:
            report["status"] = "failed"
            report["native_commands"] = None
    cube_sha = None
    if cube_report:
        dat = json.loads(Path(cube_report).read_text())
        if dat.get("plan_sha256") != report["plan_sha256"] or dat.get("mode") != "dynamic_mujoco_only":
            raise ValueError("Cube simulation belongs to a different trajectory")
        if dat.get("place_success") is not True:
            report["issues"].append({"reason": "Cube simulation did not pass"})
            report["status"] = "failed"
            report["native_commands"] = None
        cube_sha = bundle.digest(Path(cube_report))
    report.update(
        {
            "dataset": evidence,
            "mapping_sha256": bundle.digest(Path(mapping)),
            "limits_sha256": bundle.digest(Path(limits)),
            "robot_id": robot_id,
            "cube_report_sha256": cube_sha,
            "rigidity_report_sha256": rigidity_sha,
            "max_native_arm_acceleration_deg_s2": acceleration,
            "speed_deg_s": speed_deg_s,
            "speed_factor": speed_factor,
            "gripper_speed_percent_s": gripper_speed_s,
            "action_times_s": times.tolist(),
            "force_validation_basis": profile["physical_measurement_basis"],
        }
    )
    return report


def _bus_check(bus, profile):
    torque = bus.read("Torque_Limit", "gripper", normalize=False)
    load = bus.read("Present_Load", "gripper", normalize=False)
    current = bus.read("Present_Current", "gripper", normalize=False)
    if not np.isfinite([torque, load, current]).all() or not 0 < torque <= profile["torque_limit_raw"]:
        raise RuntimeError("Missing or unbounded gripper torque limit")
    if abs(load) > profile["max_load_raw"] or abs(current) > profile["max_current_raw"]:
        raise RuntimeError("Gripper load or current exceeded the measured threshold")


def _require_running(cancelled):
    if cancelled is not None and cancelled():
        raise RuntimeError("Replay stopped by operator")


def _read_native(bus, profile, *, force=True):
    values = bus.sync_read("Present_Position", list(MOTORS))
    if set(values) != set(MOTORS):
        raise RuntimeError("Incomplete feedback")
    vec = np.asarray([values[k] for k in MOTORS], dtype=float)
    if not np.isfinite(vec).all():
        raise RuntimeError("Invalid feedback")
    if force:
        _bus_check(bus, profile)
    return vec


def _recover(buses, last, profile, active):
    """On a partial write, hold nearby arms and release the gripper torque best-effort."""
    result = {}
    for side in active:
        bus = buses[side]
        try:
            bus.write("Torque_Enable", "gripper", 0, normalize=False)
        except Exception as exc:
            result[f"{side}_gripper"] = str(exc)
        try:
            read = _read_native(bus, profile["sides"][side], force=False)
            if np.max(np.abs(read[:7] - last[side][:7])) > profile["max_tracking_arm_error_deg"]:
                raise RuntimeError("Arm outside recovery window")
            bus.sync_write("Goal_Position", {j: float(read[i]) for i, j in enumerate(ARM_JOINTS)})
        except Exception as exc:
            result[f"{side}_arm"] = str(exc)
    return result


def stream(
    robot,
    native,
    times,
    profile,
    active,
    *,
    arm_speed,
    grip_speed,
    speed_factor,
    control_hz,
    check_transition,
    clock=time.monotonic,
    wait=time.sleep,
    cancelled=None,
):
    """Stream prepared targets. A single missed transaction aborts rather than skipping frames."""
    if not np.isfinite(speed_factor) or not 0.1 <= speed_factor <= 1 or not 10 <= control_hz <= 60:
        raise ValueError("Use a speed factor of 0.1..1 and control rate of 10..60 Hz")
    buses = {s: getattr(robot, s + "_bus") for s in SIDES}
    native = [{s: np.asarray(row[s], dtype=float) for s in SIDES} for row in native]
    active = set(active)
    last = None
    armed = False
    max_skew = 0.0
    commands = 0
    history = []
    disconnect_errors = {}
    last_stamp = {}
    with ThreadPoolExecutor(max_workers=2) as pool:
        try:
            _require_running(cancelled)
            identity = {}
            _connect_checked_buses(robot, identity)
            live = {s: _read_native(buses[s], profile["sides"][s], force=False) for s in SIDES}
            for side in SIDES:
                bus = buses[side]
                if not bus.is_calibrated:
                    raise RuntimeError(f"{side} gripper or arm calibration registers differ")
                for register, wanted in (("Operating_Mode", 0), ("Torque_Enable", 1)):
                    if bus.sync_read(register, list(MOTORS), normalize=False) != dict.fromkeys(
                        MOTORS, wanted
                    ):
                        raise RuntimeError(f"{side} must already hold in position mode")
                expected = bus.sync_read("Present_Position", list(MOTORS), normalize=False)
                written = bus.sync_read("Goal_Position", list(MOTORS), normalize=False)
                if (
                    set(expected) != set(MOTORS)
                    or set(written) != set(MOTORS)
                    or any(abs(written[k] - expected[k]) > 2 for k in MOTORS)
                ):
                    raise RuntimeError(f"{side} live starting hold differs from current encoder position")
                delta = np.abs(live[side] - native[0][side])
                if side not in active and (delta[:7].max() > 0.25 or delta[7] > 0.75):
                    raise RuntimeError(f"{side} inactive arm must already be at its verified parked pose")
                if (
                    delta[:7].max() > profile["max_start_arm_error_deg"]
                    or delta[7] > profile["max_start_gripper_error_percent"]
                ):
                    raise RuntimeError(f"{side} is outside the approved initial transition window")
                if (
                    not profile["sides"][side]["safe_percent"][0]
                    <= live[side][7]
                    <= profile["sides"][side]["safe_percent"][1]
                ):
                    raise RuntimeError(f"{side} gripper is outside its measured safe start interval")
            check_transition(live, native[0])
            _require_running(cancelled)
            last = live
            armed = True
            for side in active:
                _require_running(cancelled)
                row = profile["sides"][side]
                bus = buses[side]
                bus.write("Torque_Limit", "gripper", row["torque_limit_raw"], normalize=False)
                _bus_check(bus, row)

            def exchange(side, goal, previous):
                bus, row = buses[side], profile["sides"][side]
                started = clock()
                actual = _read_native(bus, row, force=side in active)
                diff = np.abs(actual - previous)
                closing = (goal[7] - actual[7]) * (1 if row["closing_increases_percent"] else -1) > 0
                if (
                    diff[:7].max() > profile["max_tracking_arm_error_deg"]
                    or diff[7] > profile["max_tracking_gripper_error_percent"]
                    or (side not in active and (diff[:7].max() > 0.25 or diff[7] > 0.75))
                    or (closing and not row["safe_percent"][0] <= actual[7] <= row["safe_percent"][1])
                ):
                    raise RuntimeError(f"{side} tracking or gripper safety window exceeded")
                if clock() - started > profile["max_transaction_s"]:
                    raise RuntimeError(f"{side} feedback transaction timed out")
                return actual

            def write(side, goal):
                _require_running(cancelled)
                bus = buses[side]
                write_time = clock()
                if side in last_stamp:
                    step = np.abs(goal - last[side])
                    needed = max(step[:7].max() / arm_speed, step[7] / grip_speed)
                    if write_time - last_stamp[side] + 1e-6 < needed:
                        raise RuntimeError(f"{side} command timing would exceed measured slew")
                bus.sync_write("Goal_Position", dict(zip(MOTORS, map(float, goal), strict=True)))
                echoed = bus.sync_read("Goal_Position", list(MOTORS))
                if set(echoed) != set(MOTORS) or any(
                    not np.isfinite(echoed[name]) or abs(echoed[name] - goal[i]) > (0.75 if i == 7 else 0.25)
                    for i, name in enumerate(MOTORS)
                ):
                    raise RuntimeError(f"{side} motor command readback failed")
                return write_time

            def send(goal, deadline, source_time=None):
                nonlocal last, max_skew, commands
                wait(max(0, deadline - clock()))
                _require_running(cancelled)
                started = clock()
                if started - deadline > min(0.25 / control_hz, profile["max_transaction_s"]):
                    raise RuntimeError("Replay missed its timestamp deadline")
                feedback = {s: pool.submit(exchange, s, goal[s], last[s]) for s in SIDES}
                actual = {s: f.result().tolist() for s, f in feedback.items()}
                sides = sorted(active)
                stamped = [pool.submit(write, s, goal[s]) for s in sides]
                stamp = [future.result() for future in stamped]
                last_stamp.update(zip(sides, stamp, strict=True))
                skew = max(stamp) - min(stamp)
                max_skew = max(max_skew, skew)
                if skew > profile["max_bus_skew_s"] or clock() - started > profile["max_transaction_s"]:
                    raise RuntimeError("Motor transaction exceeded the synchronization limit")
                last = {s: goal[s] if s in active else last[s] for s in SIDES}
                commands += 1
                history.append(
                    {
                        "source_time_s": source_time,
                        "write_lag_s": {s: value - deadline for s, value in zip(sides, stamp, strict=True)},
                        "native_goal": {s: goal[s].tolist() for s in sides},
                        "native_feedback_before_write": actual,
                    }
                )

            duration = (
                max(
                    max(
                        np.abs(native[0][s][:7] - live[s][:7]).max() / arm_speed,
                        abs(native[0][s][7] - live[s][7]) / grip_speed,
                    )
                    for s in active
                )
                / speed_factor
            )
            count = max(1, int(np.ceil(duration * control_hz)))
            # Use a shared clock epoch for both arm buses, including the approach.
            epoch = clock()
            for i in range(1, count + 1):
                send(
                    {s: live[s] + (native[0][s] - live[s]) * i / count for s in SIDES},
                    epoch + i * max(duration / count, 1 / control_hz),
                )
            epoch = clock()
            # Subdivide within each action interval. Its final tick is exactly the recorded Action deadline.
            for index, (start, stop) in enumerate(zip(times, times[1:], strict=False)):
                duration = (stop - start) / speed_factor
                count = max(1, int(np.ceil(duration * control_hz - 1e-9)))
                for substep in range(1, count + 1):
                    alpha = substep / count
                    send(
                        {s: (1 - alpha) * native[index][s] + alpha * native[index + 1][s] for s in SIDES},
                        epoch + start / speed_factor + duration * alpha,
                        float(start + (stop - start) * alpha),
                    )
            for side in SIDES:
                exchange(side, last[side], last[side])
        except BaseException as exc:
            pool.shutdown(wait=True, cancel_futures=True)
            recovery = _recover(buses, last, profile, active) if armed else {}
            return {
                "status": "aborted",
                "reason": str(exc) or type(exc).__name__,
                "recovery_errors": recovery,
                "disconnect_errors": disconnect_errors,
                "commands_sent": commands,
                "commands": history,
                "max_bus_skew_s": max_skew,
            }
        finally:
            for side in SIDES:
                if buses[side].is_connected:
                    try:
                        buses[side].disconnect(disable_torque=False)
                    except Exception as exc:
                        disconnect_errors[side] = str(exc)
    return {
        "status": "aborted" if disconnect_errors else "completed",
        "disconnect_errors": disconnect_errors,
        "commands_sent": commands,
        "commands": history,
        "max_bus_skew_s": max_skew,
        "last_action_source_time_s": float(times[-1]),
        "object_success": "operator_measurement_required",
    }


def execute(
    config,
    plan,
    report,
    reviewed_path,
    mapping,
    limits,
    robot_id,
    calibration_dir,
    left_port,
    right_port,
    *,
    speed_factor,
    control_hz,
    cancelled=None,
):
    _require_running(cancelled)
    if (
        report != json.loads(Path(reviewed_path).read_text())
        or report["status"] != "offline_checks_passed"
        or speed_factor != report["speed_factor"]
    ):
        raise ValueError("The exact passing offline report must match current inputs")
    if len(plan.get("active_sides", SIDES)) == 1 and not report["cube_report_sha256"]:
        raise ValueError("Single-arm execution requires the passing simulated Cube trial for this plan")
    if (
        not plan.get("sync_quality", {}).get("passes")
        or report["limits_sha256"] != bundle.digest(Path(limits))
        or report["mapping_sha256"] != bundle.digest(Path(mapping))
    ):
        raise ValueError("Execution requires passing timestamp quality and unchanged mapping and limits")
    profile = safety_profile(limits)
    robot = arm_and_gripper_follower(left_port, right_port, robot_id, 0.5, calibration_dir)
    document = load_mapping(mapping)["document"]
    identity = validate_mapping_for_robot(document, robot, model_sha256=plan["robot"]["mjcf_sha256"])
    if identity["calibration_sha256"] != profile["calibration_sha256"]:
        raise ValueError("Follower calibration changed after preflight")
    sim = FullMujocoSimulation(
        {**config["robot"], "fixed_gripper_tcp": True}, gui=False, obstacles=plan["obstacles"]
    )
    try:

        def check_transition(start, first):
            if motor_pose_limit_violations(
                {s: start[s][:7] for s in SIDES}, document, robot, pose_label="live initial pose"
            ):
                raise RuntimeError("Live start is outside physically verified arm limits")
            if _native_sweep(sim, document, profile, start, first):
                raise RuntimeError("The measured live starting transition has modeled contact")

        return stream(
            robot,
            report["native_commands"],
            np.asarray(report["action_times_s"]),
            profile,
            plan.get("active_sides", SIDES),
            arm_speed=report["speed_deg_s"],
            grip_speed=report["gripper_speed_percent_s"],
            speed_factor=speed_factor,
            control_hz=control_hz,
            check_transition=check_transition,
            cancelled=cancelled,
        )
    finally:
        sim.close()
