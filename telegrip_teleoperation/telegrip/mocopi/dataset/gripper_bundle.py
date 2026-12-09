"""Calibration recipes, measured evidence and session provenance."""

import hashlib
import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from ..full_mujoco import full_model_path
from ..geometry import inverse, validate_pose
from .gripper_calibration import (
    BONES,
    SCHEMA,
    SIDES,
    errors,
    fit_orientation,
    fit_pivot,
    fit_registration,
    interpolate_pose,
    interval,
    map_gripper,
    transforms,
)
from .session import Session, accessory_stream, camera_streams, nearest_index

TCP_FRAME = "scorpion_link7_jaw_axis_at_cad_zero_v1"


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def signature(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def write_new_json(path, data):
    serialized = json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as file:
        file.write(serialized + "\n")


def model_identity(config):
    mjcf = Path(full_model_path(config["robot"])).resolve()
    urdf = mjcf.parent.parent / "urdf" / "scorpion.urdf"
    if not urdf.is_file():
        raise ValueError("Fixed-TCP calibration requires the paired Full CAD URDF alongside the model")
    return {"mjcf_sha256": digest(mjcf), "urdf_sha256": digest(urdf), "tcp_frame": TCP_FRAME}


def world_context(session):
    result = {
        "reference_id": session.meta["mocopi"].get("reference_id"),
        "source": session.meta["head_pose_source"],
        "head_calibration_sha256": session.meta.get("head_calibration_sha256"),
        "tracking_mode": session.meta["mocopi"]["mode_declared"],
    }
    if not result["reference_id"]:
        raise ValueError("Record an explicit Mocopi world epoch (--reference-id)")
    return result


def check_sequence(rows):
    epochs = {row.get("stream_epoch") for row in rows if row.get("stream_epoch") is not None}
    if len(epochs) > 1:
        raise ValueError("Mocopi skeleton changed during the recording. Repeat the world registration.")
    ids = [row.get("frame_id", -1) for row in rows]
    ids = [index for index in ids if index >= 0]
    if np.any(np.diff(ids) <= 0):
        raise ValueError("Mocopi frame sequence reset; renew the reference and repeat registration")


def world_bones_at(session, stamp, gap, bone_ids, *, mocopi_gap_s=None):
    a, b, alpha = interval(session.motion_times, stamp, gap if mocopi_gap_s is None else mocopi_gap_s)
    bones = {
        bone: interpolate_pose(session.motion[a]["bones"][bone], session.motion[b]["bones"][bone], alpha)
        for bone in bone_ids
    }
    if session.slam is not None:
        i, j, beta = interval(session.slam_times, stamp, gap)
        if not (session.slam[i]["valid"] and session.slam[j]["valid"]):
            raise ValueError("SLAM tracking is invalid at the synchronized timestamp")
        camera = interpolate_pose(session.slam[i]["camera_pose"], session.slam[j]["camera_pose"], beta)
        head = interpolate_pose(session.motion[a]["bones"]["10"], session.motion[b]["bones"]["10"], alpha)
        transform = session.calibration.head(camera) @ inverse(head)
        bones = {bone: validate_pose(transform @ value) for bone, value in bones.items()}
    return bones, [a, b, alpha]


def check_pose_step(previous, current, limits):
    if previous is None:
        return
    for bone, right in current.items():
        left = previous[bone]
        distance = np.linalg.norm(left[:3, 3] - right[:3, 3])
        angle = Rotation.from_matrix(left[:3, :3].T @ right[:3, :3]).magnitude()
        if distance > limits["max_hand_step_m"] or angle > limits["max_hand_step_rad"]:
            raise ValueError(f"Discontinuous source pose for bone {bone}; check reset, lag or tracking")


def _pivot_record(path, side, epoch, evidence, config, *, window=None):
    session = Session(path)
    if world_context(session) != epoch or session.meta["source"] != evidence:
        raise ValueError("Pivot recording world/source does not match the recipe")
    check_sequence(session.motion)
    stamps = session.motion_times
    if window is not None:
        start, end = window
        if not np.isfinite([start, end]).all() or not stamps[0] <= start < end <= stamps[-1]:
            raise ValueError("Pivot crop must be within the raw motion timestamp range")
        stamps = stamps[(stamps >= start) & (stamps <= end)]
    result, previous, missing, used = [], None, 0, []
    for stamp in stamps:
        try:
            bones, _ = world_bones_at(session, stamp, config["tracking"]["max_pair_dt_s"], [BONES[side]])
        except ValueError:
            missing += 1
            continue
        check_pose_step(previous, bones, config["tracking"])
        result.append(bones[BONES[side]])
        used.append(float(stamp))
        previous = bones
    if missing > 0.2 * len(stamps):
        raise ValueError("Too many unsynchronized pivot frames")
    return result, {
        "sha256": digest(session.root / "mocopi.jsonl"),
        "skipped": missing,
        **({"timestamps_s": used} if window is not None else {}),
    }


def _sample_poses(recipe_rows):
    return (transforms([row[key] for row in recipe_rows], 2) for key in ("source_pose", "world_tcp_pose"))


def _validate_angle(mapping):
    for key in ("human_calibration_sha256", "measurement_basis"):
        if not isinstance(mapping[key], str) or not mapping[key].strip():
            raise ValueError(f"Missing gripper measurement provenance: {key}")
    for row in mapping["human_count_to_angle_deg"]:
        map_gripper(mapping, row[0])
    validation = np.asarray(mapping["validation"], dtype=float)
    if (
        validation.ndim != 2
        or validation.shape[0] < 2
        or validation.shape[1] != 3
        or not np.isfinite(validation).all()
    ):
        raise ValueError("Provide independent angle checks as [raw count, physical angle, robot CAD angle]")
    if len(set(validation[:, 0])) < 2:
        raise ValueError("Use distinct gripper openings for validation")
    fits = np.asarray([map_gripper(mapping, count) for count in validation[:, 0]])
    threshold = float(mapping["validation_max_deg"])
    check = np.abs(fits - validation[:, 1:])
    if not np.isfinite(threshold) or threshold <= 0 or check.max() > threshold:
        raise ValueError("Gripper opening mapping failed independent checks")
    return {
        "human_angle_deg": errors(check[:, 0]),
        "robot_joint_deg": errors(check[:, 1]),
        "threshold_deg": threshold,
    }


def build_calibration(config, recipe_path, output, *, report_dir=None):
    recipe_path = Path(recipe_path).resolve()
    recipe = yaml.safe_load(recipe_path.read_text())
    if recipe.get("method") == "with_camera_table":
        from .table_calibration import calibrate

        return calibrate(config, recipe, recipe_path, output, report_dir=report_dir)
    if report_dir is not None:
        raise ValueError("--report-dir is available for the With Camera table calibration")
    epoch = recipe["world"]
    evidence = recipe["evidence"]
    if evidence not in ("real", "fake") or not epoch.get("reference_id"):
        raise ValueError("A recipe must declare its world epoch and real/fake evidence")
    if not recipe["sides"] or not set(recipe["sides"]) <= set(SIDES):
        raise ValueError("Provide calibration evidence for the active left and/or right side")
    sides = {}
    for side, data in recipe["sides"].items():
        for key in ("sensor_id", "mount_id", "fixture_tcp_evidence"):
            if not isinstance(data[key], str) or not data[key].strip():
                raise ValueError(f"{side}: missing {key}")
        pivot = data["pivot"]
        fit, fit_info = _pivot_record(
            recipe_path.parent / pivot["fit_session"], side, epoch, evidence, config
        )
        check, check_info = _pivot_record(
            recipe_path.parent / pivot["validation_session"], side, epoch, evidence, config
        )
        if fit_info["sha256"] == check_info["sha256"]:
            raise ValueError("Use separate calibration and validation pivot recordings")
        result = fit_pivot(fit, check, cad_offset=pivot.get("cad_offset_m"), **pivot.get("thresholds", {}))
        orientation = data["orientation"]
        known = (*_sample_poses(orientation["fit"]), *_sample_poses(orientation["validation"]))
        if set(map(signature, orientation["fit"])) & set(map(signature, orientation["validation"])):
            raise ValueError("Duplicate orientation fit and validation evidence")
        rotation, metrics = fit_orientation(*known, max_error_deg=orientation["max_error_deg"])
        fixture_point = np.asarray(data["tcp_to_fixture_point_m"], dtype=float)
        if fixture_point.shape != (3,) or not np.isfinite(fixture_point).all():
            raise ValueError("Specify the fixture's fixed point in TCP coordinates, in metres")
        source_tcp = np.eye(4)
        source_tcp[:3, :3] = rotation
        source_tcp[:3, 3] = result["offset_m"] - rotation @ fixture_point
        sides[side] = {
            "sensor_id": data["sensor_id"],
            "mount_id": data["mount_id"],
            "fixture_tcp_evidence": data["fixture_tcp_evidence"],
            "tcp_to_fixture_point_m": fixture_point.tolist(),
            "source_frame": f"estimated_mocopi_wrist_bone_{BONES[side]}",
            "source_from_tcp": source_tcp.tolist(),
            "pivot": {**result, "captures": [fit_info, check_info]},
            "orientation": metrics,
            "gripper": data["gripper"],
            "angle_validation": _validate_angle(data["gripper"]),
        }

    def points(rows):
        source, robot = [], []
        for row in rows:
            matrix = transforms([row["source_pose"]], 1)[0]
            source.append((matrix @ sides[row["side"]]["source_from_tcp"])[:3, 3])
            robot.append(row["robot_point_m"])
        return source, robot

    registration = recipe["registration"]
    robot_world, metrics = fit_registration(
        *points(registration["fit"]),
        *points(registration["validation"]),
        max_error_m=registration["max_error_m"],
    )
    document = {
        "schema": SCHEMA,
        "status": "validated",
        "created_at": datetime.now(UTC).isoformat(),
        "evidence": evidence,
        "world": epoch,
        "robot": model_identity(config),
        "robot_from_world": robot_world.tolist(),
        "registration": metrics,
        "sides": sides,
        "recipe_sha256": digest(recipe_path),
    }
    document["calibration_id"] = signature(document)
    write_new_json(output, document)
    return document


def load_calibration(path, config):
    value = json.loads(Path(path).read_text(encoding="utf-8"))
    expected = value.pop("calibration_id", None)
    if (
        value.get("schema") != SCHEMA
        or value.get("status") != "validated"
        or expected != signature(value)
        or value.get("robot") != model_identity(config)
        or not value.get("sides")
        or not set(value["sides"]) <= set(SIDES)
    ):
        raise ValueError("Unvalidated or mismatched HumanGripper calibration")
    validate_pose(value["robot_from_world"])
    for profile in value["sides"].values():
        validate_pose(profile["source_from_tcp"])
        gripper = profile["gripper"]
        if "working_closed_count" in gripper:
            map_gripper(gripper, gripper["working_closed_count"])
    if value.get("method") == "with_camera_table":
        from .table_calibration import validate_provenance

        validate_provenance(config, value)
    value["calibration_id"] = expected
    return value


def calibrate_gripper_closure(config, calibration_path, raw, closed_at_s, output):
    """Record encoder counts at camera frames where the operator confirmed closed jaws."""
    calibration = load_calibration(calibration_path, config)
    session = Session(raw)
    if not closed_at_s or not closed_at_s.keys() <= calibration["sides"].keys():
        raise ValueError("Choose a closed-jaw camera frame for each side being corrected")
    if world_context(session) != calibration["world"] or session.meta["source"] != calibration["evidence"]:
        raise ValueError("The closure footage and calibration must use the same World and evidence")
    cameras = camera_streams(session)
    maximum_gap = config["tracking"]["max_pair_dt_s"]
    samples = {}
    for side, stamp in closed_at_s.items():
        name = f"gripper_{side}"
        role = f"wrist_{side}"
        profile = calibration["sides"][side]
        mapping = profile["gripper"]
        meta = session.meta.get("accessories", {}).get(name, {})
        if (
            any(meta.get(key) != profile[key] for key in ("sensor_id", "mount_id"))
            or meta.get("calibration_sha256") != mapping["human_calibration_sha256"]
        ):
            raise ValueError(f"{side} gripper or motor calibration does not match the closure footage")
        if role not in cameras or not np.isfinite(stamp):
            raise ValueError(f"Select a recorded {side} wrist camera timestamp")
        images, times = cameras[role]
        frame = nearest_index(times, stamp)
        image = (session.root / images[frame]["file"]).resolve()
        if not image.is_relative_to(session.root) or not image.is_file():
            raise ValueError(f"Missing or invalid {side} wrist image")
        rows, counts_at = accessory_stream(session, name)
        encoder = nearest_index(counts_at, times[frame])
        if max(abs(times[frame] - stamp), abs(counts_at[encoder] - times[frame])) > maximum_gap:
            raise ValueError(f"No synchronized {side} wrist image and encoder sample at that time")
        count = rows[encoder]["count"]
        if type(count) is not int:
            raise ValueError(f"The {side} closure sample must be a raw encoder count")
        mapping["working_closed_count"] = count
        map_gripper(mapping, count)
        samples[side] = {
            "count": count,
            "encoder_time_s": float(counts_at[encoder]),
            "image_time_s": float(times[frame]),
            "image": images[frame]["file"],
            "image_sha256": digest(image),
            "stream_sha256": digest(session.root / meta["file"]),
        }
    previous = calibration.pop("calibration_id")
    calibration["created_at"] = datetime.now(UTC).isoformat()
    calibration["gripper_closure"] = {
        "source_calibration_id": previous,
        "raw_mocopi_sha256": digest(session.root / "mocopi.jsonl"),
        "samples": samples,
    }
    calibration["calibration_id"] = signature(calibration)
    write_new_json(output, calibration)
    return calibration


def neutral_anchor(bundle, bones):
    """Build per-side body-aligned neutral-pose anchors from the current Mocopi frame.

    Returns ``None`` for non-neutral calibrations (e.g. desk 5-point or fixture),
    leaving their fixed ``robot_from_world`` registration untouched.
    """
    registration = bundle.get("registration") or {}
    if registration.get("mode") != "neutral_pose":
        return None
    if "12" not in bones or "16" not in bones:
        return None
    if not all(BONES[side] in bones for side in bundle["sides"]):
        return None

    from .table_calibration import NEUTRAL_POSE_ROTATIONS, NEUTRAL_TCP_BASE_M, _neutral_world_rotation

    pose_preset = registration.get("pose_preset", "forward_cam_up")
    target_rot = NEUTRAL_POSE_ROTATIONS.get(pose_preset, np.eye(3, dtype=float))
    r_bw = _neutral_world_rotation(bones)
    anchors = {}
    for side, profile in bundle["sides"].items():
        w0 = np.asarray(bones[BONES[side]], dtype=float)
        r_wt = w0[:3, :3].T @ r_bw.T @ target_rot
        pivot = profile.get("pivot") or {}
        if "wrist_to_tcp_in_tcp_m" in pivot:
            t_wt = r_wt @ np.asarray(pivot["wrist_to_tcp_in_tcp_m"], dtype=float)
        elif "offset_m" in pivot and "tcp_to_contact_m" in profile:
            t_wt = np.asarray(pivot["offset_m"], dtype=float) - r_wt @ np.asarray(
                profile["tcp_to_contact_m"], dtype=float
            )
        else:
            t_wt = np.asarray(profile["source_from_tcp"], dtype=float)[:3, 3]
        tf = np.eye(4, dtype=float)
        tf[:3, :3] = r_wt
        tf[:3, 3] = t_wt
        tcp_world0 = (w0 @ tf)[:3, 3]
        rw = np.eye(4, dtype=float)
        rw[:3, :3] = r_bw
        if not bundle.get("diagnostic_zero_offset"):
            rw[:3, 3] = NEUTRAL_TCP_BASE_M[side] - r_bw @ tcp_world0
        anchors[side] = (rw, tf)
    return anchors


def absolute_targets(bones, bundle, *, anchor=None):
    if anchor is not None:
        return {
            side: validate_pose(anchor[side][0] @ bones[BONES[side]] @ anchor[side][1])
            for side in bundle["sides"]
        }
    return {
        side: validate_pose(
            bundle["robot_from_world"] @ bones[BONES[side]] @ bundle["sides"][side]["source_from_tcp"]
        )
        for side in bundle["sides"]
    }
