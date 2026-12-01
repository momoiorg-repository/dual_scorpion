"""Table-edge HumanGripper calibration using measured Base points and CAD contact geometry."""

from datetime import UTC, datetime
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import gripper_bundle as bundle, with_camera_cad as cad
from .gripper_calibration import (
    BONES,
    SCHEMA,
    errors,
    fit_orientation,
    fit_pivot,
    fit_registration,
    map_gripper,
)
from .session import Session

METHOD = "with_camera_table"


def _xyz(values):
    array = np.asarray(values, dtype=float)
    if array.shape != (3,) or not np.isfinite(array).all():
        raise ValueError("Expected three measured coordinates in metres")
    return array


def table_axes(points):
    """Use a measured origin, inward arrow and positive along-edge arrow in Robot Base."""
    origin, inward, along = (_xyz(points[key]) for key in ("origin", "x_inward", "y_along"))
    x, y = inward - origin, along - origin
    if min(np.linalg.norm(x), np.linalg.norm(y)) < 0.03:
        raise ValueError("Measure table origin and two directions at least 30 mm apart")
    x, y = x / np.linalg.norm(x), y / np.linalg.norm(y)
    if abs(x @ y) > np.sin(np.deg2rad(5)):
        raise ValueError("Table X/Y marks must be perpendicular within 5 degrees")
    up = np.cross(x, y)
    up /= np.linalg.norm(up)
    if up[2] <= 0:
        raise ValueError("Choose the along-edge +Y direction so the table normal points up in Robot Base")
    return np.column_stack((x, np.cross(up, x), up))


def _signed_axis(label):
    if not isinstance(label, str) or len(label) != 2 or label[0] not in "+-" or label[1] not in "xyz":
        raise ValueError("Use signed CAD axes +x,-x,+y,-y,+z,-z")
    return (1 if label[0] == "+" else -1) * np.eye(3)["xyz".index(label[1])]


def tcp_rotation(base_table, axes):
    """Given the signed TCP axes along table +X and +Z, return R_base_tcp."""
    x, z = map(_signed_axis, axes)
    if abs(x @ z) > 0:
        raise ValueError("Table orientation needs perpendicular axes; vertical alone cannot observe yaw")
    return base_table @ np.column_stack((x, np.cross(z, x), z)).T


def _alignment_pose(base_table, row, profile):
    if "alignment_axes_along_table_xz" in row:
        r = tcp_rotation(base_table, row["alignment_axes_along_table_xz"])
        return r @ np.asarray(profile["contact_cad"]["alignment"]["tcp_from_alignment_rotation"]).T
    return tcp_rotation(base_table, row["tcp_axes_along_table_xz"])


def _alignment_labels(row):
    key = (
        "alignment_axes_along_table_xz"
        if "alignment_axes_along_table_xz" in row
        else "tcp_axes_along_table_xz"
    )
    return key, *row[key]


def _samples(root, path, side, config, epoch, evidence, window=None):
    raw = Session(Path(root) / path)
    if window is None:
        window = [float(raw.motion_times[0]), float(raw.motion_times[-1])]
    samples, info = bundle._pivot_record(raw.root, side, epoch, evidence, config, window=window)
    return np.asarray(samples), info


def _point_track(wrist, offset):
    return wrist[:, :3, 3] + wrist[:, :3, :3] @ offset


def _spread(p, offset, anchor, max_m):
    points = _point_track(p, offset)
    drift = float(
        np.linalg.norm(points[: len(points) // 4].mean(axis=0) - points[-len(points) // 4 :].mean(axis=0))
    )
    rotation = Rotation.from_matrix(p[:, :3, :3])
    relative = (rotation.mean().inv() * rotation).as_rotvec()
    groups = {}
    direction = np.argmax(np.abs(relative), axis=1)
    for axis in range(3):
        for sign in (-1, 1):
            selected = (direction == axis) & (relative[:, axis] * sign >= np.deg2rad(3))
            if selected.sum() < 3:
                continue
            group = points[selected]
            delta = np.linalg.norm(group - anchor, axis=1)
            # For a group with its own excitation, report the implied contact offset.
            subset = p[selected]
            a = np.concatenate((subset[:, :3, :3], -np.broadcast_to(np.eye(3), (len(subset), 3, 3))), axis=2)
            solution, _, rank, singular = np.linalg.lstsq(
                a.reshape(-1, 6), -subset[:, :3, 3].ravel(), rcond=None
            )
            groups[f"{'xyz'[axis]}{'+' if sign > 0 else '-'}"] = {
                "contact_error_m": errors(delta),
                "mean_contact_shift_m": float(np.linalg.norm(group.mean(axis=0) - anchor)),
                "offset_difference_m": float(np.linalg.norm(solution[:3] - offset))
                if rank == 6 and singular[0] / singular[-1] <= 40
                else None,
            }
    residual = errors(np.linalg.norm(points - anchor, axis=1))
    return {
        "contact_error_m": residual,
        "early_late_center_drift_m": drift,
        "direction_groups": groups,
        "passes": bool(
            residual["p95"] <= max_m
            and residual["max"] <= 2 * max_m
            and drift <= max_m
            and all(group["mean_contact_shift_m"] <= max_m for group in groups.values())
        ),
    }


def fit_contact(fit, check, max_m):
    if not np.isfinite(max_m) or max_m <= 0:
        raise ValueError("Choose a positive contact threshold before collecting data")
    pivot = fit_pivot(fit, check, inlier_m=max_m, max_validation_p95_m=max_m)
    offset, anchor = np.asarray(pivot["offset_m"]), np.asarray(pivot["fixed_point_m"])
    fit_diag, check_diag = (_spread(poses, offset, anchor, max_m) for poses in (fit, check))
    diagnostics = {"fit": fit_diag, "validation": check_diag}
    if not all(item["passes"] for item in diagnostics.values()):
        raise ValueError(
            "Contact drift or slip suspected. Reclamp your grip, use the marked edge and repeat both sweeps."
        )
    return {**pivot, "contact_diagnostics": diagnostics}


def _plane_check(sweeps, base_table, robot_world, source_tcp, info, parts, mode):
    point = np.asarray(info["tcp_to_contact_m"])
    cloud = cad._edge_cloud(parts, point) if mode == "edge" else None
    result = {}
    for name, poses in zip(("fit", "validation"), sweeps, strict=True):
        rotations = robot_world[:3, :3] @ poses[:, :3, :3] @ source_tcp[:3, :3]
        axes = rotations.transpose(0, 2, 1) @ base_table
        if cloud is not None:
            penetrations = np.asarray([cad.edge_penetration(cloud, r[:, 2], r[:, 0]) for r in axes])
        else:
            penetrations = cad.plane_penetration(parts, point, axes[:, :, 2])
        metrics = errors(penetrations)
        result[name] = metrics
        if metrics["p95"] > 0.0015 or metrics["max"] > 0.003:
            raise ValueError(
                f"{name}: CAD crosses the table at the declared contact point. Recheck edge direction, "
                "closed jaw angle and alignment, or reduce the tilt within the CAD range."
            )
    return result


def validate_provenance(config, calibration):
    identity = cad.require_model(config)
    if calibration.get("model_provenance") != identity:
        raise ValueError("With Camera calibration model files have changed")
    for profile in calibration["sides"].values():
        if profile.get("contact_id") != cad.CONTACT_ID or not profile.get("contact_cad", {}).get(
            "asset_sha256"
        ):
            raise ValueError("Table calibration lacks the fixed-finger CAD provenance")
        for path, fingerprint in profile["contact_cad"]["asset_sha256"].items():
            path = (cad.ROOT / path).resolve()
            if not path.is_relative_to(cad.ROOT) or not path.is_file() or bundle.digest(path) != fingerprint:
                raise ValueError("With Camera contact mesh assets have changed")


def observation_pose(config, session, side, timestamp):
    bones, _ = bundle.world_bones_at(
        session, float(timestamp), config["tracking"]["max_pair_dt_s"], [BONES[side]]
    )
    return bones[BONES[side]]


def _observation(config, root, defaults, epoch, evidence):
    sessions = {}

    def read(side, row):
        path = Path(row.get("session", defaults))
        if path not in sessions:
            session = Session(root / path)
            if bundle.world_context(session) != epoch or session.meta["source"] != evidence:
                raise ValueError("Table observations must use the same World epoch and evidence class")
            bundle.check_sequence(session.motion)
            sessions[path] = session, bundle.digest(session.root / "mocopi.jsonl")
        session, sha = sessions[path]
        return observation_pose(config, session, side, row["timestamp_s"]), (sha, float(row["timestamp_s"]))

    return read


def encoder_gripper(config, side, motor_path, mapping_path=None):
    """Map recorded encoder travel to nominal CAD travel using a saved motor calibration."""
    import hashlib
    import json

    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, TELEOPERATORS

    name = f"HumanGripper_{side[0].upper()}"
    path = (
        Path(motor_path)
        if motor_path
        else (HF_LEROBOT_CALIBRATION / TELEOPERATORS / "human_gripper" / f"{name}.json")
    )
    if not path.is_file():
        raise ValueError(f"Complete the single-motor calibration for {name} first: {path}")
    payload = path.read_bytes()
    motor = json.loads(payload).get(name, {})
    low, high, drive = (motor.get(key) for key in ("range_min", "range_max", "drive_mode"))
    if (
        any(type(value) is not int for value in (low, high, drive))
        or not 0 <= low < high
        or drive not in (0, 1)
    ):
        raise ValueError(f"Run the single-motor calibration for {name} first")
    closed, opened, provenance = cad.view_gripper_endpoints(config, side, mapping_path)
    travel = abs(opened - closed)
    count = high if drive else low
    return {
        "human_calibration_sha256": hashlib.sha256(payload).hexdigest(),
        "measurement_basis": "Saved HumanGripper encoder endpoints scaled to With Camera display angles",
        "angle_source": "nominal_cad",
        "view_mapping": provenance,
        "human_count_to_angle_deg": [[low, travel if drive else 0], [high, 0 if drive else travel]],
        "angle_to_robot_joint_deg": [[0, closed], [travel, opened]],
        "safe_robot_joint_deg": sorted((closed, opened)),
    }, count


def calibrate(config, recipe, recipe_path, output, *, report_dir=None):
    model = cad.require_model(config)
    root = recipe_path.parent
    epoch, evidence, states = recipe["world"], recipe["evidence"], recipe["sides"]
    if not states or not states.keys() <= BONES.keys() or evidence not in ("real", "fake"):
        raise ValueError("Specify left/right sides and real/fake evidence")
    basis = table_axes(recipe["table_marks_base_m"])
    registration_limit = float(recipe.get("max_registration_m", 0.005))
    orientation_limit = float(recipe.get("max_orientation_deg", 3.0))
    contact_limit = float(recipe.get("max_contact_m", 0.005))
    read = _observation(config, root, recipe["observation_session"], epoch, evidence)
    sides, sweeps = {}, {}
    for side, row in states.items():
        if not all(
            isinstance(row.get(k), str) and row[k].strip()
            for k in ("sensor_id", "mount_id", "physical_contact_evidence")
        ):
            raise ValueError(
                f"{side}: identify the sensor, mount and visible contact point on your HumanGripper"
            )
        fit, fit_info = _samples(
            root, row["pivot_fit"], side, config, epoch, evidence, row.get("pivot_fit_crop_s")
        )
        check, check_info = _samples(
            root, row["pivot_validation"], side, config, epoch, evidence, row.get("pivot_validation_crop_s")
        )
        if fit_info["sha256"] == check_info["sha256"]:
            raise ValueError("Record independent fit and validation pivot sweeps")
        pivot = fit_contact(fit, check, contact_limit)
        nominal = "gripper" not in row
        if nominal:
            source = row["encoder_endpoints"]
            motor_path, view_path = source.get("motor_calibration"), source.get("view_mapping")
            mapping, closed_count = encoder_gripper(
                config,
                side,
                root / motor_path if motor_path else None,
                root / view_path if view_path else None,
            )
        else:
            mapping, closed_count = row["gripper"], row["human_closed_count"]
        for name in ("human_count_to_angle_deg", "angle_to_robot_joint_deg"):
            change = np.diff(np.asarray(mapping[name], dtype=float)[:, 1])
            if not (np.all(change > 0) or np.all(change < 0)):
                raise ValueError(f"{name} must be monotonic for physical opening/closing")
        if not any(
            abs(closed_count - count) <= 1
            for count in (
                mapping["human_count_to_angle_deg"][0][0],
                mapping["human_count_to_angle_deg"][-1][0],
            )
        ):
            raise ValueError("The measured closed count must correspond to an endpoint")
        closed = map_gripper(mapping, closed_count)[1]
        cad_closed = row.get("robot_closed_cad_deg")
        info, parts = cad.cad_contact(config, side, closed if cad_closed is None else float(cad_closed))
        safety_mode = row.get("support", "edge")
        if safety_mode not in ("edge", "plane") or (safety_mode == "edge" and not info["edge_support"]):
            raise ValueError("Current CAD closure has no feasible selected table support")
        if abs(closed - info["robot_closed_cad_deg"]) > 0.75:
            raise ValueError("Measured closed encoder count and CAD closed angle disagree")
        if not any(
            abs(angle - info["robot_closed_cad_deg"]) < 0.75
            for _, angle in mapping["angle_to_robot_joint_deg"]
        ):
            raise ValueError("Include the measured closed calibration endpoint in the angle mapping")
        angle_validation = (
            {"status": "nominal_cad", "physical_angle_verified": False}
            if nominal
            else bundle._validate_angle(mapping)
        )
        sides[side] = {
            "sensor_id": row["sensor_id"],
            "mount_id": row["mount_id"],
            "physical_contact_evidence": row["physical_contact_evidence"],
            "source_frame": f"estimated_mocopi_wrist_bone_{BONES[side]}",
            "contact_id": info["contact_id"],
            "tcp_to_contact_m": info["tcp_to_contact_m"],
            "contact_cad": {k: v for k, v in info.items() if k != "support"},
            "gripper": mapping,
            "angle_validation": angle_validation,
            "pivot": {
                **pivot,
                "captures": [
                    {k: v for k, v in item.items() if k != "timestamps_s"} for item in (fit_info, check_info)
                ],
            },
            "support": safety_mode,
        }
        sweeps[side] = (fit, check, fit_info, check_info, info, parts)
    fit_ids, holdout_ids = set(), set()
    pivot_hashes = {item["sha256"] for profile in sides.values() for item in profile["pivot"]["captures"]}

    def measured(side, row, heldout):
        wrist, identity = read(side, row)
        current, other = (holdout_ids, fit_ids) if heldout else (fit_ids, holdout_ids)
        if identity in other or identity[0] in pivot_hashes:
            raise ValueError("Reuse of fit/validation timestamps or raw pivot recordings is not allowed")
        current.add(identity)
        return wrist

    def registration(rows, heldout):
        source, base = [], []
        identities = set()
        for row in rows:
            side = row["side"]
            wrist = measured(side, row, heldout)
            point = _xyz(row["robot_point_m"])
            key = tuple(np.round(point, 5))
            if key in identities:
                raise ValueError("Use distinct measured Base registration points")
            identities.add(key)
            source.append(_point_track(wrist[None, ...], sides[side]["pivot"]["offset_m"])[0])
            base.append(point)
        return source, base

    a, b = registration(recipe["registration"]["fit"], False)
    c, d = registration(recipe["registration"]["validation"], True)
    if np.min(np.linalg.norm(np.asarray(b)[:, None] - np.asarray(d)[None, :], axis=2)) < 1e-5:
        raise ValueError("Withheld Base marks must differ from registration fit marks")
    robot_world, registration_metrics = fit_registration(a, b, c, d, max_error_m=registration_limit)
    if registration_metrics["validation_m"]["max"] > registration_limit:
        raise ValueError("A held-out table mark exceeds the absolute position tolerance")
    registration_metrics["point_kind"] = "contact"
    registration_metrics["fit_robot_points_m"] = [p.tolist() for p in b]
    registration_metrics["validation_robot_points_m"] = [p.tolist() for p in d]
    trajectories = {}
    for side, row in states.items():

        def orientations(side, rows, heldout):
            observed, known = [], []
            for sample in rows:
                wrist = measured(side, sample, heldout)
                target = np.eye(4)
                target[:3, :3] = robot_world[:3, :3].T @ _alignment_pose(basis, sample, sides[side])
                observed.append(wrist)
                known.append(target)
            return observed, known

        aa, bb = orientations(side, row["orientation"]["fit"], False)
        cc, dd = orientations(side, row["orientation"]["validation"], True)
        if len({_alignment_labels(sample) for sample in row["orientation"]["fit"]}) < 3:
            raise ValueError("Record three different fully specified alignment poses for orientation fit")
        if len({_alignment_labels(sample) for sample in row["orientation"]["validation"]}) < 2:
            raise ValueError("Record two different fully specified alignment poses independently")
        r, orientation = fit_orientation(aa, bb, cc, dd, max_error_deg=orientation_limit)
        if orientation["validation_deg"]["max"] > orientation_limit:
            raise ValueError("A held-out known orientation exceeds the angular tolerance")
        transform = np.eye(4)
        transform[:3, :3] = r
        profile = sides[side]
        transform[:3, 3] = np.asarray(profile["pivot"]["offset_m"]) - r @ profile["tcp_to_contact_m"]
        fit, check, fit_info, check_info, info, parts = sweeps[side]
        profile["source_from_tcp"] = transform.tolist()
        profile["orientation"] = orientation
        anchor = robot_world[:3, :3] @ profile["pivot"]["fixed_point_m"] + robot_world[:3, 3]
        anchor_table = basis.T @ (anchor - _xyz(recipe["table_marks_base_m"]["origin"]))
        if abs(anchor_table[2]) > registration_limit or (
            profile["support"] == "edge" and abs(anchor_table[0]) > registration_limit
        ):
            raise ValueError("Fitted pivot point does not lie on the measured tabletop or declared edge")
        profile["pivot"]["fixed_point_in_table_m"] = anchor_table.tolist()
        profile["plane_consistency"] = _plane_check(
            (fit, check), basis, robot_world, transform, info, parts, profile["support"]
        )
        trajectories[side] = (fit, check, fit_info, check_info, parts)
    fit_shas, holdout_shas = ({sha for sha, _ in group} for group in (fit_ids, holdout_ids))
    if fit_shas & holdout_shas:
        raise ValueError("Record table pose/position validation in an independent capture")
    document = {
        "method": METHOD,
        "schema": SCHEMA,
        "status": "validated",
        "model_provenance": model,
        "created_at": datetime.now(UTC).isoformat(),
        "evidence": evidence,
        "world": epoch,
        "robot": bundle.model_identity(config),
        "base_from_table_rotation": basis.tolist(),
        "robot_from_world": robot_world.tolist(),
        "observation_sha256s": sorted(fit_shas | holdout_shas),
        "registration": registration_metrics,
        "sides": sides,
        "recipe_sha256": bundle.digest(recipe_path),
    }
    document["calibration_id"] = bundle.signature(document)
    if report_dir is not None:
        from .table_visualization import calibration_plots

        directory = Path(report_dir)
        directory.mkdir(parents=True, exist_ok=False)
        for side, trajectory in trajectories.items():
            calibration_plots(directory, side, document["sides"][side], trajectory)
    bundle.write_new_json(output, document)
    return document


def contact_from_tcp(tcp, profile):
    return tcp[:3, 3] + tcp[:3, :3] @ profile["tcp_to_contact_m"]


def known_table_pose(calibration, row, side):
    """Convert an independently labelled Base contact and table orientation into World TCP."""
    from ..geometry import inverse

    base_tcp = np.eye(4)
    base_tcp[:3, :3] = _alignment_pose(
        np.asarray(calibration["base_from_table_rotation"]), row, calibration["sides"][side]
    )
    base_tcp[:3, 3] = (
        _xyz(row["robot_point_m"]) - base_tcp[:3, :3] @ calibration["sides"][side]["tcp_to_contact_m"]
    )
    return inverse(calibration["robot_from_world"]) @ base_tcp
