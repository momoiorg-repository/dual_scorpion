"""Table-edge HumanGripper calibration using measured Base points and CAD contact geometry."""

import json
from datetime import UTC, datetime
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry import validate_pose
from . import capture, gripper_bundle as bundle, with_camera_cad as cad
from .gripper_calibration import (
    BONES,
    CHEST_BONE,
    MOCOPI_MIN_SECOND_AXIS_DEG,
    MOCOPI_PIVOT_CONTACT_M,
    MOCOPI_PIVOT_HUBER_M,
    MOCOPI_PIVOT_REPEATABILITY_M,
    MOCOPI_PIVOT_RIDGE,
    MOCOPI_PIVOT_VALIDATION_P95_M,
    SCHEMA,
    compensate_spine,
    errors,
    fit_orientation,
    fit_pivot,
    fit_registration,
    map_gripper,
    transforms,
)
from .session import POSE_BONES, Session, _read_rows

METHOD = "with_camera_table"
NEUTRAL_TCP_BASE_M = {
    "left": np.array([-0.2016, 0.1970, 0.1315], dtype=float),
    "right": np.array([0.2016, 0.1970, 0.1315], dtype=float),
}
NEUTRAL_POSE_ROTATIONS = {
    "forward_cam_up": np.eye(3, dtype=float),
    "vertical_cam_forward": np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]], dtype=float),
    "vertical_cam_back": np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, -1.0, 0.0]], dtype=float),
}


def _neutral_world_rotation(bones):
    """Build gravity-aligned R_robot_world (+X right, +Y forward, +Z up) from Mocopi shoulders."""
    sh_l = bones["12"][:3, 3]
    sh_r = bones["16"][:3, 3]
    right = np.array([sh_r[0] - sh_l[0], sh_r[1] - sh_l[1], 0.0], dtype=float)
    if np.linalg.norm(right) < 0.05:
        right = np.array([0.0, -1.0, 0.0], dtype=float)
    right /= np.linalg.norm(right)
    up = np.array([0.0, 0.0, 1.0], dtype=float)
    forward = np.cross(up, right)
    forward /= np.linalg.norm(forward)
    return np.vstack((right, forward, up))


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


def _samples_with_spine(root, path, side, config, epoch, evidence, window=None):
    raw = Session(Path(root) / path)
    if window is None:
        window = [float(raw.motion_times[0]), float(raw.motion_times[-1])]
    samples, info = bundle._pivot_record(raw.root, side, epoch, evidence, config, window=window)
    poses = np.asarray(samples)
    spine = None
    if raw.motion and all(CHEST_BONE in row["bones"] for row in raw.motion):
        gap = config["tracking"]["max_pair_dt_s"]
        spine = np.asarray(
            [
                bundle.world_bones_at(raw, stamp, gap, [CHEST_BONE])[0][CHEST_BONE][:3, 3]
                for stamp in info["timestamps_s"]
            ],
            dtype=float,
        )
    return poses, info, spine


def _point_track(wrist, offset):
    return wrist[:, :3, 3] + wrist[:, :3, :3] @ offset


def _spread(p, offset, anchor, max_m, *, mode="strict"):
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
    if mode == "mocopi":
        p95_limit = max(max_m * 1.8, 0.090)
        drift_limit = max(max_m * 1.6, 0.080)
        group_limit = max(max_m * 1.5, 0.075)
        passes = bool(
            residual["median"] <= max_m
            and residual["p95"] <= p95_limit
            and drift <= drift_limit
            and all(group["mean_contact_shift_m"] <= group_limit for group in groups.values())
        )
    else:
        passes = bool(
            residual["p95"] <= max_m
            and residual["max"] <= 2 * max_m
            and drift <= max_m
            and all(group["mean_contact_shift_m"] <= max_m for group in groups.values())
        )
    return {
        "contact_error_m": residual,
        "early_late_center_drift_m": drift,
        "direction_groups": groups,
        "passes": passes,
    }


def fit_contact(fit, check, max_m, *, mode="strict", fit_spine=None, check_spine=None):
    if not np.isfinite(max_m) or max_m <= 0:
        raise ValueError("Choose a positive contact threshold before collecting data")
    if mode not in ("strict", "mocopi"):
        raise ValueError("Unsupported pivot mode; choose strict or mocopi")
    if mode == "mocopi":
        fit_poses = compensate_spine(fit, fit_spine)
        check_poses = compensate_spine(check, check_spine)
        val_p95_limit = max(max_m * 1.7, MOCOPI_PIVOT_VALIDATION_P95_M)
        rep_limit = max(max_m * 1.7, MOCOPI_PIVOT_REPEATABILITY_M)
        pivot = fit_pivot(
            fit_poses,
            check_poses,
            inlier_m=max_m,
            max_validation_p95_m=val_p95_limit,
            max_repeatability_m=rep_limit,
            min_second_axis_deg=MOCOPI_MIN_SECOND_AXIS_DEG,
            ridge=MOCOPI_PIVOT_RIDGE,
            huber_m=MOCOPI_PIVOT_HUBER_M,
            validate_dispersion_only=True,
        )
        offset, anchor = np.asarray(pivot["offset_m"]), np.asarray(pivot["fixed_point_m"])
        val_center = np.asarray(pivot["validation"]["pivot"]["center_m"])
        fit_diag = _spread(fit_poses, offset, anchor, max_m, mode="mocopi")
        check_diag = _spread(check_poses, offset, val_center, max_m, mode="mocopi")
        diagnostics = {"fit": fit_diag, "validation": check_diag}
        if not all(item["passes"] for item in diagnostics.values()):
            raise ValueError(
                "Contact drift or slip suspected. Keep the fixed corner on the desk mark, "
                "keep your torso steady, and repeat both sweeps."
            )
        return {
            **pivot,
            "pivot_mode": "mocopi",
            "spine_compensated": bool(fit_spine is not None or check_spine is not None),
            "contact_diagnostics": diagnostics,
        }
    pivot = fit_pivot(fit, check, inlier_m=max_m, max_validation_p95_m=max_m)
    offset, anchor = np.asarray(pivot["offset_m"]), np.asarray(pivot["fixed_point_m"])
    fit_diag, check_diag = (_spread(poses, offset, anchor, max_m) for poses in (fit, check))
    diagnostics = {"fit": fit_diag, "validation": check_diag}
    if not all(item["passes"] for item in diagnostics.values()):
        raise ValueError(
            "Contact drift or slip suspected. Reclamp your grip, use the marked edge and repeat both sweeps."
        )
    return {**pivot, "pivot_mode": "strict", "contact_diagnostics": diagnostics}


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


def observation_bones(config, session, bone_ids, timestamp):
    bones, _ = bundle.world_bones_at(
        session, float(timestamp), config["tracking"]["max_pair_dt_s"], list(bone_ids)
    )
    return bones


class _MotionSession:
    """Validated Mocopi-only capture used by stationary table calibration."""

    def __init__(self, root):
        self.root = Path(root).resolve()
        self.meta = json.loads((self.root / "session.json").read_text(encoding="utf-8"))
        if self.meta.get("schema") != capture.SCHEMA or self.meta.get("status") != "complete":
            raise ValueError(f"Incomplete or unsupported recording: {self.root}")
        if self.meta.get("source") not in ("real", "fake"):
            raise ValueError("Recording must declare real or fake source")
        if self.meta.get("head_pose_source") != "mocopi":
            raise ValueError("Motion-only calibration captures require Mocopi world poses")
        mocopi = self.meta.get("mocopi", {})
        if (
            mocopi.get("coordinate_axes") != "x_forward_y_left_z_up"
            or mocopi.get("position_unit") != "metre"
            or mocopi.get("bone_space") != "mocopi_global"
        ):
            raise ValueError("Unsupported mocopi coordinate convention")
        self.motion, self.motion_times = _read_rows(self.root / "mocopi.jsonl")
        if self.meta.get("mocopi_frames") != len(self.motion):
            raise ValueError(f"Recording counts do not match files: {self.root}")
        for row in self.motion:
            if not {str(bone) for bone in capture.REQUIRED_BONES} <= row["bones"].keys():
                raise ValueError(f"Motion frame missing required bones in {self.root}")
            for _, bone in POSE_BONES:
                validate_pose(row["bones"][str(bone)])
        self.slam = None
        self.slam_times = None
        self.calibration = None


def _load_observation_session(path):
    directory = Path(path)
    return Session(directory) if (directory / "camera.jsonl").is_file() else _MotionSession(directory)


def _observation(config, root, defaults, epoch, evidence):
    sessions = {}

    def read(side, row):
        path = Path(row.get("session", defaults))
        if path not in sessions:
            session = _load_observation_session(root / path)
            if bundle.world_context(session) != epoch or session.meta["source"] != evidence:
                raise ValueError("Table observations must use the same World epoch and evidence class")
            bundle.check_sequence(session.motion)
            sessions[path] = session, bundle.digest(session.root / "mocopi.jsonl")
        session, sha = sessions[path]
        return observation_pose(config, session, side, row["timestamp_s"]), (sha, float(row["timestamp_s"]))

    return read


def _kabsch_rotation(source, target):
    a, b = np.asarray(source, dtype=float), np.asarray(target, dtype=float)
    x, y = a - a.mean(axis=0), b - b.mean(axis=0)
    u, spectrum, vt = np.linalg.svd(x.T @ y)
    if spectrum[0] < 1e-8 or spectrum[1] / spectrum[0] < 0.01:
        raise ValueError("Registration points are collinear or poorly spread")
    fix = np.diag([1.0, 1.0, np.linalg.det(vt.T @ u.T)])
    return vt.T @ fix @ u.T


def _fit_stationary_orientation(source, target, check_source, check_target, *, max_error_deg):
    source, target = transforms(source, 1), transforms(target, 1)
    a, b = transforms(check_source, 1), transforms(check_target, 1)
    if len(source) != len(target) or len(a) != len(b):
        raise ValueError("Source and known target orientation samples must be paired")
    offsets = Rotation.from_matrix(source[:, :3, :3].transpose(0, 2, 1) @ target[:, :3, :3])
    result = offsets.mean()

    def residual(x, y):
        relative = Rotation.from_matrix(x[:, :3, :3] @ result.as_matrix()).inv()
        return errors(np.rad2deg((relative * Rotation.from_matrix(y[:, :3, :3])).magnitude()))

    fit, check = residual(source, target), residual(a, b)
    if not np.isfinite(max_error_deg) or max_error_deg <= 0 or max(fit["p95"], check["p95"]) > max_error_deg:
        raise ValueError(
            f"Stationary orientation calibration failed ({fit['p95']:.1f} deg fit / "
            f"{check['p95']:.1f} deg validation > {max_error_deg:g} deg limit)"
        )
    return result.as_matrix(), {"fit_deg": fit, "validation_deg": check, "threshold_deg": max_error_deg}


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
    neutral_mode = recipe.get("registration", {}).get("mode") == "neutral_pose"
    basis = np.eye(3, dtype=float) if neutral_mode else table_axes(recipe["table_marks_base_m"])
    recipe_pivot_mode = recipe.get("pivot_mode", "strict")
    if recipe_pivot_mode not in ("strict", "mocopi"):
        raise ValueError("Unsupported pivot_mode; choose strict or mocopi")
    default_mocopi = recipe_pivot_mode == "mocopi" or neutral_mode
    registration_limit = float(recipe.get("max_registration_m", 0.050 if neutral_mode else (0.040 if default_mocopi else 0.005)))
    orientation_limit = float(recipe.get("max_orientation_deg", 20.0 if default_mocopi else 3.0))
    contact_limit = float(recipe.get("max_contact_m", MOCOPI_PIVOT_CONTACT_M if default_mocopi else 0.005))
    read = _observation(config, root, recipe["observation_session"], epoch, evidence)
    sides, sweeps, stationary_offsets = {}, {}, {}
    for side, row in states.items():
        if not all(
            isinstance(row.get(k), str) and row[k].strip()
            for k in ("sensor_id", "mount_id", "physical_contact_evidence")
        ):
            raise ValueError(
                f"{side}: identify the sensor, mount and visible contact point on your HumanGripper"
            )
        has_pivot = "pivot_fit" in row or "pivot_validation" in row
        has_measured = "wrist_to_tcp_in_tcp_m" in row
        if has_pivot and has_measured:
            raise ValueError(f"{side}: specify either pivot sweeps or wrist_to_tcp_in_tcp_m, not both")
        side_pivot_mode = row.get("pivot_mode", recipe_pivot_mode)
        fit_spine = check_spine = None
        if has_measured:
            wrist_to_tcp = _xyz(row["wrist_to_tcp_in_tcp_m"])
            if np.linalg.norm(wrist_to_tcp) > 0.5:
                raise ValueError(f"{side}: wrist_to_tcp_in_tcp_m exceeds 0.5 m")
            stationary_offsets[side] = wrist_to_tcp
            pivot_entry = {
                "mode": "measured_tcp",
                "offset_m": [0.0, 0.0, 0.0],
                "wrist_to_tcp_in_tcp_m": wrist_to_tcp.tolist(),
                "captures": [],
            }
        else:
            if side_pivot_mode == "mocopi":
                fit, fit_info, fit_spine = _samples_with_spine(
                    root, row["pivot_fit"], side, config, epoch, evidence, row.get("pivot_fit_crop_s")
                )
                check, check_info, check_spine = _samples_with_spine(
                    root, row["pivot_validation"], side, config, epoch, evidence, row.get("pivot_validation_crop_s")
                )
            else:
                fit, fit_info = _samples(
                    root, row["pivot_fit"], side, config, epoch, evidence, row.get("pivot_fit_crop_s")
                )
                check, check_info = _samples(
                    root, row["pivot_validation"], side, config, epoch, evidence, row.get("pivot_validation_crop_s")
                )
            if fit_info["sha256"] == check_info["sha256"]:
                raise ValueError("Record independent fit and validation pivot sweeps")
            pivot = fit_contact(
                fit, check, contact_limit, mode=side_pivot_mode, fit_spine=fit_spine, check_spine=check_spine
            )
            pivot_entry = {
                **pivot,
                "mode": "pivot",
                "captures": [
                    {k: v for k, v in item.items() if k != "timestamps_s"} for item in (fit_info, check_info)
                ],
            }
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
        if not has_measured and (
            safety_mode not in ("edge", "plane") or (safety_mode == "edge" and not info["edge_support"])
        ):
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
            "pivot": pivot_entry,
            "support": safety_mode,
        }
        if not has_measured:
            fit_plot = compensate_spine(fit, fit_spine) if side_pivot_mode == "mocopi" else fit
            check_plot = compensate_spine(check, check_spine) if side_pivot_mode == "mocopi" else check
            sweeps[side] = (fit_plot, check_plot, fit_info, check_info, info, parts, side_pivot_mode)
    fit_ids, holdout_ids = set(), set()
    pivot_hashes = {item["sha256"] for profile in sides.values() for item in profile["pivot"]["captures"]}

    if neutral_mode:
        reg_cfg = recipe["registration"]
        pose_preset = reg_cfg.get("pose_preset", "forward_cam_up")
        if pose_preset not in NEUTRAL_POSE_ROTATIONS:
            raise ValueError(f"Unsupported neutral pose preset: {pose_preset}")
        target_rot = NEUTRAL_POSE_ROTATIONS[pose_preset]
        needed_bones = sorted({"12", "16", *(BONES[s] for s in sides)})

        def load_neutral(row, heldout):
            path = Path(row.get("session", recipe["observation_session"]))
            session = _load_observation_session(root / path)
            if bundle.world_context(session) != epoch or session.meta["source"] != evidence:
                raise ValueError("Neutral pose captures must use the same World epoch and evidence class")
            bundle.check_sequence(session.motion)
            sha = bundle.digest(session.root / "mocopi.jsonl")
            identity = (sha, float(row["timestamp_s"]))
            current, other = (holdout_ids, fit_ids) if heldout else (fit_ids, holdout_ids)
            if identity in other or sha in pivot_hashes:
                raise ValueError("Reuse of fit/validation timestamps or raw pivot recordings is not allowed")
            current.add(identity)
            return observation_bones(config, session, needed_bones, row["timestamp_s"])

        fit_bones = load_neutral(reg_cfg["fit"], False)
        val_bones = load_neutral(reg_cfg["validation"], True)
        fit_shas, holdout_shas = ({sha for sha, _ in group} for group in (fit_ids, holdout_ids))
        if fit_shas & holdout_shas:
            raise ValueError("Record neutral pose validation in an independent capture")

        r_bw = _neutral_world_rotation(fit_bones)
        world_tcp_fit = {}
        side_transforms = {}
        for side in sides:
            profile = sides[side]
            wrist_fit = fit_bones[BONES[side]]
            r_wt = wrist_fit[:3, :3].T @ r_bw.T @ target_rot
            tf = np.eye(4)
            tf[:3, :3] = r_wt
            if side in stationary_offsets:
                tf[:3, 3] = r_wt @ stationary_offsets[side]
                profile["pivot"]["offset_m"] = (tf[:3, 3] + r_wt @ profile["tcp_to_contact_m"]).tolist()
            else:
                tf[:3, 3] = np.asarray(profile["pivot"]["offset_m"]) - r_wt @ profile["tcp_to_contact_m"]
            side_transforms[side] = tf
            world_tcp_fit[side] = (wrist_fit @ tf)[:3, 3]

        target_pos = {
            side: _xyz(reg_cfg["target_tcp_base_m"][side])
            if isinstance(reg_cfg.get("target_tcp_base_m"), dict) and side in reg_cfg["target_tcp_base_m"]
            else NEUTRAL_TCP_BASE_M[side]
            for side in sides
        }
        t_bw = np.mean([target_pos[s] - r_bw @ world_tcp_fit[s] for s in sides], axis=0)
        robot_world = np.eye(4)
        robot_world[:3, :3] = r_bw
        robot_world[:3, 3] = t_bw

        pos_fit_errs, pos_val_errs = [], []
        trajectories = {}
        for side in sides:
            profile = sides[side]
            tf = side_transforms[side]
            fit_tcp = robot_world @ fit_bones[BONES[side]] @ tf
            val_tcp = robot_world @ val_bones[BONES[side]] @ tf
            pos_fit_errs.append(0.0)
            pos_val_errs.append(float(np.linalg.norm(val_tcp[:3, 3] - fit_tcp[:3, 3])))
            ori_val_deg = float(
                np.rad2deg(Rotation.from_matrix(val_tcp[:3, :3].T @ target_rot).magnitude())
            )
            if ori_val_deg > orientation_limit:
                raise ValueError(
                    f"{side}: neutral orientation changed by {ori_val_deg:.1f} deg "
                    f"(limit {orientation_limit:g} deg)"
                )
            profile["source_from_tcp"] = tf.tolist()
            profile["orientation"] = {
                "fit_deg": errors([0.0]),
                "validation_deg": errors([ori_val_deg]),
                "threshold_deg": orientation_limit,
                "mode": "neutral_pose",
            }
            profile["plane_consistency"] = {"status": "not_applicable_neutral_pose"}
            if side in sweeps:
                fit, check, fit_info, check_info, _info, parts, _mode = sweeps[side]
                trajectories[side] = (fit, check, fit_info, check_info, parts)

        pos_val_stats = errors(pos_val_errs)
        if pos_val_stats["max"] > registration_limit:
            raise ValueError(
                f"Neutral pose position shifted by {pos_val_stats['max'] * 1000:.1f} mm "
                f"(limit {registration_limit * 1000:g} mm). Hold steady and try again."
            )
        registration_metrics = {
            "mode": "neutral_pose",
            "pose_preset": pose_preset,
            "point_kind": "neutral_pose",
            "fit_m": errors(pos_fit_errs),
            "validation_m": pos_val_stats,
            "threshold_m": registration_limit,
        }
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
        if report_dir is not None and trajectories:
            from .table_visualization import calibration_plots

            directory = Path(report_dir)
            directory.mkdir(parents=True, exist_ok=False)
            for side, trajectory in trajectories.items():
                calibration_plots(directory, side, document["sides"][side], trajectory)
        bundle.write_new_json(output, document)
        return document

    def measured(side, row, heldout):
        wrist, identity = read(side, row)
        current, other = (holdout_ids, fit_ids) if heldout else (fit_ids, holdout_ids)
        if identity in other or identity[0] in pivot_hashes:
            raise ValueError("Reuse of fit/validation timestamps or raw pivot recordings is not allowed")
        current.add(identity)
        return wrist

    def read_registration(rows, heldout):
        records = []
        identities = set()
        for row in rows:
            side = row["side"]
            wrist = measured(side, row, heldout)
            point = _xyz(row["robot_point_m"])
            key = tuple(np.round(point, 5))
            if key in identities:
                raise ValueError("Use distinct measured Base registration points")
            identities.add(key)
            records.append((side, wrist, point))
        return records

    def read_orientations(side, rows, heldout):
        return [(measured(side, sample, heldout), _alignment_pose(basis, sample, sides[side])) for sample in rows]

    reg_fit = read_registration(recipe["registration"]["fit"], False)
    reg_val = read_registration(recipe["registration"]["validation"], True)
    ori_fit = {side: read_orientations(side, row["orientation"]["fit"], False) for side, row in states.items()}
    ori_val = {
        side: read_orientations(side, row["orientation"]["validation"], True) for side, row in states.items()
    }
    b = [point for _, _, point in reg_fit]
    d = [point for _, _, point in reg_val]
    if np.min(np.linalg.norm(np.asarray(b)[:, None] - np.asarray(d)[None, :], axis=2)) < 1e-5:
        raise ValueError("Withheld Base marks must differ from registration fit marks")
    if stationary_offsets:
        offsets = {
            side: np.zeros(3) if side in stationary_offsets else np.asarray(sides[side]["pivot"]["offset_m"])
            for side in sides
        }
        for _ in range(40):
            source_fit = [_point_track(wrist[None, ...], offsets[side])[0] for side, wrist, _ in reg_fit]
            r_bw = _kabsch_rotation(source_fit, b)
            delta = 0.0
            for side, wrist_to_tcp in stationary_offsets.items():
                if not ori_fit[side]:
                    raise ValueError(f"{side}: record at least one alignment pose for orientation fit")
                relative = [wrist[:3, :3].T @ r_bw.T @ base_pose for wrist, base_pose in ori_fit[side]]
                r_wt = Rotation.from_matrix(relative).mean().as_matrix()
                next_offset = r_wt @ (wrist_to_tcp + np.asarray(sides[side]["tcp_to_contact_m"]))
                delta = max(delta, float(np.linalg.norm(next_offset - offsets[side])))
                offsets[side] = next_offset
            if delta < 1e-11:
                break
        for side in stationary_offsets:
            sides[side]["pivot"]["offset_m"] = offsets[side].tolist()
    a = [_point_track(wrist[None, ...], sides[side]["pivot"]["offset_m"])[0] for side, wrist, _ in reg_fit]
    c = [_point_track(wrist[None, ...], sides[side]["pivot"]["offset_m"])[0] for side, wrist, _ in reg_val]
    robot_world, registration_metrics = fit_registration(a, b, c, d, max_error_m=registration_limit)
    if registration_metrics["validation_m"]["max"] > registration_limit:
        raise ValueError(
            f"A held-out table mark exceeds the absolute position tolerance "
            f"({registration_metrics['validation_m']['max'] * 1000:.1f} mm > {registration_limit * 1000:g} mm)"
        )
    registration_metrics["point_kind"] = "contact"
    registration_metrics["fit_robot_points_m"] = [p.tolist() for p in b]
    registration_metrics["validation_robot_points_m"] = [p.tolist() for p in d]
    trajectories = {}
    for side, row in states.items():
        def world_targets(samples):
            observed, known = [], []
            for wrist, base_pose in samples:
                target = np.eye(4)
                target[:3, :3] = robot_world[:3, :3].T @ base_pose
                observed.append(wrist)
                known.append(target)
            return observed, known

        aa, bb = world_targets(ori_fit[side])
        cc, dd = world_targets(ori_val[side])
        profile = sides[side]
        if side in stationary_offsets:
            if not row["orientation"]["fit"] or not row["orientation"]["validation"]:
                raise ValueError("Record at least one fit and one independent validation alignment pose")
            r, orientation = _fit_stationary_orientation(aa, bb, cc, dd, max_error_deg=orientation_limit)
            if orientation["validation_deg"]["max"] > orientation_limit:
                raise ValueError(
                    f"A held-out known orientation exceeds the angular tolerance "
                    f"({orientation['validation_deg']['max']:.1f} deg > {orientation_limit:g} deg)"
                )
            transform = np.eye(4)
            transform[:3, :3] = r
            transform[:3, 3] = r @ stationary_offsets[side]
            profile["source_from_tcp"] = transform.tolist()
            profile["orientation"] = orientation
            profile["pivot"]["offset_m"] = (transform[:3, 3] + r @ profile["tcp_to_contact_m"]).tolist()
            profile["plane_consistency"] = {"status": "not_applicable_stationary_mode"}
            continue
        fit, check, fit_info, check_info, info, parts, side_pivot_mode = sweeps[side]
        if side_pivot_mode == "mocopi":
            if not row["orientation"]["fit"] or not row["orientation"]["validation"]:
                raise ValueError("Record at least one fit and one independent validation alignment pose")
            r, orientation = _fit_stationary_orientation(aa, bb, cc, dd, max_error_deg=orientation_limit)
            if orientation["validation_deg"]["max"] > orientation_limit:
                raise ValueError(
                    f"A held-out known orientation exceeds the angular tolerance "
                    f"({orientation['validation_deg']['max']:.1f} deg > {orientation_limit:g} deg)"
                )
        else:
            if len({_alignment_labels(sample) for sample in row["orientation"]["fit"]}) < 3:
                raise ValueError("Record three different fully specified alignment poses for orientation fit")
            if len({_alignment_labels(sample) for sample in row["orientation"]["validation"]}) < 2:
                raise ValueError("Record two different fully specified alignment poses independently")
            r, orientation = fit_orientation(aa, bb, cc, dd, max_error_deg=orientation_limit)
            if orientation["validation_deg"]["max"] > orientation_limit:
                raise ValueError("A held-out known orientation exceeds the angular tolerance")
        transform = np.eye(4)
        transform[:3, :3] = r
        transform[:3, 3] = np.asarray(profile["pivot"]["offset_m"]) - r @ profile["tcp_to_contact_m"]
        profile["source_from_tcp"] = transform.tolist()
        profile["orientation"] = orientation
        anchor = robot_world[:3, :3] @ profile["pivot"]["fixed_point_m"] + robot_world[:3, 3]
        anchor_table = basis.T @ (anchor - _xyz(recipe["table_marks_base_m"]["origin"]))
        profile["pivot"]["fixed_point_in_table_m"] = anchor_table.tolist()
        if side_pivot_mode == "mocopi":
            profile["plane_consistency"] = {"status": "skipped_mocopi_pivot_mode"}
        else:
            if abs(anchor_table[2]) > registration_limit or (
                profile["support"] == "edge" and abs(anchor_table[0]) > registration_limit
            ):
                raise ValueError("Fitted pivot point does not lie on the measured tabletop or declared edge")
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
    if report_dir is not None and trajectories:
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
