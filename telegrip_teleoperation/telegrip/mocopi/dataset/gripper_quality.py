"""Quantify software-clock synchronization and independently test the rigid wrist hypothesis."""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry import inverse
from . import gripper_bundle as bundle
from .gripper_calibration import BONES, errors, transforms
from .session import (
    Session,
    accessory_stream,
    camera_profiles,
    camera_streams,
    common_stream_end,
    nearest_index,
)


def _intervals(stamps):
    gaps = np.diff(stamps)
    return {
        "samples": len(stamps),
        "effective_hz": float(1 / np.median(gaps)) if len(gaps) else None,
        "interval_s": errors(gaps) if len(gaps) else None,
    }


def camera_quality(stamps, grid, period, *, gap_s=None):
    indices = np.asarray([nearest_index(stamps, t) for t in grid])
    offsets = stamps[indices] - grid
    duplicate = float(np.mean(np.diff(indices) == 0)) if len(grid) > 1 else 0.0
    gaps = np.diff(stamps)
    window = (stamps[:-1] < grid[-1]) & (stamps[1:] > grid[0])
    max_gap = float(gaps[window].max(initial=0))
    limits = {"p95_s": 0.55 * period, "max_s": 0.8 * period, "gap_s": 1.8 * period, "duplicate_rate": 0.1}
    if gap_s is not None:
        limits["max_s"] = min(gap_s, limits["max_s"])
    stats = errors(np.abs(offsets))
    return {
        "absolute_offset_s": stats,
        "signed_mean_s": float(np.mean(offsets)),
        "duplicate_rate": duplicate,
        "max_interval_s": max_gap,
        "thresholds": limits,
        "passes": bool(
            stats["p95"] <= limits["p95_s"]
            and stats["max"] <= limits["max_s"]
            and max_gap <= limits["gap_s"]
            and duplicate <= limits["duplicate_rate"]
        ),
    }


def camera_measurements(stamps, rows, nominal_fps, writer=None):
    gaps = np.diff(stamps)
    periods = gaps * nominal_fps
    read = [row["read_duration_s"] for row in rows if "read_duration_s" in row]
    encoding = [row["encode_duration_s"] for row in rows if "encode_duration_s" in row]
    return {
        **_intervals(stamps),
        "actual_fps": float((len(stamps) - 1) / (stamps[-1] - stamps[0])) if len(stamps) > 1 else None,
        "max_interval_s": float(gaps.max()) if len(gaps) else None,
        "requested_fps": nominal_fps,
        "producer_skipped_frames": sum(row.get("skipped_frames", 0) for row in rows),
        "estimated_gap_frames": int(np.maximum(0, np.rint(periods) - 1).sum()),
        "sampled_content_repeats": sum(row.get("sampled_content_repeat", False) for row in rows),
        "read_latency_s": errors(read) if read else None,
        "encoding_latency_s": errors(encoding) if encoding else None,
        "writer": writer,
    }


def sync_report(session, fps, start=None, end=None, *, max_gap_s=0.06, mocopi_gap_s=None):
    mocopi_gap_s = max_gap_s if mocopi_gap_s is None else mocopi_gap_s
    gaps = [max_gap_s, mocopi_gap_s]
    if not isinstance(fps, int) or not 0 < fps <= 120 or not np.isfinite(gaps).all() or min(gaps) <= 0:
        raise ValueError("Use 1..120 fps and finite positive synchronization gaps")
    start = session.camera_times[0] if start is None else start
    end = common_stream_end(session, max_gap_s) if end is None else end
    if (
        not np.isfinite([start, end]).all()
        or not session.camera_times[0] <= start < end <= session.camera_times[-1]
    ):
        raise ValueError("Report interval must be within the primary camera stream")
    grid = start + np.arange(1 + int(np.floor((end - start) * fps + 1e-8))) / fps
    if len(grid) < 2:
        raise ValueError("Report requires at least two target timestamps")
    encoders = {}
    for name in session.meta.get("accessories", {}):
        if name.startswith("gripper_"):
            rows, stamps = accessory_stream(session, name)
            span = _motion_window(stamps, grid, max_gap_s)
            latency = [
                row.get("read_duration_s", 0.0)
                for row, stamp in zip(rows, stamps, strict=True)
                if grid[0] - max_gap_s <= stamp <= grid[-1] + max_gap_s
            ]
            if not np.isfinite(latency).all() or any(item < 0 for item in latency):
                raise ValueError(f"{name} has invalid read durations")
            span["read_latency_s"] = errors(latency) if latency else None
            span["passes"] = span["passes"] and bool(latency) and max(latency) <= min(max_gap_s, 1 / fps)
            encoders[name] = span
    camera_stats = {}
    profiles = camera_profiles(session)
    for name, (rows, stamps) in camera_streams(session).items():
        profile = profiles[name]
        window = (stamps >= start - 1 / fps) & (stamps <= end + 1 / fps)
        frames = [row for row, keep in zip(rows, window, strict=True) if keep]
        nominal = profile.get("nominal_fps") or profile.get("fps") or fps
        measured = camera_measurements(stamps[window], frames, nominal, writer=profile.get("writer"))
        quality = camera_quality(stamps, grid, 1 / fps, gap_s=max_gap_s)
        enough_fps = (measured["actual_fps"] or 0) >= 0.9 * max(fps, nominal)
        camera_stats[name] = {**measured, **quality, "passes": quality["passes"] and enough_fps}
    poses = {"mocopi": _motion_window(session.motion_times, grid, mocopi_gap_s)}
    if session.slam_times is not None:
        poses["slam"] = _motion_window(session.slam_times, grid, max_gap_s)
    nearest_rows = [nearest_index(session.motion_times, t) for t in session.camera_times]
    return {
        "fps": fps,
        "frames": len(grid),
        "camera": camera_stats,
        "pose": poses,
        "encoder": encoders,
        "archived_head_to_mocopi_nearest_s": errors(
            np.abs(session.motion_times[nearest_rows] - session.camera_times)
        ),
        "clock": "PC monotonic read/receive times; exposure and transport latency are unmeasured",
        "passes": all(row["passes"] for row in (*camera_stats.values(), *poses.values(), *encoders.values())),
    }


def sync_failure_message(report):
    failures = []
    for name, row in report["camera"].items():
        if not row["passes"]:
            failures.append(
                f"{name} ({row['actual_fps'] or 0:.1f}/{max(row['requested_fps'], report['fps'])} fps, "
                f"max frame gap {(row['max_interval_s'] or 0) * 1000:.0f} ms)"
            )
    for name, row in {**report["pose"], **report["encoder"]}.items():
        if not row["passes"]:
            latency = row.get("read_latency_s")
            details = f"{row['missing_grid_frames']} unsynchronized frames"
            if latency is not None:
                details += f", max read latency {latency['max'] * 1000:.0f} ms"
            failures.append(f"{name} ({details})")
    return "Synchronization failed for " + ", ".join(failures)


def _motion_window(stamps, grid, max_gap_s):
    from .gripper_calibration import interval

    width = []
    rejected = 0
    for when in grid:
        try:
            a, b, _ = interval(stamps, when, max_gap_s)
            span = float(stamps[b] - stamps[a])
            if span > max_gap_s + 1e-9:
                rejected += 1
            else:
                width.append(span)
        except ValueError:
            rejected += 1
    return {
        **_intervals(stamps),
        "interpolation_span_s": errors(width) if width else None,
        "missing_grid_frames": rejected,
        "passes": rejected == 0,
    }


def rigid_check(config, calibration, measurements):
    """Evaluate translation and orientation on independent keyed-pose conditions in the same world."""
    path = Path(measurements).resolve()
    data = json.loads(path.read_text())
    result, identities = {}, set()
    if not data["conditions"]:
        raise ValueError("Provide held-out motion conditions")
    for condition in data["conditions"]:
        label, side = condition["name"], condition["side"]
        profile = calibration["sides"][side]
        if not label or label in result or not condition["measurement_basis"]:
            raise ValueError("Name distinct conditions and describe each independent pose measurement")
        if any(condition[key] != profile[key] for key in ("sensor_id", "mount_id")):
            raise ValueError("Sensor or mount differs from the calibration")
        session = Session(path.parent / condition["session"])
        sha = bundle.digest(session.root / "mocopi.jsonl")
        validation_hashes = {row["sha256"] for row in profile["pivot"]["captures"]}
        validation_hashes.update(calibration.get("observation_sha256s", ()))
        if sha in identities or sha in validation_hashes or sha != condition["mocopi_sha256"]:
            raise ValueError("Each condition needs a separate capture not used in calibration")
        identities.add(sha)
        if (
            bundle.world_context(session) != calibration["world"]
            or session.meta["source"] != calibration["evidence"]
        ):
            raise ValueError("Rigid validation uses the same stable World and evidence class")
        bundle.check_sequence(session.motion)
        on_table = calibration.get("method") == "with_camera_table"
        if on_table:
            from .table_calibration import contact_from_tcp, known_table_pose

        known = transforms(
            [
                known_table_pose(calibration, row, side)
                if on_table and ("tcp_axes_along_table_xz" in row or "alignment_axes_along_table_xz" in row)
                else row["world_tcp_pose"]
                for row in condition["poses"]
            ]
        )
        wrist = np.asarray(
            [
                bundle.world_bones_at(
                    session, row["timestamp_s"], config["tracking"]["max_pair_dt_s"], [BONES[side]]
                )[0][BONES[side]]
                for row in condition["poses"]
            ]
        )
        if len({row["timestamp_s"] for row in condition["poses"]}) != len(wrist):
            raise ValueError("A condition requires distinct measured timestamps")
        fit = np.asarray(profile["source_from_tcp"])
        implied = np.array([inverse(source) @ target for source, target in zip(wrist, known, strict=True)])
        r = Rotation.from_matrix(implied[:, :3, :3])
        rotation_error = np.rad2deg((Rotation.from_matrix(fit[:3, :3]).inv() * r).magnitude())
        position_error = np.linalg.norm(implied[:, :3, 3] - fit[:3, 3], axis=1)
        predicted_base = np.asarray(calibration["robot_from_world"]) @ wrist @ fit
        base_errors, measured_base = [], []
        for row, predicted in zip(condition["poses"], predicted_base, strict=True):
            if "robot_point_m" in row:
                measured = np.asarray(row["robot_point_m"], dtype=float)
                if measured.shape != (3,) or not np.isfinite(measured).all():
                    raise ValueError("Measured base points must be finite XYZ")
                if on_table:
                    fit_points = np.asarray(calibration["registration"]["fit_robot_points_m"])
                    if np.any(np.linalg.norm(fit_points - measured, axis=1) < 1e-5):
                        raise ValueError(
                            "Use Base marks withheld from table registration for rigidity validation"
                        )
                    point = contact_from_tcp(predicted, profile)
                else:
                    point = predicted[:3, 3]
                measured_base.append(measured)
                base_errors.append(float(np.linalg.norm(measured - point)))
        if on_table and measured_base:
            points = np.asarray(measured_base)
            if len(points) < 3 or np.linalg.matrix_rank(points - points.mean(axis=0), tol=1e-4) < 2:
                raise ValueError(
                    "Table rigidity needs three noncollinear held-out Base contact points per condition"
                )
        limits = np.array([data["max_position_m"], data["max_orientation_deg"]], dtype=float)
        if not np.isfinite(limits).all() or (limits <= 0).any():
            raise ValueError("Choose positive rigidity tolerances before recording")
        result[label] = {
            "side": side,
            "mocopi_sha256": sha,
            "offset_translation_m": np.median(implied[:, :3, 3], axis=0).tolist(),
            "offset_quat_xyzw": r.mean().as_quat().tolist(),
            "position_error_m": errors(position_error),
            "orientation_error_deg": errors(rotation_error),
            "independent_robot_point_error_m": errors(base_errors) if base_errors else None,
            "passes": bool(
                position_error.max() <= limits[0]
                and rotation_error.max() <= limits[1]
                and (not base_errors or max(base_errors) <= calibration["registration"]["threshold_m"])
            ),
        }
    for side in {row["side"] for row in result.values()}:
        if sum(row["side"] == side for row in result.values()) < 2:
            raise ValueError(f"{side} needs two held-out conditions, such as neutral and changed grip")
    return {
        "calibration_id": calibration["calibration_id"],
        "evidence": calibration["evidence"],
        "passes": all(row["passes"] for row in result.values()),
        "conditions": result,
    }
