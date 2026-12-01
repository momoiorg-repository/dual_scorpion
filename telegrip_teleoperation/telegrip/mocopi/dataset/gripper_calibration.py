"""Handheld fixed-TCP calibration. All rigid transforms map child to parent."""

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry import pose, validate_pose

SCHEMA = "dual_scorpion.human_gripper.calibration.v1"
SIDES = ("left", "right")
BONES = {"left": "14", "right": "18"}


def errors(values):
    values = np.asarray(values, dtype=float)
    return {
        "samples": len(values),
        "rmse": float(np.sqrt(np.mean(values**2))),
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
    }


def transforms(rows, minimum=3):
    """Accept SE(3) matrices or xyz metres + xyzw. Invalid input fails explicitly."""
    parsed = []
    for index, row in enumerate(rows):
        try:
            a = np.asarray(row, dtype=float)
            parsed.append(pose(a[:3], a[3:]) if a.shape == (7,) else validate_pose(a))
        except (ValueError, TypeError) as exc:
            raise ValueError(f"Invalid pose at sample {index}") from exc
    if len(parsed) < minimum:
        raise ValueError(f"Need at least {minimum} samples")
    return np.stack(parsed)


def _pivot_design(samples):
    r = samples[:, :3, :3]
    return np.concatenate((r, -np.broadcast_to(np.eye(3), r.shape)), axis=2).reshape(-1, 6)


def _pivot_linear(samples, max_condition):
    design = _pivot_design(samples)
    answer, _, rank, singular = np.linalg.lstsq(design, -samples[:, :3, 3].ravel(), rcond=None)
    condition = singular[0] / singular[-1] if singular[-1] > 0 else np.inf
    if rank != 6 or condition > max_condition:
        raise ValueError(
            f"Pivot motion lacks independent rotation axes (rank {rank}, condition {condition:.3g})"
        )
    return answer, {"rank": int(rank), "singular_values": singular.tolist(), "condition": float(condition)}


def _tip(samples, offset):
    return samples[:, :3, 3] + samples[:, :3, :3] @ offset


def _rotation_span(samples):
    center = Rotation.from_matrix(samples[:, :3, :3]).mean()
    relative = (center.inv() * Rotation.from_matrix(samples[:, :3, :3])).as_rotvec()
    return np.linalg.svd(relative, compute_uv=False) / np.sqrt(len(relative))


def _pivot_metrics(samples, offset, anchor=None):
    points = _tip(samples, offset)
    center = points.mean(axis=0)
    return {
        "dispersion_m": errors(np.linalg.norm(points - center, axis=1)),
        "fixed_point_error_m": errors(np.linalg.norm(points - anchor, axis=1))
        if anchor is not None
        else None,
        "center_m": center.tolist(),
    }


def fit_pivot(
    fit, validation, *, inlier_m=0.01, max_condition=40, max_validation_p95_m=0.015, cad_offset=None
):
    """Deterministic consensus fit, then test on a separate sweep at the same stationary fixture."""
    fit, validation = transforms(fit, 12), transforms(validation, 8)
    thresholds = np.array([inlier_m, max_condition, max_validation_p95_m])
    if not np.isfinite(thresholds).all() or np.any(thresholds <= 0):
        raise ValueError("Pivot thresholds must be positive and finite")
    rng = np.random.default_rng(0)
    candidates = [fit] + [fit[rng.choice(len(fit), 6, replace=False)] for _ in range(128)]
    best = None
    for candidate in candidates:
        try:
            estimate, _ = _pivot_linear(candidate, max_condition)
        except ValueError:
            continue
        residual = np.linalg.norm(_tip(fit, estimate[:3]) - estimate[3:], axis=1)
        keep = residual <= inlier_m
        score = (int(keep.sum()), -float(np.median(residual)))
        if best is None or score > best[0]:
            best = score, keep
    if best is None or best[0][0] < max(12, int(np.ceil(0.7 * len(fit)))):
        raise ValueError(
            "No well-conditioned stationary pivot consensus. Add multi-axis motion and check fixture/reset."
        )
    accepted = fit[best[1]]
    estimate, design = _pivot_linear(accepted, max_condition)
    offset, anchor = estimate[:3], estimate[3:]
    validation_offset, validation_design = _pivot_linear(validation, max_condition)
    span = _rotation_span(accepted)
    validation_span = _rotation_span(validation)
    checks = _pivot_metrics(validation, offset, anchor)
    repeatability = float(np.linalg.norm(offset - validation_offset[:3]))
    second_axis = np.rad2deg(min(span[1], validation_span[1]))
    p95 = checks["fixed_point_error_m"]["p95"]
    failures = []
    if second_axis < 4:
        failures.append(
            f"second rotation axis spread {second_axis:.2f} deg < 4 deg; add sideways and forward tilts"
        )
    if p95 > max_validation_p95_m:
        failures.append(
            f"fixed contact P95 {p95 * 1000:.2f} mm > {max_validation_p95_m * 1000:.2f} mm; check sliding"
        )
    if repeatability > max_validation_p95_m:
        failures.append(
            f"contact offset changed by {repeatability * 1000:.2f} mm; check the grip, mount and World reset"
        )
    if failures:
        raise ValueError("Pivot failed independent validation: " + " | ".join(failures))
    comparisons = {"uncorrected": _pivot_metrics(validation, np.zeros(3)), "pivot": checks}
    if cad_offset is not None:
        cad = np.asarray(cad_offset, dtype=float)
        if cad.shape != (3,) or not np.isfinite(cad).all():
            raise ValueError("CAD offset must be a finite xyz vector in metres")
        comparisons["cad"] = _pivot_metrics(validation, cad)
    return {
        **design,
        "validation_design": validation_design,
        "offset_m": offset.tolist(),
        "fixed_point_m": anchor.tolist(),
        "orientation_spread_rad": span.tolist(),
        "validation_orientation_spread_rad": validation_span.tolist(),
        "fit": _pivot_metrics(accepted, offset, anchor),
        "rejected": len(fit) - len(accepted),
        "repeatability_m": repeatability,
        "validation": comparisons,
        "inlier_threshold_m": inlier_m,
        "validation_threshold_m": max_validation_p95_m,
    }


def fit_orientation(source, target, check_source, check_target, *, max_error_deg):
    """Fit R_source_tcp from independently known, fully keyed fixture orientations."""
    source, target = transforms(source), transforms(target)
    a, b = transforms(check_source, 2), transforms(check_target, 2)
    if len(source) != len(target) or len(a) != len(b):
        raise ValueError("Source and known target orientation samples must be paired")
    if min(_rotation_span(source)[1], _rotation_span(a)[0]) < np.deg2rad(4):
        raise ValueError("Use multiple keyed fixture orientations")
    offsets = Rotation.from_matrix(source[:, :3, :3].transpose(0, 2, 1) @ target[:, :3, :3])
    result = offsets.mean()

    def residual(x, y):
        relative = Rotation.from_matrix(x[:, :3, :3] @ result.as_matrix()).inv()
        return errors(np.rad2deg((relative * Rotation.from_matrix(y[:, :3, :3])).magnitude()))

    fit, check = residual(source, target), residual(a, b)
    if not np.isfinite(max_error_deg) or max_error_deg <= 0 or max(fit["p95"], check["p95"]) > max_error_deg:
        raise ValueError("Keyed orientation calibration failed fit or validation limit")
    return result.as_matrix(), {"fit_deg": fit, "validation_deg": check, "threshold_deg": max_error_deg}


def fit_registration(source, target, check_source, check_target, *, max_error_m):
    """Proper rigid Kabsch registration of paired robot-base and source-world points."""
    arrays = [np.asarray(points, dtype=float) for points in (source, target, check_source, check_target)]
    for points in arrays:
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError("Registration points must be finite Nx3 metres")
    a, b, c, d = arrays
    if a.shape != b.shape or c.shape != d.shape or len(a) < 3 or len(c) < 2:
        raise ValueError("Need >=3 paired fit points and >=2 withheld paired points")
    if np.min(np.linalg.norm(a[:, None] - c[None, :], axis=2)) < 1e-5:
        raise ValueError("Withheld registration points must be distinct from fit points")
    x, y = a - a.mean(axis=0), b - b.mean(axis=0)
    u, spectrum, vt = np.linalg.svd(x.T @ y)
    if spectrum[0] < 1e-8 or spectrum[1] / spectrum[0] < 0.01:
        raise ValueError("Registration points are collinear or poorly spread")
    fix = np.diag([1.0, 1.0, np.linalg.det(vt.T @ u.T)])
    r = vt.T @ fix @ u.T
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, b.mean(axis=0) - r @ a.mean(axis=0)
    fit, check = (errors(np.linalg.norm(p @ r.T + t[:3, 3] - q, axis=1)) for p, q in ((a, b), (c, d)))
    if not np.isfinite(max_error_m) or max_error_m <= 0 or max(fit["p95"], check["p95"]) > max_error_m:
        raise ValueError(
            "Rigid registration failed fit or independent validation. Check units, reflection and drift."
        )
    return t, {
        "fit_m": fit,
        "validation_m": check,
        "singular_values": spectrum.tolist(),
        "rank": int(np.linalg.matrix_rank(x.T @ y)),
        "threshold_m": max_error_m,
    }


def _curve(value):
    points = np.asarray(value, dtype=float)
    if points.ndim != 2 or points.shape[0] < 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("Angle curve must be finite pairs")
    points = points[np.argsort(points[:, 0])]
    dy = np.diff(points[:, 1])
    if not (np.diff(points[:, 0]) > 0).all() or not ((dy > 0).all() or (dy < 0).all()):
        raise ValueError("Angle curve must be strictly monotonic")
    return points


def _interpolate(curve, value):
    if not np.isfinite(value) or not curve[0, 0] <= value <= curve[-1, 0]:
        raise ValueError("Gripper sample is outside the measured range")
    return float(np.interp(value, curve[:, 0], curve[:, 1]))


def map_gripper(mapping, count):
    """Convert raw human encoder count -> physical aperture angle -> robot CAD joint degrees."""
    human = _curve(mapping["human_count_to_angle_deg"])
    robot = _curve(mapping["angle_to_robot_joint_deg"])
    physical = _interpolate(human, count)
    joint = _interpolate(robot, physical)
    limits = np.asarray(mapping["safe_robot_joint_deg"], dtype=float)
    if limits.shape != (2,) or not np.isfinite(limits).all() or not limits[0] <= joint <= limits[1]:
        raise ValueError("Requested angle exceeds measured safe gripper limits")
    return physical, joint


def interval(stamps, when, gap):
    """Find surrounding monotonic samples. Forbid extrapolation and long gaps."""
    i = int(np.searchsorted(stamps, when))
    if i < len(stamps) and np.isclose(stamps[i], when, rtol=0, atol=1e-9):
        return i, i, 0.0
    if i > 0 and np.isclose(stamps[i - 1], when, rtol=0, atol=1e-9):
        return i - 1, i - 1, 0.0
    if i == 0 or i == len(stamps) or max(when - stamps[i - 1], stamps[i] - when) > gap:
        raise ValueError("No synchronized neighboring samples")
    return i - 1, i, (when - stamps[i - 1]) / (stamps[i] - stamps[i - 1])


def interpolate_pose(first, second, alpha):
    """Linear translation and shortest-geodesic rotation (quaternion SLERP)."""
    a, b = validate_pose(first), validate_pose(second)
    rotation = Rotation.from_matrix(a[:3, :3])
    delta = (rotation.inv() * Rotation.from_matrix(b[:3, :3])).as_rotvec()
    return pose(
        (1 - alpha) * a[:3, 3] + alpha * b[:3, 3], (rotation * Rotation.from_rotvec(alpha * delta)).as_quat()
    )
