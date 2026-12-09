"""Multi-sensor timestamp alignment, causal interpolation/SLERP, dropped/duplicate detection, and sync audit."""

from __future__ import annotations

from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from .dataset.gripper_calibration import errors
from .imu.base import GripperImuSample


def causal_bracket(stamps: np.ndarray, query_s: float, max_age_s: float) -> tuple[int, int, float]:
    """Find causal samples <= query_s without peeking at future samples.

    If two samples exist <= query_s within ``max_age_s``, returns (i-1, i, 1.0) or latest sample
    so no future value is ever read.
    """
    idx = int(np.searchsorted(stamps, query_s, side="right")) - 1
    if idx < 0:
        raise ValueError("No causal sample available before target timestamp")
    age = float(query_s - stamps[idx])
    if age > max_age_s:
        raise ValueError(f"Latest causal sample age {age * 1000:.1f} ms exceeds {max_age_s * 1000:.1f} ms")
    return idx, idx, 0.0


def slerp_quat(q0_xyzw: np.ndarray, q1_xyzw: np.ndarray, alpha: float) -> np.ndarray:
    r0 = Rotation.from_quat(np.asarray(q0_xyzw, dtype=float))
    r1 = Rotation.from_quat(np.asarray(q1_xyzw, dtype=float))
    delta = (r0.inv() * r1).as_rotvec()
    return (r0 * Rotation.from_rotvec(float(alpha) * delta)).as_quat()


def interpolate_imu_at(
    samples: list[GripperImuSample],
    query_s: float,
    *,
    max_gap_s: float = 0.06,
    causal_only: bool = False,
    clock_offset_s: float = 0.0,
) -> GripperImuSample:
    """Interpolate (or causally hold) IMU measurement at query_s after applying clock_offset_s."""
    if not samples:
        raise ValueError("Empty IMU stream")
    stamps = np.asarray([s.timestamp_s + clock_offset_s for s in samples], dtype=float)
    if causal_only:
        idx, _, _ = causal_bracket(stamps, query_s, max_gap_s)
        s = samples[idx]
        return GripperImuSample(
            timestamp_s=query_s,
            side=s.side,
            accel_mps2=s.accel_mps2.copy() if s.accel_mps2 is not None else None,
            gyro_rads=s.gyro_rads.copy() if s.gyro_rads is not None else None,
            orientation_xyzw=s.orientation_xyzw.copy() if s.orientation_xyzw is not None else None,
            temperature_c=s.temperature_c,
            calibration_status=s.calibration_status,
            device_status=s.device_status,
            source_type=s.source_type,
        )

    pos = int(np.searchsorted(stamps, query_s))
    if pos == 0:
        if stamps[0] - query_s > max_gap_s:
            raise ValueError("Query precedes IMU stream beyond max_gap_s")
        s = samples[0]
        return GripperImuSample.from_dict({**s.to_dict(), "timestamp_s": query_s})
    if pos == len(stamps):
        if query_s - stamps[-1] > max_gap_s:
            raise ValueError("Query trails IMU stream beyond max_gap_s")
        s = samples[-1]
        return GripperImuSample.from_dict({**s.to_dict(), "timestamp_s": query_s})

    a, b = samples[pos - 1], samples[pos]
    ta, tb = stamps[pos - 1], stamps[pos]
    if max(query_s - ta, tb - query_s) > max_gap_s:
        raise ValueError("IMU stream has gap exceeding max_gap_s")
    alpha = float((query_s - ta) / max(tb - ta, 1e-9))
    accel = (
        (1.0 - alpha) * a.accel_mps2 + alpha * b.accel_mps2
        if a.accel_mps2 is not None and b.accel_mps2 is not None
        else None
    )
    gyro = (
        (1.0 - alpha) * a.gyro_rads + alpha * b.gyro_rads
        if a.gyro_rads is not None and b.gyro_rads is not None
        else None
    )
    orient = (
        slerp_quat(a.orientation_xyzw, b.orientation_xyzw, alpha)
        if a.orientation_xyzw is not None and b.orientation_xyzw is not None
        else None
    )
    return GripperImuSample(
        timestamp_s=query_s,
        side=a.side,
        accel_mps2=accel,
        gyro_rads=gyro,
        orientation_xyzw=orient,
        temperature_c=a.temperature_c,
        calibration_status=a.calibration_status,
        device_status=a.device_status,
        source_type=a.source_type,
    )


def audit_stream_timing(
    name: str,
    stamps: np.ndarray,
    grid_times: np.ndarray,
    *,
    nominal_hz: float,
    max_gap_s: float = 0.06,
    frame_ids: np.ndarray | None = None,
) -> dict[str, Any]:
    """Audit effective rate, dropped frames, duplicate assignments, and age against target grid."""
    t = np.asarray(stamps, dtype=float)
    if len(t) < 2:
        return {
            "stream": name,
            "samples": int(len(t)),
            "passes": False,
            "reason": f"{name} has fewer than 2 samples",
        }
    dt = np.diff(t)
    expected_dt = 1.0 / max(nominal_hz, 1.0)
    dropped_est = int(np.sum(np.maximum(0, np.rint(dt / expected_dt) - 1)))
    if frame_ids is not None and len(frame_ids) == len(t):
        fid_drops = int(np.sum(np.maximum(0, np.diff(frame_ids) - 1)))
    else:
        fid_drops = None

    nearest_idx = np.array([int(np.argmin(np.abs(t - g))) for g in grid_times], dtype=int)
    abs_offsets = np.abs(t[nearest_idx] - grid_times)
    duplicates = int(np.sum(np.diff(nearest_idx) == 0))
    dup_rate = float(duplicates / max(len(grid_times) - 1, 1))
    non_monotonic = int(np.count_nonzero(dt <= 0))
    age_violations = int(np.count_nonzero(abs_offsets > max_gap_s))
    passes = bool(non_monotonic == 0 and age_violations == 0 and abs_offsets.max() <= max_gap_s)

    return {
        "stream": name,
        "samples": int(len(t)),
        "effective_hz": float((len(t) - 1) / max(t[-1] - t[0], 1e-9)),
        "nominal_hz": float(nominal_hz),
        "interval_s": errors(dt),
        "grid_offset_s": errors(abs_offsets),
        "dropped_frames_est": dropped_est,
        "frame_id_drops": fid_drops,
        "duplicate_assignments": duplicates,
        "duplicate_rate": dup_rate,
        "non_monotonic_count": non_monotonic,
        "age_violations": age_violations,
        "max_gap_s": float(max_gap_s),
        "passes": passes,
    }


def validate_camera_imu_sync(
    camera_times: np.ndarray,
    imu_samples: list[GripperImuSample],
    *,
    clock_offset_s: float = 0.0,
    max_sync_s: float = 0.05,
) -> dict[str, Any]:
    """Verify Camera and IMU overlap and temporal alignment; fusion refuses unsynchronized streams."""
    if len(camera_times) < 2 or len(imu_samples) < 2:
        return {"passes": False, "reason": "Insufficient camera or IMU samples for synchronization"}
    camera_times = np.asarray(camera_times, dtype=float)
    imu_t = np.asarray([s.timestamp_s + clock_offset_s for s in imu_samples], dtype=float)
    for source, timestamps in (("Camera", camera_times), ("IMU", imu_t)):
        if not np.all(np.isfinite(timestamps)) or np.any(np.diff(timestamps) <= 0):
            return {"passes": False, "reason": f"{source} timestamps must be finite and strictly increasing"}
    overlap_start = max(float(camera_times[0]), float(imu_t[0]))
    overlap_end = min(float(camera_times[-1]), float(imu_t[-1]))
    if overlap_end <= overlap_start:
        return {
            "passes": False,
            "reason": "Camera and IMU intervals do not overlap (check clock_offset_s)",
            "camera_range": [float(camera_times[0]), float(camera_times[-1])],
            "imu_range": [float(imu_t[0]), float(imu_t[-1])],
        }
    after = np.searchsorted(imu_t, camera_times)
    before = np.clip(after - 1, 0, len(imu_t) - 1)
    after = np.minimum(after, len(imu_t) - 1)
    offsets = np.minimum(np.abs(imu_t[before] - camera_times), np.abs(imu_t[after] - camera_times))
    max_off = float(offsets.max())
    passes = bool(max_off <= max_sync_s)
    return {
        "passes": passes,
        "clock_offset_s": float(clock_offset_s),
        "max_sync_s": float(max_sync_s),
        "nearest_offset_s": errors(offsets),
        "reason": None if passes else f"Max Camera-IMU sync offset {max_off * 1000:.1f} ms > {max_sync_s * 1000:.1f} ms",
    }
