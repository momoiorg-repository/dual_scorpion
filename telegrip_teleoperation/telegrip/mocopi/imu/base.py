"""Gripper IMU contracts and capability declarations (no fabricated hardware streams)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Protocol

import numpy as np


@dataclass(frozen=True)
class ImuCapabilities:
    hardware_model: str
    transport: str  # "mocopi_udp" | "serial_uart" | "udp_json" | "recorded_file" | "fake" | "none"
    has_accel: bool
    has_gyro: bool
    has_orientation: bool
    has_temperature: bool
    nominal_hz: float
    timestamp_source: str
    notes: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "hardware_model": self.hardware_model,
            "transport": self.transport,
            "has_accel": self.has_accel,
            "has_gyro": self.has_gyro,
            "has_orientation": self.has_orientation,
            "has_temperature": self.has_temperature,
            "nominal_hz": float(self.nominal_hz),
            "timestamp_source": self.timestamp_source,
            "notes": self.notes,
        }


@dataclass
class GripperImuSample:
    timestamp_s: float
    side: str  # "left" | "right"
    accel_mps2: np.ndarray | None = None  # (3,) m/s^2 in IMU frame
    gyro_rads: np.ndarray | None = None  # (3,) rad/s in IMU frame
    orientation_xyzw: np.ndarray | None = None  # (4,) unit quaternion q_world_imu or q_ref_imu
    temperature_c: float | None = None
    calibration_status: str = "uncalibrated"
    device_status: str = "ok"
    source_type: str = "unknown"

    def validate(self) -> GripperImuSample:
        if not np.isfinite(self.timestamp_s):
            raise ValueError("IMU sample timestamp_s must be finite")
        if self.side not in ("left", "right"):
            raise ValueError(f"IMU side must be left/right, got {self.side!r}")
        for name, vec, shape in (
            ("accel_mps2", self.accel_mps2, (3,)),
            ("gyro_rads", self.gyro_rads, (3,)),
            ("orientation_xyzw", self.orientation_xyzw, (4,)),
        ):
            if vec is not None:
                arr = np.asarray(vec, dtype=float)
                if arr.shape != shape or not np.isfinite(arr).all():
                    raise ValueError(f"Invalid IMU {name}: {arr}")
        if self.orientation_xyzw is not None:
            norm = float(np.linalg.norm(self.orientation_xyzw))
            if norm < 1e-6:
                raise ValueError("Zero-norm IMU orientation quaternion")
            self.orientation_xyzw = np.asarray(self.orientation_xyzw, dtype=float) / norm
        return self

    def to_dict(self) -> dict[str, Any]:
        return {
            "timestamp_s": float(self.timestamp_s),
            "side": self.side,
            "accel_mps2": self.accel_mps2.tolist() if self.accel_mps2 is not None else None,
            "gyro_rads": self.gyro_rads.tolist() if self.gyro_rads is not None else None,
            "orientation_xyzw": self.orientation_xyzw.tolist() if self.orientation_xyzw is not None else None,
            "temperature_c": float(self.temperature_c) if self.temperature_c is not None else None,
            "calibration_status": self.calibration_status,
            "device_status": self.device_status,
            "source_type": self.source_type,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> GripperImuSample:
        return cls(
            timestamp_s=float(raw["timestamp_s"]),
            side=str(raw["side"]),
            accel_mps2=np.asarray(raw["accel_mps2"], dtype=float) if raw.get("accel_mps2") is not None else None,
            gyro_rads=np.asarray(raw["gyro_rads"], dtype=float) if raw.get("gyro_rads") is not None else None,
            orientation_xyzw=(
                np.asarray(raw["orientation_xyzw"], dtype=float)
                if raw.get("orientation_xyzw") is not None
                else None
            ),
            temperature_c=float(raw["temperature_c"]) if raw.get("temperature_c") is not None else None,
            calibration_status=str(raw.get("calibration_status", "unknown")),
            device_status=str(raw.get("device_status", "ok")),
            source_type=str(raw.get("source_type", "recorded")),
        ).validate()


class GripperImuSource(Protocol):
    side: str

    def capabilities(self) -> ImuCapabilities: ...
    def read_batch(self) -> list[GripperImuSample]: ...
    def close(self) -> None: ...


@dataclass
class ImuProbeResult:
    side: str
    connected: bool
    adapter_type: str
    capabilities: ImuCapabilities | None = None
    port_or_endpoint: str = ""
    error: str | None = None
    sample_preview: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "side": self.side,
            "connected": bool(self.connected),
            "adapter_type": self.adapter_type,
            "capabilities": self.capabilities.to_dict() if self.capabilities else None,
            "port_or_endpoint": self.port_or_endpoint,
            "error": self.error,
            "sample_preview": self.sample_preview,
        }
