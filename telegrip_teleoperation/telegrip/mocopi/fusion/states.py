"""Tracking validity states and fused pose output contracts."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from typing import Any

import numpy as np

from ..geometry import validate_pose


class TrackingState(StrEnum):
    TRACKING_VALID = "Tracking Valid"
    IMU_PREDICTION_ONLY = "IMU Prediction Only"
    OCCLUDED = "Occluded"
    LOW_CONFIDENCE = "Low Confidence"
    TRACKING_LOST = "Tracking Lost"
    RECOVERED = "Recovered"


@dataclass
class FusedPoseState:
    timestamp_s: float
    side: str
    world_from_body: np.ndarray | None
    velocity_mps: np.ndarray
    gyro_bias_rads: np.ndarray
    accel_bias_mps2: np.ndarray
    covariance_6x6: np.ndarray  # [dp(3), dtheta(3)] covariance
    confidence: float
    state: TrackingState
    valid: bool
    occlusion_duration_s: float = 0.0
    recovery_jump_m: float = 0.0
    reprojection_rmse_px: float | None = None
    visible_marker_ids: list[int] = field(default_factory=list)
    mode: str = "eskf"

    def to_dict(self) -> dict[str, Any]:
        return {
            "timestamp_s": float(self.timestamp_s),
            "side": self.side,
            "world_from_body": validate_pose(self.world_from_body).tolist()
            if self.world_from_body is not None
            else None,
            "velocity_mps": self.velocity_mps.tolist(),
            "gyro_bias_rads": self.gyro_bias_rads.tolist(),
            "accel_bias_mps2": self.accel_bias_mps2.tolist(),
            "pos_std_m": np.sqrt(np.maximum(np.diag(self.covariance_6x6)[:3], 0.0)).tolist(),
            "rot_std_deg": np.rad2deg(np.sqrt(np.maximum(np.diag(self.covariance_6x6)[3:], 0.0))).tolist(),
            "confidence": float(self.confidence),
            "state": self.state.value,
            "valid": bool(self.valid),
            "occlusion_duration_s": float(self.occlusion_duration_s),
            "recovery_jump_m": float(self.recovery_jump_m),
            "reprojection_rmse_px": self.reprojection_rmse_px,
            "visible_marker_ids": list(self.visible_marker_ids),
            "mode": self.mode,
        }
