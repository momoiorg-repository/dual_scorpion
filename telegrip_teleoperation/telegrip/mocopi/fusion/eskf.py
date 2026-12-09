"""Causal 15-state Error-State Kalman Filter (ESKF) for AprilTag + Gripper IMU fusion."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ..apriltag.pose_estimator import MultiMarkerEstimate
from ..geometry import pose, validate_pose
from ..imu.base import GripperImuSample
from ..imu.calibration import GRAVITY_MPS2, ImuCalibration
from .states import FusedPoseState, TrackingState


def _skew(v: np.ndarray) -> np.ndarray:
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=float)


@dataclass
class EskfConfig:
    max_imu_prediction_s: float = 0.45
    max_orientation_only_prediction_s: float = 0.25
    max_occlusion_s: float = 1.0
    max_imu_age_s: float = 0.06
    max_prediction_position_std_m: float = 0.05
    max_prediction_orientation_std_deg: float = 20.0
    velocity_damping_tau_s: float = 0.25
    mahalanobis_gate_chi2: float = 35.0
    recovery_blend_steps: int = 4
    gyro_noise_rads: float = 0.015
    accel_noise_mps2: float = 0.15
    gyro_bias_rw: float = 1e-4
    accel_bias_rw: float = 5e-4
    base_tag_pos_std_m: float = 0.0025
    base_tag_rot_std_rad: float = np.deg2rad(1.2)


class GripperESKF:
    """Causal ESKF fusing AprilTag 6DoF body poses with 6-axis or orientation-only IMU."""

    def __init__(
        self,
        side: str,
        *,
        imu_calibration: ImuCalibration | None = None,
        config: EskfConfig | None = None,
    ):
        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self.side = side
        self.cfg = config or EskfConfig()
        self.imu_cal = imu_calibration

        self.initialized = False
        self.p = np.zeros(3, dtype=float)
        self.v = np.zeros(3, dtype=float)
        self.r = np.eye(3, dtype=float)  # R_world_body
        self.b_g = (
            imu_calibration.gyro_bias_rads.copy() if imu_calibration is not None else np.zeros(3, dtype=float)
        )
        self.b_a = (
            imu_calibration.accel_bias_mps2.copy() if imu_calibration is not None else np.zeros(3, dtype=float)
        )
        self.r_body_imu = (
            imu_calibration.body_from_imu[:3, :3].copy() if imu_calibration is not None else np.eye(3, dtype=float)
        )
        self.imu_position_body_m = imu_calibration.body_from_imu[:3, 3].copy() if imu_calibration is not None else np.zeros(3)
        self.last_gyro_body = None
        self.last_imu_t = None
        self.angular_accel_body = np.zeros(3)
        self.P = np.eye(15, dtype=float) * 1e-2

        self.last_t: float | None = None
        self.last_tag_t: float | None = None
        self.last_imu_orient: Rotation | None = None
        self.was_occluded = False
        self.recovery_remaining = 0
        self.last_recovery_jump_m = 0.0
        self.last_reproj_px: float | None = None
        self.last_visible_ids: list[int] = []
        self.last_tag_confidence = 0.0

    def _current_occlusion_s(self, timestamp_s: float) -> float:
        if self.last_tag_t is None:
            return float("inf")
        return max(0.0, float(timestamp_s - self.last_tag_t))

    def predict_imu(self, sample: GripperImuSample) -> None:
        """Propagate nominal state and error covariance forward using an IMU measurement."""
        if sample.side != self.side:
            raise ValueError(f"Expected {self.side} IMU sample, got {sample.side}")
        imu_dt = sample.timestamp_s - self.last_imu_t if self.last_imu_t is not None else 0.0
        self.last_imu_t = sample.timestamp_s
        if not self.initialized or self.last_t is None:
            self.last_t = sample.timestamp_s
            if sample.orientation_xyzw is not None:
                self.last_imu_orient = Rotation.from_quat(sample.orientation_xyzw)
            return
        dt = float(sample.timestamp_s - self.last_t)
        if dt <= 1e-6:
            return
        if dt > 0.25:
            # Cap single integration step if a burst dropped
            dt = 0.25
        self.last_t = sample.timestamp_s

        occ_s = self._current_occlusion_s(sample.timestamp_s)
        has_6axis = sample.accel_mps2 is not None and sample.gyro_rads is not None

        if has_6axis:
            if occ_s > self.cfg.max_imu_prediction_s:
                # Halt blind double-integration drift past bounded IMU prediction window
                self.v *= np.exp(-dt / max(self.cfg.velocity_damping_tau_s, 1e-3))
                self.P[:6, :6] += np.eye(6) * (dt * 0.05)
                return
            omega_imu = np.asarray(sample.gyro_rads, dtype=float) - self.b_g
            omega_body = self.r_body_imu @ omega_imu
            drot = Rotation.from_rotvec(omega_body * dt).as_matrix()
            r_mid = self.r @ Rotation.from_rotvec(0.5 * omega_body * dt).as_matrix()

            acc_imu = np.asarray(sample.accel_mps2, dtype=float) - self.b_a
            acc_body = self.r_body_imu @ acc_imu
            if np.any(self.imu_position_body_m):
                if self.last_gyro_body is not None and 1e-4 < imu_dt <= self.cfg.max_imu_age_s:
                    blend = imu_dt / (imu_dt + 0.025)
                    derivative = (omega_body - self.last_gyro_body) / imu_dt
                    self.angular_accel_body = (1 - blend) * self.angular_accel_body + blend * derivative
                else:
                    self.angular_accel_body.fill(0.0)
                acc_body -= np.cross(self.angular_accel_body, self.imu_position_body_m)
                acc_body -= np.cross(omega_body, np.cross(omega_body, self.imu_position_body_m))
            self.last_gyro_body = omega_body
            a_world = r_mid @ acc_body + np.array([0.0, 0.0, -GRAVITY_MPS2], dtype=float)

            self.p = self.p + self.v * dt + 0.5 * a_world * (dt**2)
            self.v = self.v + a_world * dt
            # Mild velocity damping during occlusion prevents runaway quadratic drift
            if occ_s > 0.05:
                self.v *= np.exp(-dt / max(self.cfg.velocity_damping_tau_s * 2.0, 1e-3))
            self.r = validate_pose(pose([0, 0, 0], Rotation.from_matrix(self.r @ drot).as_quat()))[:3, :3]

            # Error-state Jacobian F_x (15x15: dp, dv, dtheta, db_g, db_a)
            transition = np.eye(15, dtype=float)
            transition[0:3, 3:6] = np.eye(3) * dt
            transition[3:6, 6:9] = -self.r @ _skew(acc_body) * dt
            transition[3:6, 12:15] = -self.r @ self.r_body_imu * dt
            transition[6:9, 6:9] = drot.T
            transition[6:9, 9:12] = -self.r_body_imu * dt

            process_noise = np.zeros((15, 15), dtype=float)
            process_noise[3:6, 3:6] = np.eye(3) * ((self.cfg.accel_noise_mps2 * dt) ** 2 + 1e-6)
            process_noise[6:9, 6:9] = np.eye(3) * ((self.cfg.gyro_noise_rads * dt) ** 2 + 1e-7)
            process_noise[9:12, 9:12] = np.eye(3) * (self.cfg.gyro_bias_rw * dt)
            process_noise[12:15, 12:15] = np.eye(3) * (self.cfg.accel_bias_rw * dt)
            self.P = transition @ self.P @ transition.T + process_noise
        elif sample.orientation_xyzw is not None:
            # Orientation-only IMU (e.g. mocopi wrist sensor): propagate orientation delta + damped velocity
            cur_q = Rotation.from_quat(sample.orientation_xyzw)
            if self.last_imu_orient is not None:
                d_imu = (self.last_imu_orient.inv() * cur_q).as_matrix()
                d_body = self.r_body_imu @ d_imu @ self.r_body_imu.T
                self.r = validate_pose(pose([0, 0, 0], Rotation.from_matrix(self.r @ d_body).as_quat()))[:3, :3]
            self.last_imu_orient = cur_q
            if occ_s <= self.cfg.max_orientation_only_prediction_s:
                self.p = self.p + self.v * dt
            self.v *= np.exp(-dt / max(self.cfg.velocity_damping_tau_s, 1e-3))
            process_noise = np.zeros((15, 15), dtype=float)
            process_noise[0:3, 0:3] = np.eye(3) * (0.04 * dt) ** 2
            process_noise[3:6, 3:6] = np.eye(3) * (0.15 * dt) ** 2
            process_noise[6:9, 6:9] = np.eye(3) * (np.deg2rad(1.5) * dt) ** 2
            transition = np.eye(15, dtype=float)
            transition[0:3, 3:6] = np.eye(3) * dt
            self.P = transition @ self.P @ transition.T + process_noise

    def predict_kinematic(self, timestamp_s: float) -> None:
        """Advance state smoothly to timestamp_s when no IMU sample arrived."""
        if not self.initialized or self.last_t is None:
            return
        dt = float(timestamp_s - self.last_t)
        if dt <= 1e-6:
            return
        dt = min(dt, 0.25)
        self.last_t = timestamp_s
        occ_s = self._current_occlusion_s(timestamp_s)
        if occ_s <= self.cfg.max_orientation_only_prediction_s:
            self.p = self.p + self.v * dt
        self.v *= np.exp(-dt / max(self.cfg.velocity_damping_tau_s, 1e-3))
        transition = np.eye(15, dtype=float)
        transition[0:3, 3:6] = np.eye(3) * dt
        process_noise = np.zeros((15, 15), dtype=float)
        process_noise[0:3, 0:3] = np.eye(3) * (0.05 * dt) ** 2
        process_noise[3:6, 3:6] = np.eye(3) * (0.20 * dt) ** 2
        process_noise[6:9, 6:9] = np.eye(3) * (np.deg2rad(2.5) * dt) ** 2
        self.P = transition @ self.P @ transition.T + process_noise

    def update_apriltag(self, estimate: MultiMarkerEstimate, timestamp_s: float) -> FusedPoseState:
        """Process a frame (with or without detected AprilTags) and return current FusedPoseState."""
        if self.initialized and self.last_t is not None and timestamp_s > self.last_t:
            self.predict_kinematic(timestamp_s)

        if not estimate.detected or estimate.world_from_body is None:
            if self.initialized:
                self.was_occluded = True
            return self.snapshot(timestamp_s, estimate)

        z_tf = validate_pose(estimate.world_from_body)
        z_p = z_tf[:3, 3]
        z_r = z_tf[:3, :3]

        if not self.initialized or self._current_occlusion_s(timestamp_s) > self.cfg.max_occlusion_s:
            self.initialized = True
            self.p = z_p.copy()
            self.v = np.zeros(3, dtype=float)
            self.r = z_r.copy()
            self.P = np.eye(15, dtype=float) * 1e-3
            self.P[9:15, 9:15] = np.eye(6) * 1e-4
            self.last_t = timestamp_s
            self.last_tag_t = timestamp_s
            self.last_visible_ids = list(estimate.visible_marker_ids)
            self.last_reproj_px = estimate.reprojection_rmse_px
            self.last_tag_confidence = estimate.confidence
            if self.was_occluded:
                self.recovery_remaining = self.cfg.recovery_blend_steps
                self.was_occluded = False
            return self.snapshot(timestamp_s, estimate)

        # Measurement covariance scaled by tag confidence & reprojection error
        conf = max(estimate.confidence, 0.15)
        sig_p = self.cfg.base_tag_pos_std_m / conf
        sig_r = self.cfg.base_tag_rot_std_rad / conf
        if estimate.single_marker_ambiguous:
            sig_r *= 3.0
            sig_p *= 2.0
        measurement_noise = np.diag([sig_p**2] * 3 + [sig_r**2] * 3)

        measurement_jacobian = np.zeros((6, 15), dtype=float)
        measurement_jacobian[0:3, 0:3] = np.eye(3)
        measurement_jacobian[3:6, 6:9] = np.eye(3)

        err_p = z_p - self.p
        err_r = Rotation.from_matrix(self.r.T @ z_r).as_rotvec()
        innov = np.r_[err_p, err_r]

        innovation_covariance = measurement_jacobian @ self.P @ measurement_jacobian.T + measurement_noise
        mahalanobis = float(innov @ np.linalg.solve(innovation_covariance, innov))
        # Allow re-acquisition after occlusion, otherwise reject sudden single-marker glitches
        if not self.was_occluded and mahalanobis > self.cfg.mahalanobis_gate_chi2 and len(estimate.visible_marker_ids) == 1:
            return self.snapshot(timestamp_s, estimate, rejected_outlier=True)

        prev_p = self.p.copy()
        kalman_gain = self.P @ measurement_jacobian.T @ np.linalg.inv(innovation_covariance)
        dx = kalman_gain @ innov

        # Smooth recovery step limiting if re-acquiring after occlusion
        if self.was_occluded and self.cfg.recovery_blend_steps > 1:
            self.recovery_remaining = self.cfg.recovery_blend_steps
            self.was_occluded = False

        if self.recovery_remaining > 0:
            blend = 1.0 / float(self.recovery_remaining)
            dx[:9] *= max(blend, 0.35)
            self.recovery_remaining -= 1

        self.p = self.p + dx[0:3]
        self.v = self.v + dx[3:6]
        self.r = validate_pose(pose([0, 0, 0], Rotation.from_matrix(self.r @ Rotation.from_rotvec(dx[6:9]).as_matrix()).as_quat()))[:3, :3]
        self.b_g = np.clip(self.b_g + dx[9:12], -0.25, 0.25)
        self.b_a = np.clip(self.b_a + dx[12:15], -1.5, 1.5)

        posterior_projection = np.eye(15) - kalman_gain @ measurement_jacobian
        self.P = posterior_projection @ self.P @ posterior_projection.T + kalman_gain @ measurement_noise @ kalman_gain.T
        # Reset Jacobian projection attitude_reset for attitude error
        attitude_reset = np.eye(15, dtype=float)
        attitude_reset[6:9, 6:9] = np.eye(3) - 0.5 * _skew(dx[6:9])
        self.P = attitude_reset @ self.P @ attitude_reset.T

        dt_tag = max(timestamp_s - (self.last_tag_t or timestamp_s), 1e-3)
        if np.linalg.norm(self.v) < 1e-5 and dt_tag > 0:
            self.v = 0.5 * (z_p - prev_p) / dt_tag

        self.last_recovery_jump_m = float(np.linalg.norm(self.p - prev_p))
        self.last_t = timestamp_s
        self.last_tag_t = timestamp_s
        self.last_visible_ids = list(estimate.visible_marker_ids)
        self.last_reproj_px = estimate.reprojection_rmse_px
        self.last_tag_confidence = estimate.confidence
        return self.snapshot(timestamp_s, estimate)

    def snapshot(
        self,
        timestamp_s: float,
        estimate: MultiMarkerEstimate | None = None,
        *,
        rejected_outlier: bool = False,
    ) -> FusedPoseState:
        occ_s = self._current_occlusion_s(timestamp_s)
        cov6 = np.zeros((6, 6), dtype=float)
        cov6[:3, :3] = self.P[0:3, 0:3]
        cov6[3:6, 3:6] = self.P[6:9, 6:9]
        cov6[:3, 3:6] = self.P[0:3, 6:9]
        cov6[3:6, :3] = self.P[6:9, 0:3]

        if not self.initialized or occ_s > self.cfg.max_occlusion_s:
            return FusedPoseState(
                timestamp_s=float(timestamp_s),
                side=self.side,
                world_from_body=None,
                velocity_mps=np.zeros(3, dtype=float),
                gyro_bias_rads=self.b_g.copy(),
                accel_bias_mps2=self.b_a.copy(),
                covariance_6x6=cov6,
                confidence=0.0,
                state=TrackingState.TRACKING_LOST,
                valid=False,
                occlusion_duration_s=occ_s if np.isfinite(occ_s) else 0.0,
                visible_marker_ids=[],
                mode="eskf_causal",
            )

        tf = np.eye(4, dtype=float)
        tf[:3, :3] = self.r
        tf[:3, 3] = self.p

        if estimate is not None and estimate.detected and not rejected_outlier:
            if self.recovery_remaining > 0:
                state = TrackingState.RECOVERED
            elif estimate.single_marker_ambiguous or estimate.confidence < 0.45:
                state = TrackingState.LOW_CONFIDENCE
            else:
                state = TrackingState.TRACKING_VALID
            conf = float(estimate.confidence)
        elif (occ_s <= self.cfg.max_imu_prediction_s and self.last_imu_t is not None
              and timestamp_s - self.last_imu_t <= self.cfg.max_imu_age_s
              and np.sqrt(np.diag(cov6[:3, :3])).max() <= self.cfg.max_prediction_position_std_m
              and np.rad2deg(np.sqrt(np.diag(cov6[3:, 3:])).max()) <= self.cfg.max_prediction_orientation_std_deg):
            state = TrackingState.IMU_PREDICTION_ONLY
            conf = float(max(0.15, self.last_tag_confidence * np.exp(-occ_s / max(self.cfg.max_imu_prediction_s, 0.1))))
        else:
            state = TrackingState.OCCLUDED
            conf = float(max(0.05, 0.25 * np.exp(-occ_s / max(self.cfg.max_occlusion_s, 0.1))))

        return FusedPoseState(
            timestamp_s=float(timestamp_s),
            side=self.side,
            world_from_body=tf,
            velocity_mps=self.v.copy(),
            gyro_bias_rads=self.b_g.copy(),
            accel_bias_mps2=self.b_a.copy(),
            covariance_6x6=cov6,
            confidence=conf,
            state=state,
            valid=state not in (TrackingState.TRACKING_LOST, TrackingState.OCCLUDED),
            occlusion_duration_s=occ_s,
            recovery_jump_m=self.last_recovery_jump_m,
            reprojection_rmse_px=estimate.reprojection_rmse_px if estimate else self.last_reproj_px,
            visible_marker_ids=estimate.visible_marker_ids if (estimate and not rejected_outlier) else [],
            mode="eskf_causal",
        )
