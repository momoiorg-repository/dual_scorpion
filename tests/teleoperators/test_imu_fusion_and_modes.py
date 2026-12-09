"""Tests for Phases 5, 6, 7, 9: IMU calibration, ESKF, offline smoothing, sync, and Tracking Modes."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from telegrip.mocopi.apriltag.board_config import build_default_cad_marker_config
from telegrip.mocopi.apriltag.pose_estimator import MultiMarkerEstimate
from telegrip.mocopi.calibration_vision import (
    CameraIntrinsics,
    HeadCameraExtrinsic,
    register_robot_base_from_table_layout,
)
from telegrip.mocopi.fusion import EskfConfig, GripperESKF, TrackingState, smooth_episode_trajectory
from telegrip.mocopi.geometry import inverse, pose
from telegrip.mocopi.imu import (
    GripperImuSample,
    MocopiOrientationImuAdapter,
    calibrate_imu_extrinsic_and_clock,
    calibrate_stationary_imu,
    evaluate_imu_orientation_and_magnetic_interference,
    probe_imu_status,
)
from telegrip.mocopi.sync import audit_stream_timing, interpolate_imu_at, validate_camera_imu_sync
from telegrip.mocopi.tracking_modes import (
    TRACKING_MODES,
    TrackingPrerequisites,
    check_tracking_mode_availability,
    run_tracking_pipeline,
)


def _simulate_6axis_trajectory(
    duration_s: float = 3.0,
    tag_hz: float = 30.0,
    imu_hz: float = 120.0,
    *,
    gyro_bias: np.ndarray | None = None,
    accel_bias: np.ndarray | None = None,
    r_body_imu: np.ndarray | None = None,
    clock_offset_s: float = 0.0,
    occlude_window_s: tuple[float, float] | None = None,
):
    bg = np.array([0.015, -0.012, 0.008]) if gyro_bias is None else np.asarray(gyro_bias, dtype=float)
    ba = np.array([0.06, -0.04, 0.08]) if accel_bias is None else np.asarray(accel_bias, dtype=float)
    r_bi = Rotation.from_euler("xyz", [90.0, 0.0, 0.0], degrees=True).as_matrix() if r_body_imu is None else r_body_imu
    r_ib = r_bi.T

    def gt_state(t: float):
        # Smooth pick-and-place arc: 200mm X translation, 120mm Y, 50mm Z lift + multi-axis rotation
        p = np.array([-0.10 + 0.07 * t, 0.15 + 0.04 * np.sin(2.0 * t), 0.10 + 0.03 * np.sin(np.pi * t / duration_s)])
        v = np.array([0.07, 0.08 * np.cos(2.0 * t), 0.03 * (np.pi / duration_s) * np.cos(np.pi * t / duration_s)])
        a = np.array([0.0, -0.16 * np.sin(2.0 * t), -0.03 * (np.pi / duration_s) ** 2 * np.sin(np.pi * t / duration_s)])
        # Multi-axis rotation
        eul = np.array([25.0 * np.sin(2.1 * t), 20.0 * np.cos(1.7 * t), 30.0 * np.sin(1.3 * t)])
        rot = Rotation.from_euler("xyz", eul, degrees=True).as_matrix()
        # Numerical omega in body frame
        dt_eps = 1e-4
        eul2 = np.array([25.0 * np.sin(2.1 * (t + dt_eps)), 20.0 * np.cos(1.7 * (t + dt_eps)), 30.0 * np.sin(1.3 * (t + dt_eps))])
        rot2 = Rotation.from_euler("xyz", eul2, degrees=True).as_matrix()
        omega_body = Rotation.from_matrix(rot.T @ rot2).as_rotvec() / dt_eps
        return p, v, a, rot, omega_body

    # Stationary pre-roll (0.5 s) for bias calibration
    stationary_samples = []
    for i in range(60):
        t = -0.5 + i / imu_hz
        r_stat = np.eye(3)
        acc_imu = r_ib @ (r_stat.T @ np.array([0.0, 0.0, 9.80665])) + ba
        gyro_imu = bg
        stationary_samples.append(
            GripperImuSample(t - clock_offset_s, "left", accel_mps2=acc_imu, gyro_rads=gyro_imu, orientation_xyzw=Rotation.from_matrix(r_stat @ r_bi).as_quat())
        )

    # Dynamic IMU samples (t in [0, duration_s])
    imu_t = np.arange(0.0, duration_s + 1e-9, 1.0 / imu_hz)
    imu_samples = []
    for t in imu_t:
        p, v, a, rot, omega_body = gt_state(float(t))
        acc_world = a + np.array([0.0, 0.0, 9.80665])
        acc_imu = r_ib @ (rot.T @ acc_world) + ba
        gyro_imu = r_ib @ omega_body + bg
        q_world_imu = Rotation.from_matrix(rot @ r_bi).as_quat()
        imu_samples.append(
            GripperImuSample(
                float(t) - clock_offset_s,
                "left",
                accel_mps2=acc_imu,
                gyro_rads=gyro_imu,
                orientation_xyzw=q_world_imu,
                source_type="fake",
            )
        )

    # AprilTag samples
    tag_t = np.arange(0.0, duration_s + 1e-9, 1.0 / tag_hz)
    tag_ests = []
    gt_poses = []
    for t in tag_t:
        p, _, _, rot, _ = gt_state(float(t))
        tf = np.eye(4)
        tf[:3, :3] = rot
        tf[:3, 3] = p
        gt_poses.append(tf)
        occluded = occlude_window_s is not None and occlude_window_s[0] <= t <= occlude_window_s[1]
        if occluded:
            tag_ests.append(
                MultiMarkerEstimate("left", False, None, None, None, 0.0, status="no_markers_detected")
            )
        else:
            tag_ests.append(
                MultiMarkerEstimate(
                    "left",
                    True,
                    tf,
                    tf,
                    0.3,
                    0.92,
                    visible_marker_ids=[0, 2, 3],
                    status="ok_multi_marker",
                )
            )
    return stationary_samples, imu_samples, tag_t, tag_ests, gt_poses, r_bi, bg, ba


def test_mocopi_orientation_adapter_does_not_fabricate_raw_imu():
    adapter = MocopiOrientationImuAdapter("left")
    caps = adapter.capabilities()
    assert caps.has_orientation and not caps.has_accel and not caps.has_gyro
    sample = adapter.sample_from_mocopi(0.1, {"14": np.eye(4)})
    assert sample is not None and sample.accel_mps2 is None and sample.gyro_rads is None
    probe = probe_imu_status({}, mocopi_active=False)
    assert not probe["left"].connected and not probe["right"].connected


def test_imu_bias_extrinsic_and_clock_offset_recovery():
    stat, imu_samples, tag_t, tag_ests, gt_poses, r_bi, bg, ba = _simulate_6axis_trajectory(
        duration_s=3.0, clock_offset_s=0.045
    )
    st_cal = calibrate_stationary_imu(stat)
    assert np.allclose(st_cal["gyro_bias_rads"], bg, atol=1e-4)
    # Single stationary pose observes the component of accel_bias along gravity (~0.04 m/s^2 here)
    assert abs(st_cal["accel_norm_mps2"] - 9.80665) < 0.1
    assert abs(np.linalg.norm(st_cal["accel_bias_mps2"]) - 0.04) < 0.01

    cal = calibrate_imu_extrinsic_and_clock("left", st_cal, imu_samples, tag_t, gt_poses)
    assert abs(cal.camera_to_imu_offset_s - 0.045) < 0.012
    ang_err = np.rad2deg(Rotation.from_matrix(cal.body_from_imu[:3, :3].T @ r_bi).magnitude())
    assert ang_err < 2.0


def test_eskf_and_smoother_occlusion_and_recovery():
    # 300ms occlusion inside 3s trajectory
    stat, imu_samples, tag_t, tag_ests, gt_poses, _, _, _ = _simulate_6axis_trajectory(
        duration_s=3.0, occlude_window_s=(1.20, 1.50)
    )
    st_cal = calibrate_stationary_imu(stat)
    imu_cal = calibrate_imu_extrinsic_and_clock("left", st_cal, imu_samples, tag_t, [e.world_from_body if e.detected else gt_poses[i] for i, e in enumerate(tag_ests)])
    # Wait: pass clean non-occluded subset for calibration in real use; here gt_poses was passed.
    cfg = EskfConfig(max_imu_prediction_s=0.40, max_occlusion_s=0.80)
    eskf = GripperESKF("left", imu_calibration=imu_cal, config=cfg)

    idx = 0
    fused = []
    for k, t in enumerate(tag_t):
        while idx < len(imu_samples) and imu_samples[idx].timestamp_s <= t:
            eskf.predict_imu(imu_samples[idx])
            idx += 1
        fused.append(eskf.update_apriltag(tag_ests[k], float(t)))

    # Check occlusion states and drift
    occ_states = [f for k, f in enumerate(fused) if 1.22 <= tag_t[k] <= 1.50]
    assert all(f.state == TrackingState.IMU_PREDICTION_ONLY and f.valid for f in occ_states)
    occ_pos_errs = [np.linalg.norm(f.world_from_body[:3, 3] - gt_poses[k][:3, 3]) for k, f in enumerate(fused) if 1.20 <= tag_t[k] <= 1.50]
    assert max(occ_pos_errs) < 0.015  # < 15mm drift across 300ms IMU-only occlusion!

    # Offline smoother improves smoothness & keeps position error small
    smoothed = smooth_episode_trajectory("left", tag_t, tag_ests, imu_samples, imu_calibration=imu_cal, config=cfg)
    sm_errs = [np.linalg.norm(f.world_from_body[:3, 3] - gt_poses[k][:3, 3]) for k, f in enumerate(smoothed)]
    assert max(sm_errs) < 0.008

    # Long occlusion (> max_occlusion_s = 0.80s) must transition to TRACKING_LOST (valid=False)
    _, imu_long, tag_t_long, tag_ests_long, _, _, _, _ = _simulate_6axis_trajectory(
        duration_s=2.5, occlude_window_s=(0.50, 1.80)
    )
    eskf2 = GripperESKF("left", imu_calibration=imu_cal, config=cfg)
    idx = 0
    lost_found = False
    for k, t in enumerate(tag_t_long):
        while idx < len(imu_long) and imu_long[idx].timestamp_s <= t:
            eskf2.predict_imu(imu_long[idx])
            idx += 1
        st = eskf2.update_apriltag(tag_ests_long[k], float(t))
        if t > 1.40 and t < 1.78:
            assert st.state == TrackingState.TRACKING_LOST and not st.valid and st.world_from_body is None
            lost_found = True
    assert lost_found


def test_sync_rejects_unsynced_streams_and_enforces_causal_interpolation():
    samples = [GripperImuSample(t, "left", accel_mps2=np.array([0, 0, 9.81]), gyro_rads=np.zeros(3), orientation_xyzw=np.array([0, 0, 0, 1])) for t in np.linspace(0, 1, 51)]
    cam_t = np.linspace(0, 1, 31)
    assert validate_camera_imu_sync(cam_t, samples, max_sync_s=0.05)["passes"]
    # Shifted camera by 2.0s -> must fail sync!
    assert not validate_camera_imu_sync(cam_t + 2.0, samples, max_sync_s=0.05)["passes"]
    # Causal interpolation must never return a sample with timestamp > query
    s_causal = interpolate_imu_at(samples, 0.505, causal_only=True, max_gap_s=0.05)
    assert s_causal.timestamp_s == 0.505
    with pytest.raises(ValueError):
        interpolate_imu_at(samples, -0.1, causal_only=True, max_gap_s=0.05)
    audit = audit_stream_timing("imu_left", np.linspace(0, 1, 101), cam_t, nominal_hz=100.0)
    assert audit["passes"] and audit["dropped_frames_est"] == 0


def test_tracking_modes_a_to_e_availability_and_execution():
    prereq_full = TrackingPrerequisites(
        has_mocopi=True,
        has_mocopi_calibration=True,
        has_head_camera_images=True,
        has_camera_intrinsics=True,
        has_table_extrinsic=True,
        has_robot_base_registration=True,
        has_marker_board=True,
        has_imu_left=True,
        has_imu_right=True,
        imu_sync_valid=True,
    )
    for m in TRACKING_MODES:
        ok, reasons = check_tracking_mode_availability(m, prereq_full)
        assert ok and not reasons

    prereq_no_imu = TrackingPrerequisites(
        has_mocopi=False,
        has_head_camera_images=True,
        has_camera_intrinsics=True,
        has_table_extrinsic=True,
        has_robot_base_registration=True,
        has_marker_board=True,
    )
    ok_c, _ = check_tracking_mode_availability("mode_c_apriltag", prereq_no_imu)
    ok_d, reasons_d = check_tracking_mode_availability("mode_d_apriltag_imu", prereq_no_imu)
    assert ok_c and not ok_d and any("IMU" in r for r in reasons_d)

    # End-to-end synthetic check of mode_d_apriltag_imu & mode_e_apriltag_imu_mocopi
    board = build_default_cad_marker_config()
    intr = CameraIntrinsics(np.eye(3) * 800.0, np.zeros(5), (640, 480), 30.0, "2026-12-04", "fake", 0.2, "synthetic")
    intr.camera_matrix[0, 2], intr.camera_matrix[1, 2], intr.camera_matrix[2, 2] = 320.0, 240.0, 1.0
    ext = HeadCameraExtrinsic(np.eye(4), np.eye(4), intr.calibration_id, board.content_sha256(), 0.2, [100, 101, 102, 103], "2026-12-04")
    base_reg = register_robot_base_from_table_layout(table_origin_in_robot_base_m=[0.0, 0.20, 0.0])

    stat, imu_samples, tag_t, tag_ests, gt_poses, _, _, _ = _simulate_6axis_trajectory(duration_s=1.0, tag_hz=30.0, imu_hz=120.0)
    st_cal = calibrate_stationary_imu(stat)
    imu_cal = calibrate_imu_extrinsic_and_clock("left", st_cal, imu_samples, tag_t, gt_poses)

    import cv2
    from telegrip.mocopi.apriltag.detector import TagDetection

    cam_from_world = inverse(pose([0.0, 0.15, 0.75], Rotation.from_euler("xyz", [180.0, 0.0, 0.0], degrees=True).as_quat()))
    ext = HeadCameraExtrinsic(inverse(cam_from_world), cam_from_world, intr.calibration_id, board.content_sha256(), 0.2, [100, 101, 102, 103], "2026-12-04")
    pre_dets = []
    for tf in gt_poses:
        dets_k = []
        for mid in (2, 3):
            spec = board.by_id()[mid]
            obj_w = (tf[:3, :3] @ spec.corners_in_body().T).T + tf[:3, 3]
            rv, _ = cv2.Rodrigues(cam_from_world[:3, :3])
            tv = cam_from_world[:3, 3].reshape(3, 1)
            proj, _ = cv2.projectPoints(obj_w, rv, tv, intr.camera_matrix, intr.distortion_coefficients)
            c2d = proj.reshape(4, 2)
            dets_k.append(TagDetection(mid, "tag36h11", c2d, c2d.mean(axis=0), 900.0, 25.0))
        pre_dets.append(dets_k)

    obs = run_tracking_pipeline(
        "mode_d_apriltag_imu",
        tag_t,
        active_sides=("left",),
        tcp_offset_mode="cad",
        filter_mode="eskf",
        precomputed_detections=pre_dets,
        intrinsics=intr,
        extrinsic=ext,
        base_registration=base_reg,
        board=board,
        imu_samples_by_side={"left": imu_samples},
        imu_calibrations={"left": imu_cal},
    )
    assert len(obs) == len(tag_t) and all(o.valid["left"] for o in obs)
    # Check horizontal X recovery of body frame matches gt_poses (+0.07 m)
    dx_body = obs[-1].world_from_body["left"][0, 3] - obs[0].world_from_body["left"][0, 3]
    dx_gt = gt_poses[-1][0, 3] - gt_poses[0][0, 3]
    assert abs(dx_body - dx_gt) < 0.002

    # Check exact TCP pose matches rigid base_registration @ gt_body @ body_from_tcp
    expected_tcp_end = base_reg.robot_from_world @ gt_poses[-1] @ board.body_from_tcp["left"]
    assert np.linalg.norm(obs[-1].robot_from_tcp["left"][:3, 3] - expected_tcp_end[:3, 3]) < 0.002

    # Also test Mode C (AprilTag-only) and Mode E (AprilTag + IMU + mocopi posture)
    obs_c = run_tracking_pipeline(
        "mode_c_apriltag",
        tag_t,
        active_sides=("left",),
        tcp_offset_mode="cad",
        filter_mode="raw",
        precomputed_detections=pre_dets,
        intrinsics=intr,
        extrinsic=ext,
        base_registration=base_reg,
        board=board,
    )
    assert np.linalg.norm(obs_c[-1].robot_from_tcp["left"][:3, 3] - expected_tcp_end[:3, 3]) < 0.001

    mocopi_series = [{"12": np.eye(4), "13": pose([0.1, 0.2, -0.2]), "14": np.eye(4), "16": np.eye(4), "17": np.eye(4), "18": np.eye(4)} for _ in tag_t]
    obs_e = run_tracking_pipeline(
        "mode_e_apriltag_imu_mocopi",
        tag_t,
        active_sides=("left",),
        tcp_offset_mode="cad",
        filter_mode="offline_smoother",
        precomputed_detections=pre_dets,
        intrinsics=intr,
        extrinsic=ext,
        base_registration=base_reg,
        board=board,
        imu_samples_by_side={"left": imu_samples},
        imu_calibrations={"left": imu_cal},
        mocopi_bones_series=mocopi_series,
        table_from_mocopi=pose([0.1, -0.05, 0.02], Rotation.from_euler("z", 20, degrees=True).as_quat()),
    )
    assert all(o.valid["left"] and "12" in o.mocopi_bones and "13" in o.mocopi_bones for o in obs_e)
    assert np.linalg.norm(obs_e[-1].robot_from_tcp["left"][:3, 3] - expected_tcp_end[:3, 3]) < 0.003


def test_evaluate_imu_orientation_and_magnetic_interference_detects_yaw_distortion():
    stat, imu_samples, tag_t, tag_ests, gt_poses, _, _, _ = _simulate_6axis_trajectory(
        duration_s=3.0, tag_hz=30.0, imu_hz=120.0
    )
    st_cal = calibrate_stationary_imu(stat)
    imu_cal = calibrate_imu_extrinsic_and_clock("left", st_cal, imu_samples, tag_t, gt_poses)

    res_clean = evaluate_imu_orientation_and_magnetic_interference(
        "left", imu_samples, tag_t, gt_poses, imu_calibration=imu_cal
    )
    assert res_clean["onboard_9axis"]["available"]
    assert res_clean["imu_6axis"]["available"]
    assert res_clean["apriltag_eskf"]["available"]
    assert not res_clean["magnetic_interference_suspected"]
    assert res_clean["onboard_9axis"]["yaw_rmse_deg"] < 1.0
    assert res_clean["imu_6axis"]["yaw_rmse_deg"] < 1.0
    assert res_clean["apriltag_eskf"]["yaw_rmse_deg"] < 1.0

    # Inject magnetic yaw disturbance ramping to +22 deg into onboard 9-axis quaternion only.
    t0, t1 = float(imu_samples[0].timestamp_s), float(imu_samples[-1].timestamp_s)
    distorted = []
    for sample in imu_samples:
        frac = (sample.timestamp_s - t0) / max(t1 - t0, 1e-6)
        r_mag_warp = Rotation.from_euler("z", 22.0 * frac, degrees=True)
        q_distorted = (r_mag_warp * Rotation.from_quat(sample.orientation_xyzw)).as_quat()
        distorted.append(
            GripperImuSample(
                sample.timestamp_s,
                sample.side,
                accel_mps2=sample.accel_mps2,
                gyro_rads=sample.gyro_rads,
                orientation_xyzw=q_distorted,
                source_type=sample.source_type,
            )
        )

    res_mag = evaluate_imu_orientation_and_magnetic_interference(
        "left", distorted, tag_t, gt_poses, imu_calibration=imu_cal
    )
    assert res_mag["magnetic_interference_suspected"] is True
    assert res_mag["recommended_mode"] == "6axis_plus_apriltag"
    assert res_mag["onboard_9axis"]["yaw_max_deg"] > 15.0
    assert res_mag["onboard_9axis"]["yaw_drift_deg"] > 12.0
    assert res_mag["imu_6axis"]["yaw_rmse_deg"] < 1.5
    assert res_mag["apriltag_eskf"]["yaw_rmse_deg"] < 1.5

