"""Tests for Phase 11-13: Experiments A-E, unified 16ch Dataset export, verify compatibility, and MuJoCo MP4."""

import numpy as np
from scipy.spatial.transform import Rotation
from telegrip.mocopi.apriltag.board_config import build_default_cad_marker_config
from telegrip.mocopi.apriltag.detector import TagDetection
from telegrip.mocopi.calibration_vision import (
    CameraIntrinsics,
    HeadCameraExtrinsic,
    register_robot_base_from_table_layout,
)
from telegrip.mocopi.config import load_config
from telegrip.mocopi.dataset.evaluation_experiments import (
    evaluate_fixed_point_rotation,
    evaluate_horizontal_translation,
    evaluate_occlusion_windows,
    evaluate_static_stability,
    summarize_mode_comparison,
)
from telegrip.mocopi.dataset.gripper_pipeline import verify_dataset
from telegrip.mocopi.dataset.pipeline_v2 import (
    export_plan_artifacts,
    export_synchronized_comparison_video,
    export_unified_dataset,
    solve_ik_for_tracking,
)
from telegrip.mocopi.full_mujoco import FullMujocoSimulation
from telegrip.mocopi.geometry import inverse, pose
from telegrip.mocopi.tracking_modes import run_tracking_pipeline


def test_experiments_a_to_e_and_unmeasured_gt(tmp_path):
    # Exp A
    pts_a = np.column_stack([np.linspace(-0.1, 0.1, 20), np.zeros(20), np.full(20, 0.1)])
    res_a = evaluate_horizontal_translation(axis="x", measured_distance_m=0.20, mode_trajectories_m={"apriltag": pts_a})
    assert res_a["ground_truth_status"] == "measured"
    assert res_a["modes"]["apriltag"]["abs_error_m"] < 1e-6
    res_a_un = evaluate_horizontal_translation(axis="x", measured_distance_m=None, mode_trajectories_m={"apriltag": pts_a})
    assert res_a_un["ground_truth_status"] == "unmeasured" and res_a_un["modes"]["apriltag"]["abs_error_m"] is None

    # Exp B
    mats_b = [pose([0.0, 0.2, 0.15], Rotation.from_euler("xyz", [15 * np.sin(k * 0.2), 15 * np.cos(k * 0.2), 0], degrees=True).as_quat()) for k in range(25)]
    res_b = evaluate_fixed_point_rotation(mode_tcp_poses={"apriltag": mats_b})
    assert res_b["modes"]["apriltag"]["fixed_point_error_m"]["max"] < 1e-6

    # Exp C
    t_c = np.linspace(0, 2.0, 30)
    mats_c = [pose([0.001 * np.sin(k), 0.2, 0.15], [0, 0, 0, 1]) for k in range(30)]
    res_c = evaluate_static_stability(timestamps_s=t_c, mode_poses={"apriltag": mats_c})
    assert res_c["modes"]["apriltag"]["position_std_mm"] < 1.0

    # Exp D & E reuse test_imu_fusion helper
    from tests.teleoperators.test_imu_fusion_and_modes import _simulate_6axis_trajectory

    stat, imu_samples, tag_t, tag_ests, gt_poses, _, _, _ = _simulate_6axis_trajectory(duration_s=2.0, tag_hz=30.0, imu_hz=120.0)
    from telegrip.mocopi.imu import calibrate_imu_extrinsic_and_clock, calibrate_stationary_imu

    st_cal = calibrate_stationary_imu(stat)
    imu_cal = calibrate_imu_extrinsic_and_clock("left", st_cal, imu_samples, tag_t, gt_poses)
    res_d = evaluate_occlusion_windows(
        side="left",
        timestamps_s=tag_t,
        clean_tag_estimates=tag_ests,
        imu_samples=imu_samples,
        imu_calibration=imu_cal,
        gt_world_from_body=gt_poses,
        durations_s=(0.1, 0.3, 0.5, 1.0),
    )
    assert set(res_d["windows"]) == {"100ms", "300ms", "500ms", "1000ms"}
    assert res_d["windows"]["300ms"]["max_position_drift_m"] < 0.02

    # Exp E summary + CSV export
    fake_run = {
        "fps": 30,
        "collision_rate": 0.0,
        "sides": {
            "left": {
                "target_tcp_mats": gt_poses,
                "fk_tcp_mats": gt_poses,
                "joints_deg": np.zeros((len(gt_poses), 8)),
                "valid_flags": np.ones(len(gt_poses), dtype=bool),
            }
        },
    }
    res_e = summarize_mode_comparison(mode_runs={"mode_d": fake_run}, output_dir=tmp_path)
    assert res_e["modes"]["mode_d"]["sides"]["left"]["ground_truth_ate_rpe"] == "unmeasured"
    assert (tmp_path / "comparison_summary.csv").is_file()


def test_unified_pipeline_16ch_dataset_verify_and_mujoco_mp4(tmp_path):
    import cv2

    cfg = load_config("config/mocopi/tracking.yaml")
    board = build_default_cad_marker_config()
    intr = CameraIntrinsics(np.eye(3) * 800.0, np.zeros(5), (320, 240), 30.0, "2026-12-04", "fake", 0.2, "synthetic")
    intr.camera_matrix[0, 2], intr.camera_matrix[1, 2], intr.camera_matrix[2, 2] = 160.0, 120.0, 1.0
    cam_from_world = inverse(pose([0.0, 0.15, 0.80], Rotation.from_euler("xyz", [180.0, 0.0, 0.0], degrees=True).as_quat()))
    ext = HeadCameraExtrinsic(inverse(cam_from_world), cam_from_world, intr.calibration_id, board.content_sha256(), 0.2, [100, 101, 102, 103], "2026-12-04")
    base_reg = register_robot_base_from_table_layout(table_origin_in_robot_base_m=[0.0, 0.0, 0.0])

    # Generate clean reachable trajectory directly from robot FK so both arms stay collision-free
    sim = FullMujocoSimulation({**cfg["robot"], "fixed_gripper_tcp": True, "start_pose": "neutral"}, gui=False)
    try:
        p0_l, q0_l = sim.arms["left"].solver.fk_solver.compute([20, 0, 0, -45, 0, -25, 0, 0])
        p0_r, q0_r = sim.arms["right"].solver.fk_solver.compute([20, 0, 0, -45, 0, -25, 0, 0])
    finally:
        sim.close()

    n = 15
    stamps = np.arange(n, dtype=float) / 30.0
    pre_dets = []
    head_imgs = []
    for k in range(n):
        s = k / (n - 1)
        tcp_l = pose(p0_l + np.array([0.08 * s, 0.04 * s, 0.01 * np.sin(np.pi * s)]), q0_l)
        tcp_r = pose(p0_r + np.array([-0.08 * s, 0.04 * s, 0.0]), q0_r)
        body_l = tcp_l @ inverse(board.body_from_tcp["left"])
        body_r = tcp_r @ inverse(board.body_from_tcp["right"])
        dets_k = []
        for bmat, ids in ((body_l, (2, 3)), (body_r, (6, 7))):
            for mid in ids:
                spec = board.by_id()[mid]
                obj_w = (bmat[:3, :3] @ spec.corners_in_body().T).T + bmat[:3, 3]
                rv, _ = cv2.Rodrigues(cam_from_world[:3, :3])
                tv = cam_from_world[:3, 3].reshape(3, 1)
                proj, _ = cv2.projectPoints(obj_w, rv, tv, intr.camera_matrix, intr.distortion_coefficients)
                c2d = proj.reshape(4, 2)
                dets_k.append(TagDetection(mid, "tag36h11", c2d, c2d.mean(axis=0), 900.0, 25.0))
        pre_dets.append(dets_k)
        img = np.full((240, 320, 3), 180, dtype=np.uint8)
        cv2.putText(img, f"f={k}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (10, 10, 10), 2)
        head_imgs.append(img)

    obs = run_tracking_pipeline(
        "mode_c_apriltag",
        stamps,
        active_sides=("left", "right"),
        tcp_offset_mode="cad",
        filter_mode="eskf",
        precomputed_detections=pre_dets,
        intrinsics=intr,
        extrinsic=ext,
        base_registration=base_reg,
        board=board,
        jaw_cad_deg_series={"left": [-20.0] * n, "right": [-20.0] * n},
    )
    plan = solve_ik_for_tracking(
        cfg,
        obs,
        fps=30,
        ik_mode="trajectory-opt",
        tracking_mode="mode_c_apriltag",
        active_sides=("left", "right"),
    )
    assert all(fr["collision"]["count"] == 0 for fr in plan["frames"])

    ds_dir = tmp_path / "unified_ds"
    export_unified_dataset(
        cfg,
        plan,
        obs,
        output_dir=ds_dir,
        repo_id="local/test-unified",
        task="Pick and place cube",
        camera_images={"head": head_imgs},
        calibration_id="test-cal",
    )
    ver = verify_dataset(ds_dir, config=cfg)
    assert ver["status"] == "verified" and ver["frames"] == n - 1

    export_plan_artifacts(plan, tmp_path / "artifacts")
    assert (tmp_path / "artifacts/frames.csv").is_file()

    mp4_path = export_synchronized_comparison_video(
        cfg, plan, tmp_path / "side_by_side.mp4", human_images=head_imgs, tile_width=320, tile_height=240
    )
    assert mp4_path.is_file() and mp4_path.stat().st_size > 2000
