"""Tests for Phases 2, 3, 4: Geometry, AprilTag tracking, ChArUco/Table calibration, and TCP tree."""

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from telegrip.mocopi.apriltag import (
    AprilTagDetector,
    MarkerBoardConfig,
    build_default_cad_marker_config,
    estimate_target_pose,
    generate_printable_pack,
    marker_corners_local,
    render_tag36h11_bitgrid,
)
from telegrip.mocopi.calibration_tcp import build_tcp_tree
from telegrip.mocopi.calibration_vision import (
    CameraIntrinsics,
    calibrate_charuco_images,
    calibrate_head_camera_extrinsic,
    fit_visible_table_layout,
    monitor_camera_movement,
    register_robot_base_from_points,
)
from telegrip.mocopi.geometry import inverse, pose


def _render_synthetic_scene(
    width: int,
    height: int,
    k: np.ndarray,
    dist: np.ndarray,
    cam_from_world: np.ndarray,
    board: MarkerBoardConfig,
    world_from_left: np.ndarray | None = None,
    world_from_right: np.ndarray | None = None,
    jaw_deg: dict[str, float] | None = None,
    occlude_ids: set[int] | None = None,
    corrupt_id: int | None = None,
) -> np.ndarray:
    """Warp real tag36h11 images onto a synthetic camera view via exact homography."""
    canvas = np.full((height, width, 3), 215, dtype=np.uint8)
    occlude = occlude_ids or set()
    jaw = jaw_deg or {"left": 0.0, "right": 0.0}
    bodies = {"world": np.eye(4)}
    if world_from_left is not None:
        bodies["left"] = world_from_left
    if world_from_right is not None:
        bodies["right"] = world_from_right

    # Sort back-to-front by camera Z
    draw_list = []
    for spec in board.markers:
        if not spec.enabled or spec.marker_id in occlude or spec.target not in bodies:
            continue
        t_wb = bodies[spec.target]
        t_bm = spec.body_from_marker_at(jaw[spec.target] if spec.rigidity == "moving_finger" else None)
        t_cm = cam_from_world @ t_wb @ t_bm
        if t_cm[2, 3] <= 0.05:
            continue
        # Only draw front-facing markers (marker +Z points back toward camera -> t_cm[2, 2] < 0)
        if t_cm[2, 2] >= -0.08:
            continue
        draw_list.append((t_cm[2, 3], spec, t_cm))

    draw_list.sort(key=lambda item: -item[0])
    for _, spec, t_cm in draw_list:
        local = marker_corners_local(spec.size_m)
        # Render tag image with 1-cell white border so edge contrast matches printed sticker
        grid = render_tag36h11_bitgrid(spec.marker_id)  # 8x8
        padded = np.full((10, 10), 255, dtype=np.uint8)
        padded[1:9, 1:9] = grid
        hi_res = np.kron(padded, np.ones((24, 24), dtype=np.uint8))  # 240x240

        rvec, _ = cv2.Rodrigues(t_cm[:3, :3])
        tvec = t_cm[:3, 3].reshape(3, 1)
        proj, _ = cv2.projectPoints(local, rvec, tvec, k, dist)
        dst_pts = proj.reshape(4, 2).astype(np.float32)
        if corrupt_id is not None and spec.marker_id == corrupt_id:
            dst_pts[1] += np.array([18.0, -14.0], dtype=np.float32)

        # Pad source quad corners for full white quiet zone warp
        s_pad = spec.size_m * (10.0 / 8.0)
        local_pad = marker_corners_local(s_pad)
        proj_pad, _ = cv2.projectPoints(local_pad, rvec, tvec, k, dist)
        dst_pad = proj_pad.reshape(4, 2).astype(np.float32)
        src_pad = np.array([[0, 0], [240, 0], [240, 240], [0, 240]], dtype=np.float32)

        homography = cv2.getPerspectiveTransform(src_pad, dst_pad)
        warped = cv2.warpPerspective(hi_res, homography, (width, height), flags=cv2.INTER_LINEAR, borderValue=215)
        mask = np.zeros((height, width), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.round(dst_pad).astype(np.int32), 255)
        canvas[mask > 0] = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)[mask > 0]
    return canvas


def _test_intrinsics():
    k = np.array([[950.0, 0.0, 640.0], [0.0, 950.0, 360.0], [0.0, 0.0, 1.0]], dtype=float)
    d = np.zeros(5, dtype=float)
    return CameraIntrinsics(
        camera_matrix=k,
        distortion_coefficients=d,
        resolution=(1280, 720),
        fps=30.0,
        calibration_date="2026-12-04T00:00:00Z",
        camera_device_id="synthetic_cam",
        reprojection_error_px=0.0,
        method="synthetic",
    )


def test_geometry_board_config_roundtrip_and_moving_finger():
    board = build_default_cad_marker_config()
    board.validate()
    restored = MarkerBoardConfig.from_dict(board.to_dict())
    assert restored.content_sha256() == board.content_sha256()
    assert set(board.by_id()) == {2, 3, 6, 7, 100, 101, 102, 103}

    # Fixed marker must stay invariant to jaw angle; moving finger must rotate around jaw axis
    fixed = board.by_id()[2]
    moving = board.by_id(only_enabled=False)[1]
    assert np.allclose(fixed.body_from_marker_at(), fixed.body_from_marker)
    m0 = moving.body_from_marker_at(0.0)
    m30 = moving.body_from_marker_at(-30.0)
    ang = np.rad2deg(Rotation.from_matrix(m0[:3, :3].T @ m30[:3, :3]).magnitude())
    assert np.isclose(ang, 30.0, atol=1e-4)


def test_printable_generator_creates_real_pdf_png_svg(tmp_path):
    board = build_default_cad_marker_config()
    manifest = generate_printable_pack(board, tmp_path)
    assert {row["marker_id"] for row in manifest["markers"]} == {2, 3, 6, 7, 100, 101, 102, 103}
    assert (tmp_path / "dual_scorpion_apriltag_sheet_a4.pdf").stat().st_size > 10_000
    assert (tmp_path / "charuco_7x5_30mm_tag36h11.png").is_file()
    assert (tmp_path / "charuco_7x5_30mm_tag36h11_a4.pdf").is_file()
    # Verify generated PNGs are actually detectable as their declared tag36h11 IDs!
    det = AprilTagDetector("tag36h11")
    for row in manifest["markers"]:
        img = cv2.imread(row["png"])
        found = det.detect(img)
        assert len(found) == 1 and found[0].marker_id == row["marker_id"]


def test_synthetic_multi_marker_translation_rotation_occlusion_and_outlier():
    intr = _test_intrinsics()
    board = build_default_cad_marker_config(fixed_top_size_m=0.045, fixed_side_size_m=0.032, finger_size_m=0.028)
    # Overhead camera 0.80m above table looking forward+down (+Y_world, -Z_world)
    cam_rot = Rotation.from_euler("xyz", [-155.0, 0.0, 0.0], degrees=True).as_matrix()
    world_from_cam = np.eye(4)
    world_from_cam[:3, :3] = cam_rot
    world_from_cam[:3, 3] = [0.0, -0.10, 0.80]
    cam_from_world = inverse(world_from_cam)

    # First calibrate Table World extrinsic from synthetic image
    table_img = _render_synthetic_scene(1280, 720, intr.camera_matrix, intr.distortion_coefficients, cam_from_world, board)
    extrinsic = calibrate_head_camera_extrinsic([table_img], intr, board, min_table_markers=4, max_reproj_px=1.0)
    assert extrinsic.reprojection_rmse_px < 0.8
    assert np.linalg.norm(extrinsic.world_from_cam[:3, 3] - world_from_cam[:3, 3]) < 0.003

    # Check camera movement detector: stationary -> valid; moved 20mm -> camera_moved=True!
    det = AprilTagDetector("tag36h11")
    table_dets = det.detect(table_img)
    mon_ok = monitor_camera_movement(table_dets, extrinsic, intr, board)
    assert mon_ok["extrinsic_valid"] and not mon_ok["camera_moved"]

    shifted_cam = world_from_cam.copy()
    shifted_cam[0, 3] += 0.025
    shifted_img = _render_synthetic_scene(
        1280, 720, intr.camera_matrix, intr.distortion_coefficients, inverse(shifted_cam), board
    )
    mon_bad = monitor_camera_movement(det.detect(shifted_img), extrinsic, intr, board)
    assert mon_bad["camera_moved"] and not mon_bad["extrinsic_valid"]

    # Render Left & Right HumanGrippers at known 6DoF poses + jaw opening
    # Tilted so top + side/finger tags face the overhead camera simultaneously
    gt_left = pose([-0.14, 0.22, 0.12], Rotation.from_euler("xyz", [8.0, -32.0, -28.0], degrees=True).as_quat())
    gt_right = pose([0.16, 0.24, 0.14], Rotation.from_euler("xyz", [8.0, 32.0, 28.0], degrees=True).as_quat())
    jaw_l, jaw_r = -25.0, -20.0
    scene_img = _render_synthetic_scene(
        1280,
        720,
        intr.camera_matrix,
        intr.distortion_coefficients,
        cam_from_world,
        board,
        world_from_left=gt_left,
        world_from_right=gt_right,
        jaw_deg={"left": jaw_l, "right": jaw_r},
    )
    dets = det.detect(scene_img)
    est_l = estimate_target_pose(
        "left", dets, board, intr.camera_matrix, intr.distortion_coefficients,
        world_from_cam=extrinsic.world_from_cam, jaw_cad_deg=jaw_l,
    )
    est_r = estimate_target_pose(
        "right", dets, board, intr.camera_matrix, intr.distortion_coefficients,
        world_from_cam=extrinsic.world_from_cam, jaw_cad_deg=jaw_r,
    )
    assert est_l.detected and est_r.detected
    assert len(est_l.visible_marker_ids) >= 2 and len(est_r.visible_marker_ids) >= 2
    pos_err_l = np.linalg.norm(est_l.world_from_body[:3, 3] - gt_left[:3, 3])
    rot_err_l = np.rad2deg(Rotation.from_matrix(est_l.world_from_body[:3, :3].T @ gt_left[:3, :3]).magnitude())
    pos_err_r = np.linalg.norm(est_r.world_from_body[:3, 3] - gt_right[:3, 3])
    rot_err_r = np.rad2deg(Rotation.from_matrix(est_r.world_from_body[:3, :3].T @ gt_right[:3, :3]).magnitude())
    assert pos_err_l < 0.005 and rot_err_l < 1.5
    assert pos_err_r < 0.005 and rot_err_r < 1.5

    # Test known translation recovery (+200 mm in X)
    gt_left_200 = gt_left.copy()
    gt_left_200[0, 3] += 0.200
    img_200 = _render_synthetic_scene(
        1280, 720, intr.camera_matrix, intr.distortion_coefficients, cam_from_world, board,
        world_from_left=gt_left_200, jaw_deg={"left": jaw_l, "right": jaw_r},
    )
    est_200 = estimate_target_pose(
        "left", det.detect(img_200), board, intr.camera_matrix, intr.distortion_coefficients,
        world_from_cam=extrinsic.world_from_cam, jaw_cad_deg=jaw_l,
    )
    recovered_dx = est_200.world_from_body[0, 3] - est_l.world_from_body[0, 3]
    assert abs(recovered_dx - 0.200) < 0.003

    # Test occlusion (no markers for right -> detected=False, pose=None; NEVER fabricates a pose!)
    est_none = estimate_target_pose(
        "right", det.detect(img_200), board, intr.camera_matrix, intr.distortion_coefficients,
        world_from_cam=extrinsic.world_from_cam, jaw_cad_deg=jaw_r,
    )
    assert not est_none.detected and est_none.world_from_body is None

    # Test single-marker confidence drop (only ID 2 visible)
    img_single = _render_synthetic_scene(
        1280, 720, intr.camera_matrix, intr.distortion_coefficients, cam_from_world, board,
        world_from_left=gt_left, jaw_deg={"left": jaw_l, "right": jaw_r}, occlude_ids={0, 1, 3},
    )
    est_single = estimate_target_pose(
        "left", det.detect(img_single), board, intr.camera_matrix, intr.distortion_coefficients,
        world_from_cam=extrinsic.world_from_cam, jaw_cad_deg=jaw_l,
    )
    assert est_single.detected and est_single.confidence < est_l.confidence

    # Test outlier rejection when one marker corner is corrupted
    img_corrupt = _render_synthetic_scene(
        1280, 720, intr.camera_matrix, intr.distortion_coefficients, cam_from_world, board,
        world_from_left=gt_left, jaw_deg={"left": jaw_l, "right": jaw_r}, corrupt_id=3,
    )
    est_clean = estimate_target_pose(
        "left", det.detect(img_corrupt), board, intr.camera_matrix, intr.distortion_coefficients,
        world_from_cam=extrinsic.world_from_cam, jaw_cad_deg=jaw_l, outlier_reproj_px=3.0,
    )
    assert est_clean.detected and (3 in est_clean.rejected_outlier_ids or est_clean.reprojection_rmse_px < 2.5)


def test_charuco_intrinsic_calibration_synthetic():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    ch_board = cv2.aruco.CharucoBoard((7, 5), 0.030, 0.022, dictionary)
    board_img = ch_board.generateImage((700, 500), marginSize=20, borderBits=1)
    k_true = np.array([[800.0, 0.0, 320.0], [0.0, 800.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
    views = []
    # Warp ChArUco board into 14 diverse views covering center & corners with perspective tilt
    for i in range(14):
        ang = Rotation.from_euler(
            "xyz",
            [18.0 * np.sin(i * 0.7), 18.0 * np.cos(i * 0.9), 15.0 * np.sin(i * 1.1)],
            degrees=True,
        ).as_matrix()
        t = np.array([-0.105 + 0.05 * np.cos(i), -0.075 + 0.04 * np.sin(i), 0.45 + 0.06 * (i % 3)])
        src = np.array([[20, 20], [680, 20], [680, 480], [20, 480]], dtype=np.float32)
        obj = np.array([[0.0, 0.0, 0.0], [0.21, 0.0, 0.0], [0.21, 0.15, 0.0], [0.0, 0.15, 0.0]], dtype=np.float64)
        rv, _ = cv2.Rodrigues(ang)
        proj, _ = cv2.projectPoints(obj, rv, t.reshape(3, 1), k_true, np.zeros(5))
        dst = proj.reshape(4, 2).astype(np.float32)
        homography = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(board_img, homography, (640, 480), borderValue=220)
        views.append(cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR))
    intr = calibrate_charuco_images(views, min_views=10, max_rms_px=1.0)
    assert intr.reprojection_error_px < 0.8
    assert abs(intr.camera_matrix[0, 0] - 800.0) < 25.0


def test_visible_table_registration_recovers_rotated_and_uneven_tag_layout():
    intrinsics = _test_intrinsics()
    expected = build_default_cad_marker_config()
    nominal = build_default_cad_marker_config()
    for marker, centre, yaw, size_m in zip(
        expected.markers_for("world"),
        ([-0.2, 0.36, 0], [0.20, 0.35, 0], [-0.24, 0.09, 0], [0.23, 0.05, 0]),
        (90, -90, 10, 0),
        (0.05, 0.06, 0.07, 0.065),
        strict=True,
    ):
        marker.body_from_marker = pose(centre, Rotation.from_euler("z", yaw, degrees=True).as_quat())
        marker.size_m = size_m
        nominal.by_id()[marker.marker_id].size_m = size_m
    world_from_cam = pose([0.0, 0.20, 0.95], Rotation.from_euler("x", 180, degrees=True).as_quat())
    args = (1280, 720, intrinsics.camera_matrix, intrinsics.distortion_coefficients)
    camera_from_world = inverse(world_from_cam)
    fit = _render_synthetic_scene(*args, camera_from_world, expected)
    validation = _render_synthetic_scene(*args, camera_from_world, expected, occlude_ids={100})
    fitted, extrinsic, anchor, index, _ = fit_visible_table_layout([validation, fit, fit], intrinsics, nominal)
    assert index == 1
    assert anchor == 103
    assert extrinsic.visible_table_marker_ids == [100, 101, 102, 103]
    assert extrinsic.board_sha256 == fitted.table_sha256()
    assert extrinsic.reprojection_rmse_px < 1.0
    assert fitted.gripper_sha256("right") == nominal.gripper_sha256("right")
    reference = inverse(expected.by_id()[anchor].body_from_marker)
    for wanted, fitted_marker in zip(expected.markers_for("world"), fitted.markers_for("world"), strict=True):
        assert fitted_marker.size_m == wanted.size_m
        np.testing.assert_allclose(fitted_marker.body_from_marker, reference @ wanted.body_from_marker, atol=0.015)

    moved_camera = world_from_cam.copy()
    moved_camera[0, 3] += 0.008
    moved = _render_synthetic_scene(*args, inverse(moved_camera), expected)
    with pytest.raises(ValueError, match="平面配置"):
        fit_visible_table_layout([fit, moved], intrinsics, nominal)


def test_robot_base_registration_rigid_and_tcp_tree_modes():
    r_true = Rotation.from_euler("z", 12.0, degrees=True).as_matrix()
    t_true = np.array([0.05, 0.25, -0.02])
    tf_true = np.eye(4)
    tf_true[:3, :3] = r_true
    tf_true[:3, 3] = t_true
    world_fit = np.array([[-0.2, 0.0, 0.0], [0.2, 0.0, 0.0], [0.0, 0.3, 0.0], [0.0, 0.1, 0.1]])
    world_val = np.array([[-0.15, 0.2, 0.05], [0.15, 0.15, 0.0]])
    robot_fit = (r_true @ world_fit.T).T + t_true
    robot_val = (r_true @ world_val.T).T + t_true
    reg = register_robot_base_from_points(world_fit, robot_fit, world_val, robot_val, max_error_m=0.005)
    assert np.allclose(reg.robot_from_world, tf_true, atol=1e-6)
    assert np.isclose(np.linalg.det(reg.robot_from_world[:3, :3]), 1.0)

    board = build_default_cad_marker_config()
    tree_cad = build_tcp_tree("left", "cad", board=board)
    tree_zero = build_tcp_tree("left", "zero_offset")
    assert not tree_cad.diagnostic_only and tree_zero.diagnostic_only
    assert np.allclose(tree_zero.body_from_tcp, np.eye(4))
    assert np.allclose(tree_zero.tcp_from_fixed_contact_m, 0.0)
    # Grasp center stays well-defined across jaw opening angles
    g0 = tree_cad.body_from_grasp_center(0.0)
    g30 = tree_cad.body_from_grasp_center(-30.0)
    assert np.linalg.norm(g0[:3, 3] - g30[:3, 3]) > 0.003


def test_charuco_calibration_rejects_runaway_k3_and_table_refinement_recovers_corrupted_seed():
    # Simulate shallow-tilt 6-view ChArUco captures similar to tabletop handheld calibration,
    # where raw OpenCV calibrateCamera can jump to an unphysical focal length / huge k3.
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    board_img = cv2.aruco.CharucoBoard((7, 5), 0.030, 0.022, dictionary).generateImage((700, 500))
    k_true = np.array([[835.0, 0.0, 320.0], [0.0, 845.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
    dist_true = np.array([0.08, -0.25, 0.0, 0.0, 0.0], dtype=float)

    shallow_views = []
    poses_deg_trans = (
        ((4.0, -5.0, 1.0), (-0.09, -0.07, 0.72)),
        ((7.0, 8.0, -2.0), (-0.18, -0.05, 0.74)),
        ((-6.0, -9.0, 2.0), (0.01, -0.08, 0.73)),
        ((9.0, -4.0, -3.0), (-0.08, -0.15, 0.71)),
        ((-8.0, 6.0, 3.0), (-0.10, 0.02, 0.75)),
        ((11.0, 10.0, -5.0), (-0.09, -0.07, 0.69)),
    )
    src = np.array([[0, 0], [699, 0], [699, 499], [0, 499]], dtype=np.float32)
    obj = np.array([[0.0, 0.0, 0.0], [0.21, 0.0, 0.0], [0.21, 0.15, 0.0], [0.0, 0.15, 0.0]], dtype=np.float64)
    for euler_deg, trans in poses_deg_trans:
        rot = Rotation.from_euler("xyz", euler_deg, degrees=True).as_matrix()
        rv, _ = cv2.Rodrigues(rot)
        proj, _ = cv2.projectPoints(obj, rv, np.array(trans, dtype=float).reshape(3, 1), k_true, dist_true)
        homog = cv2.getPerspectiveTransform(src, proj.reshape(4, 2).astype(np.float32))
        warped = cv2.warpPerspective(board_img, homog, (640, 480), borderValue=225)
        shallow_views.append(cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR))

    intr_clean = calibrate_charuco_images(shallow_views, min_views=6, max_rms_px=1.0)
    assert intr_clean.reprojection_error_px < 0.8
    assert 0.5 * 800.0 <= intr_clean.camera_matrix[0, 0] <= 1.8 * 800.0
    assert np.max(np.abs(intr_clean.distortion_coefficients)) < 5.0

    # Render an edge-spanning planar table scene matching the same true 640x480 camera.
    nominal = build_default_cad_marker_config()
    world_from_cam = pose([0.0, 0.22, 0.78], Rotation.from_euler("x", 180, degrees=True).as_quat())
    cam_from_world = inverse(world_from_cam)
    table_img = _render_synthetic_scene(640, 480, k_true, dist_true, cam_from_world, nominal)

    # Simulate an already-corrupted legacy intrinsics profile (2x focal length + massive k2/k3).
    corrupted_k = np.array([[1670.0, 0.0, 330.0], [0.0, 1625.0, 239.0], [0.0, 0.0, 1.0]], dtype=float)
    corrupted_d = np.array([-0.34, 32.16, 0.175, 0.021, -328.8], dtype=float)
    intr_corrupted = CameraIntrinsics(
        corrupted_k,
        corrupted_d,
        (640, 480),
        30.0,
        "2026-12-07T00:00:00+00:00",
        "synthetic-corrupted",
        0.34,
        "charuco",
        board_spec=intr_clean.board_spec,
    )

    with pytest.raises(ValueError, match="ID "):
        fit_visible_table_layout([table_img, table_img], intr_corrupted, nominal)

    fitted, ext, _, _, recovered_intr = fit_visible_table_layout(
        [table_img, table_img], intr_corrupted, nominal, paper_images=shallow_views
    )
    assert ext.reprojection_rmse_px < 1.0
    assert recovered_intr.board_spec.get("refined_with_table") is True
    assert 0.5 * 800.0 <= recovered_intr.camera_matrix[0, 0] <= 1.6 * 800.0
    assert abs(recovered_intr.distortion_coefficients[4]) < 1.0
    assert ext.board_sha256 == fitted.table_sha256()
