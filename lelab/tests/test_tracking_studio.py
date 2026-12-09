"""End-to-end integration tests for LeLab Tracking & Calibration Studio API."""

from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation
from telegrip.mocopi.apriltag.board_config import build_default_cad_marker_config
from telegrip.mocopi.full_mujoco import FullMujocoSimulation
from telegrip.mocopi.geometry import inverse, pose


def _render_charuco_view(w, h, camera_matrix, rvec, tvec, bimg):
    height, width = bimg.shape
    src = np.array([[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]], dtype=np.float32)
    obj = np.array([[0, 0, 0], [0.21, 0, 0], [0.21, 0.15, 0], [0, 0.15, 0]], dtype=np.float32)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, camera_matrix, np.zeros(5))
    dst = proj.reshape(4, 2).astype(np.float32)
    homography = cv2.getPerspectiveTransform(src, dst)
    canvas = np.full((h, w), 235, dtype=np.uint8)
    warped = cv2.warpPerspective(bimg, homography, (w, h), borderValue=235)
    mask = np.zeros_like(canvas)
    cv2.fillConvexPoly(mask, dst.astype(np.int32), 255)
    canvas[mask > 0] = warped[mask > 0]
    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def _render_apriltags_scene(
    w: int,
    h: int,
    camera_matrix: np.ndarray,
    cam_from_world: np.ndarray,
    board,
    *,
    body_l: np.ndarray | None = None,
    body_r: np.ndarray | None = None,
    visible_ids: set[int] | None = None,
) -> np.ndarray:
    canvas = np.full((h, w), 220, dtype=np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tag_tex_cache: dict[int, np.ndarray] = {}

    def paste_tag(tid: int, spec, bmat: np.ndarray | None = None):
        if tid not in tag_tex_cache:
            raw = cv2.aruco.generateImageMarker(dictionary, tid, 96)
            bordered = np.full((128, 128), 255, dtype=np.uint8)
            bordered[16:112, 16:112] = raw
            tag_tex_cache[tid] = bordered
        tex = tag_tex_cache[tid]
        s = spec.size_m
        pad = s * (16.0 / 96.0)
        q_local = np.array(
            [[-s / 2 - pad, s / 2 + pad, 0], [s / 2 + pad, s / 2 + pad, 0],
             [s / 2 + pad, -s / 2 - pad, 0], [-s / 2 - pad, -s / 2 - pad, 0]],
            dtype=float,
        )
        bm = spec.body_from_marker_at()
        q_body = (bm[:3, :3] @ q_local.T).T + bm[:3, 3]
        obj_pts_world = ((bmat[:3, :3] @ q_body.T).T + bmat[:3, 3]) if bmat is not None else q_body
        rvec, _ = cv2.Rodrigues(cam_from_world[:3, :3])
        tvec = cam_from_world[:3, 3].reshape(3, 1)
        proj, _ = cv2.projectPoints(obj_pts_world, rvec, tvec, camera_matrix, np.zeros(5))
        dst = proj.reshape(4, 2).astype(np.float32)
        src = np.array([[0, 0], [128, 0], [128, 128], [0, 128]], dtype=np.float32)
        homography = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(tex, homography, (w, h), flags=cv2.INTER_NEAREST, borderValue=220)
        mask = np.zeros_like(canvas)
        cv2.fillConvexPoly(mask, dst.astype(np.int32), 255)
        canvas[mask > 0] = warped[mask > 0]

    for spec in board.markers:
        if visible_ids is not None and spec.marker_id not in visible_ids:
            continue
        if spec.target == "world":
            paste_tag(spec.marker_id, spec, None)
        elif spec.target == "left" and body_l is not None and spec.rigidity == "fixed_body":
            paste_tag(spec.marker_id, spec, body_l)
        elif spec.target == "right" and body_r is not None and spec.rigidity == "fixed_body":
            paste_tag(spec.marker_id, spec, body_r)
    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def test_guided_charuco_calibration_with_installed_tags(tmp_path, monkeypatch):
    from telegrip.mocopi import camera as camera_module
    from telegrip.mocopi.calibration_vision import CameraIntrinsics

    from lelab import server, tracking_studio

    monkeypatch.setattr(tracking_studio, "PROFILES_DIR", tmp_path / "profiles")
    monkeypatch.setattr(tracking_studio, "JOBS_DIR", tmp_path / "jobs")
    monkeypatch.setattr(tracking_studio, "_intrinsics_sessions", {})

    k = np.array([[720.0, 0.0, 320.0], [0.0, 720.0, 240.0], [0.0, 0.0, 1.0]])
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    paper = cv2.aruco.CharucoBoard((7, 5), 0.030, 0.022, dictionary).generateImage((700, 500))
    samples = []
    for rotation, translation in (
        ((0.05, -0.05, 0), (-0.16, -0.14, 0.48)),
        ((-0.15, 0.12, 0.1), (0.02, -0.12, 0.55)),
        ((0.20, 0.12, -0.1), (-0.18, -0.02, 0.58)),
        ((-0.12, -0.18, 0.2), (-0.02, -0.04, 0.52)),
        ((0.15, 0.05, -0.25), (-0.14, -0.16, 0.56)),
        ((0.02, 0.22, 0.15), (-0.04, -0.15, 0.60)),
    ):
        image = _render_charuco_view(640, 480, k, np.array(rotation), np.array(translation), paper)
        # The fixed tags stay visible. IDs 6 and 7 are also present on the printed board.
        for marker_id, x in ((6, 50), (7, 235), (100, 525)):
            marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 32)
            image[432:478, x - 7:x + 39] = 255
            image[439:471, x:x + 32] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        samples.append(image)
    empty = np.full_like(samples[0], 235)
    retaken_frame = samples[1].copy()
    retaken_frame[:12, :12] = 200
    frames = iter([empty, empty, samples[0], samples[0], samples[1], retaken_frame, *samples[2:]])
    opened, closed = [], []

    class MockCamera:
        def __init__(self, spec):
            opened.append(spec["device"])

        def read(self):
            return time.monotonic(), next(frames)

        def close(self):
            closed.append(True)

    monkeypatch.setattr(camera_module, "UvcCamera", MockCamera)
    client = TestClient(server.app)
    root = "/mocopi-recording/tracking/calibration/intrinsics"
    start = client.post(root + "/start", json={
        "guided": True,
        "camera": {"device": "mock-head", "width": 640, "height": 480, "fps": 30},
    })
    assert start.status_code == 200, start.text
    session_id = start.json()["session_id"]
    url = f"{root}/{session_id}"

    assert client.post(url + "/retake-last").status_code == 409
    preview = client.post(url + "/capture", json={"preview_only": True})
    assert preview.json()["captured"] == 0
    rejected = client.post(url + "/capture", json={}).json()
    assert not rejected["accepted"] and rejected["reason"] == "board_not_found"
    assert rejected["preview_url"] != preview.json()["preview_url"]

    first = client.post(url + "/capture", json={}).json()
    assert first["accepted"] and first["captured"] == 1 and first["corners_found"] >= 18
    assert client.post(url + "/finish", json={}).status_code == 400
    duplicate = client.post(url + "/capture", json={}).json()
    assert not duplicate["accepted"] and duplicate["reason"] == "similar_view" and duplicate["captured"] == 1

    second = client.post(url + "/capture", json={}).json()
    assert second["accepted"] and second["captured"] == 2
    original = tmp_path / "jobs" / f"intrinsics-{session_id}" / "frame_001.png"
    original_png = original.read_bytes()
    assert client.post(url + "/retake-last").json() == {"captured": 1}
    for count in range(2, 7):
        photo = client.post(url + "/capture", json={}).json()
        assert photo["accepted"] and photo["captured"] == count, photo
        assert photo["ready_to_finish"] == (count == 6), photo

    saved = client.post(url + "/finish", json={})
    assert saved.status_code == 200, saved.text
    profile = json.loads(Path(saved.json()["path"]).read_text())
    assert profile["camera_device_id"].startswith("uvc:mock-head/")
    assert profile["board_spec"]["accepted_views"] == 6
    image_names = profile["board_spec"]["calibration_frames"]
    assert image_names == ["frame_000.png", *(f"frame_{i:03d}.png" for i in range(2, 7))]
    assert original.read_bytes() == original_png
    images, capture_id = tracking_studio._find_camera_calibration_images(CameraIntrinsics.from_dict(profile))
    assert capture_id == session_id and len(images) == 6
    np.testing.assert_array_equal(images[1], retaken_frame)
    assert saved.json()["reprojection_error_px"] < 1.0
    assert len(opened) == len(closed) == 10


def test_single_housing_tag_and_intermittent_table_tag(tmp_path, monkeypatch):
    from telegrip.mocopi.apriltag import MarkerBoardConfig
    from telegrip.mocopi.calibration_vision import CameraIntrinsics, HeadCameraExtrinsic

    from lelab import server, tracking_studio

    monkeypatch.setattr(tracking_studio, "PROFILES_DIR", tmp_path / "profiles")
    monkeypatch.setattr(tracking_studio, "JOBS_DIR", tmp_path / "jobs")
    (tmp_path / "jobs").mkdir()
    board = build_default_cad_marker_config(fixed_side_size_m=0.045)
    side_marker = board.by_id()[3]
    side_marker.body_from_marker = pose([0.01, 0.02, 0.02], Rotation.from_euler("y", 35, degrees=True).as_quat())
    board.by_id()[2].body_from_marker = pose([-0.10, 0, 0], [0, 0, 0, 1])
    source_board = board.save(tmp_path / "jobs" / "source-board.json")
    k = np.array([[810.0, 0.0, 320.0], [0.0, 810.0, 240.0], [0.0, 0.0, 1.0]])
    camera = {"device": "fake", "width": 640, "height": 480, "fps": 30}
    world_from_cam = pose([0.0, 0.22, 0.95], Rotation.from_euler("x", 180, degrees=True).as_quat())
    cam_from_world = inverse(world_from_cam)
    intr = CameraIntrinsics(k, np.zeros(5), (640, 480), 30, "synthetic", "fake", 0.0, "imported")
    ext = HeadCameraExtrinsic(world_from_cam, cam_from_world, intr.calibration_id, board.table_sha256(),
                             0.0, [100, 101, 102, 103], "synthetic")
    intr_path = intr.save(tmp_path / "jobs" / "intrinsics.json")
    ext_path = ext.save(tmp_path / "jobs" / "extrinsics.json")
    body = pose([0.0, 0.20, 0.40], [0, 0, 0, 1])
    without_anchor = _render_apriltags_scene(640, 480, k, cam_from_world, board, body_l=body,
                                            visible_ids={2, 100, 101, 103})
    side_only = _render_apriltags_scene(640, 480, k, cam_from_world, board, body_l=body,
                                       visible_ids={3, 100, 101, 103})
    side_with_102 = _render_apriltags_scene(640, 480, k, cam_from_world, board, body_l=body,
                                           visible_ids={3, 100, 101, 102, 103})
    client = TestClient(server.app)
    root = "/mocopi-recording/tracking"
    anchor_url = root + "/calibration/boards/use-anchor"
    for invalid_id in (0, 7, 102):
        invalid = client.post(anchor_url, json={"board_path": str(source_board), "side": "left", "marker_id": invalid_id})
        assert invalid.status_code == 400
    selected = client.post(anchor_url, json={"board_path": str(source_board), "side": "left", "marker_id": 3})
    assert selected.status_code == 200, selected.text
    selected_path = selected.json()["path"]
    selected_board = MarkerBoardConfig.load(selected_path)
    assert [m.marker_id for m in selected_board.markers_for("left")] == [3]
    assert selected_board.table_sha256() == board.table_sha256()
    assert selected_board.gripper_sha256("right") == board.gripper_sha256("right")
    assert [m.marker_id for m in MarkerBoardConfig.load(source_board).markers_for("left")] == [2, 3]
    reselect = client.post(anchor_url, json={"board_path": selected_path, "side": "left", "marker_id": 2})
    assert reselect.status_code == 200, reselect.text
    assert [m.marker_id for m in MarkerBoardConfig.load(reselect.json()["path"]).markers_for("left")] == [2]

    def burst(_camera, count, *, spacing_s):
        assert count == 5 and spacing_s > 0
        return [without_anchor, without_anchor, side_only, without_anchor, without_anchor]

    vision = {"camera": camera, "intrinsics_path": str(intr_path), "extrinsics_path": str(ext_path),
              "board_path": selected_path}
    monkeypatch.setattr(tracking_studio, "_load_camera_frames", burst)
    shot = client.post(root + "/apriltag/detect-frame", json={**vision, "calibration_side": "left"})
    assert shot.status_code == 200, shot.text
    data = shot.json()
    assert data["body_estimates"]["left"]["visible_marker_ids"] == [3]
    assert not data["body_estimates"]["left"]["single_marker_ambiguous"]
    assert set(data["camera_monitor"]["visible_ids"]) == {100, 101, 103}

    def samples(_camera, count, *, spacing_s):
        frames = [side_only, side_with_102, without_anchor, without_anchor, side_only]
        yield from ((i * 0.12, frames[i % len(frames)]) for i in range(count))

    monkeypatch.setattr(tracking_studio, "_iter_camera_frames", samples)
    check = client.post(root + "/apriltag/check-visibility", json={**vision, "active_sides": ["left"]})
    assert check.status_code == 200, check.text
    report = check.json()
    assert report["frames"] == report["table_verified_frames"] == 40
    assert not report["camera_moved"]
    assert {row["id"]: row["frames"] for row in report["table_markers"]} == {100: 40, 101: 40, 102: 8, 103: 40}
    assert report["sides"]["left"]["valid_frames"] == 24
    assert report["sides"]["left"]["longest_untracked_ms"] == 240


def test_lelab_tracking_studio_end_to_end(tmp_path, monkeypatch):
    from lelab import mocopi_recording, server, tracking_studio

    monkeypatch.setattr(tracking_studio, "PROFILES_DIR", tmp_path / "profiles")
    monkeypatch.setattr(tracking_studio, "JOBS_DIR", tmp_path / "jobs")
    monkeypatch.setattr(tracking_studio, "HF_LEROBOT_HOME", tmp_path / "lerobot_home")
    monkeypatch.setattr(tracking_studio, "WORKSPACE", Path(__file__).resolve().parents[2])
    monkeypatch.setattr(mocopi_recording, "STATE_DIR", tmp_path / "rec_state")

    client = TestClient(server.app)

    # 1. State endpoint
    st = client.get("/mocopi-recording/tracking/state")
    assert st.status_code == 200
    st_data = st.json()
    assert len(st_data["tracking_modes"]) == 5
    assert any(m["id"] == "trajectory-opt" for m in st_data["ik_modes"])

    # 2. AprilTag printable pack generation + artifact download
    gen = client.post("/mocopi-recording/tracking/apriltag/generate", json={"dpi": 200})
    assert gen.status_code == 200, gen.text
    gen_data = gen.json()
    assert gen_data["marker_count"] == 8
    assert (tmp_path / "jobs" / gen_data["job_id"] / "manifest.json").is_file()
    assert (tmp_path / "jobs" / gen_data["job_id"] / "dual_scorpion_apriltag_sheet_a4.pdf").is_file()
    sheet_url = gen_data["urls"]["charuco_png"]
    sheet_resp = client.get(sheet_url)
    assert sheet_resp.status_code == 200 and len(sheet_resp.content) > 1000
    charuco = cv2.imdecode(np.frombuffer(sheet_resp.content, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)

    # 3. Interactive Intrinsics Calibration
    intrinsic_truth = np.array([[720.0, 0.0, 320.0], [0.0, 720.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
    camera = {"device": "fake", "name": "Head", "width": 640, "height": 480, "fps": 30}
    s_resp = client.post("/mocopi-recording/tracking/calibration/intrinsics/start", json={"name": "test_cam", "camera": camera})
    assert s_resp.status_code == 200
    sid = s_resp.json()["session_id"]

    poses_charuco = [
        (np.array([0.05, -0.05, 0.0]), np.array([-0.16, -0.14, 0.48])),
        (np.array([-0.15, 0.12, 0.1]), np.array([0.02, -0.12, 0.55])),
        (np.array([0.20, 0.12, -0.1]), np.array([-0.18, -0.02, 0.58])),
        (np.array([-0.12, -0.18, 0.2]), np.array([-0.02, -0.04, 0.52])),
        (np.array([0.15, 0.05, -0.25]), np.array([-0.14, -0.16, 0.56])),
        (np.array([0.02, 0.22, 0.15]), np.array([-0.04, -0.15, 0.60])),
    ]
    for i, (rv, tv) in enumerate(poses_charuco):
        img = _render_charuco_view(640, 480, intrinsic_truth, rv.reshape(3, 1), tv.reshape(3, 1), charuco)
        img_file = tmp_path / "jobs" / f"charuco_{i}.png"
        cv2.imwrite(str(img_file), img)
        cap_resp = client.post(
            f"/mocopi-recording/tracking/calibration/intrinsics/{sid}/capture",
            json={"image_path": str(img_file)},
        )
        assert cap_resp.status_code == 200
        assert cap_resp.json()["accepted"] is True

    fin_resp = client.post(f"/mocopi-recording/tracking/calibration/intrinsics/{sid}/finish", json={})
    assert fin_resp.status_code == 200, fin_resp.text
    intr_path = fin_resp.json()["path"]
    assert fin_resp.json()["reprojection_error_px"] < 2.0
    assert json.loads(Path(intr_path).read_text())["camera_device_id"].startswith("uvc:fake/")

    # 4. Head Camera Extrinsics Calibration via Table AprilTags
    board = build_default_cad_marker_config()
    cam_from_world = inverse(pose([0.0, 0.22, 0.95], Rotation.from_euler("xyz", [180.0, 0.0, 0.0], degrees=True).as_quat()))
    table_img = _render_apriltags_scene(640, 480, intrinsic_truth, cam_from_world, board)
    table_img_file = tmp_path / "jobs" / "table_ext.png"
    cv2.imwrite(str(table_img_file), table_img)
    wrong_mode = client.post("/mocopi-recording/tracking/calibration/extrinsics/calibrate", json={
        "intrinsics_path": intr_path, "image_path": str(table_img_file), "camera": {**camera, "fps": 25},
    })
    assert wrong_mode.status_code == 400 and "mode changed" in wrong_mode.json()["detail"]
    ext_resp = client.post(
        "/mocopi-recording/tracking/calibration/extrinsics/calibrate",
        json={
            "name": "test_ext",
            "intrinsics_path": intr_path,
            "image_path": str(table_img_file),
            "max_reprojection_error_px": 5.0,
        },
    )
    assert ext_resp.status_code == 200, ext_resp.text
    ext_path = ext_resp.json()["path"]
    assert set(ext_resp.json()["detected_table_markers"]) == {100, 101, 102, 103}
    monkeypatch.setattr(tracking_studio, "_load_camera_frames", lambda _camera, count, **_kwargs: [table_img] * count)
    auto_table = client.post("/mocopi-recording/tracking/calibration/extrinsics/fit-visible-table", json={
        "intrinsics_path": intr_path, "camera": camera,
    })
    assert auto_table.status_code == 200, auto_table.text
    table_data = auto_table.json()
    assert table_data["reference_marker_id"] == 103
    assert table_data["black_edge_sizes_mm"] == [65.0]
    assert client.get(table_data["preview_url"]).status_code == 200
    calibration_state = client.get("/mocopi-recording/tracking/state").json()
    layout = next(p for p in calibration_state["profiles"]["boards"] if p["path"] == table_data["board_path"])
    extrinsic_doc = json.loads(Path(table_data["path"]).read_text())
    assert extrinsic_doc["board_sha256"] == layout["meta"]["table_sha256"]

    # 5. Live Frame Detection Overlay
    det_resp = client.post(
        "/mocopi-recording/tracking/apriltag/detect-frame",
        json={"image_path": str(table_img_file), "intrinsics_path": intr_path, "extrinsics_path": ext_path},
    )
    assert det_resp.status_code == 200
    assert det_resp.json()["count"] == 4
    assert det_resp.json()["housing_markers"] == {"left": [2, 3], "right": [6, 7]}
    assert client.get(det_resp.json()["annotated_url"]).status_code == 200

    # 6. IMU Probe & Stationary Calibration
    imu_file = tmp_path / "jobs" / "imu_stat.jsonl"
    imu_rows = [
        {"timestamp_s": k * 0.01, "side": "left", "accel_mps2": [0.0, 0.0, 9.81], "gyro_rads": [0.002, -0.001, 0.0]}
        for k in range(80)
    ]
    imu_file.write_text("\n".join(json.dumps(r) for r in imu_rows) + "\n")
    imu_probe = client.post(
        "/mocopi-recording/tracking/imu/probe",
        json={"source_type": "jsonl", "jsonl_path": str(imu_file), "side": "left"},
    )
    assert imu_probe.status_code == 200 and imu_probe.json()["connected"] is True
    imu_cal = client.post(
        "/mocopi-recording/tracking/imu/calibrate-stationary",
        json={"source_type": "jsonl", "jsonl_path": str(imu_file), "side": "left"},
    )
    assert imu_cal.status_code == 200

    # 7. Mock camera -> calibrated optical plan and synchronized MuJoCo video.
    cfg = tracking_studio._config()
    sim = FullMujocoSimulation({**cfg["robot"], "fixed_gripper_tcp": True, "start_pose": "neutral"}, gui=False)
    try:
        centers = {side: sim.arms[side].solver.fk_solver.compute([20, 0, 0, -45, 0, -25, 0, 0])
                   for side in ("left", "right")}
    finally:
        sim.close()
    # An optically visible calibration fixture attached to the known robot TCP.
    # Its marker placement is measured by construction in this synthetic test.
    for side, (pos, quat) in centers.items():
        body = pose(pos, quat) @ inverse(board.body_from_tcp[side])
        markers = [marker for marker in board.markers_for(side) if marker.rigidity == "fixed_body"]
        for marker, shift, tilt in zip(markers, ([0.0, 0.10, 0.04], [0.0, 0.17, 0.04]), (-30, 30), strict=True):
            marker.size_m = 0.038
            marker.body_from_marker = inverse(body) @ pose(pos + shift, Rotation.from_euler("y", tilt, degrees=True).as_quat())
    board_result = client.post("/mocopi-recording/tracking/calibration/boards/save", json=board.to_dict())
    assert board_result.status_code == 200, board_result.text
    board_path = board_result.json()["path"]
    base = client.post("/mocopi-recording/tracking/calibration/base/register", json={
        "table_origin_in_robot_base_m": [0, 0, 0], "measurement_basis": "synthetic shared base fixture",
        "board_path": board_path,
    })
    assert base.status_code == 200, base.text
    base_path = base.json()["path"]
    tcp_paths = {}
    rng = np.random.default_rng(70)
    for side in ("left", "right"):
        expected = board.body_from_tcp[side]
        contact = np.array([0.01, 0.06, -0.02])
        offset = expected[:3, 3] + expected[:3, :3] @ contact
        centre = np.array([0.1, 0.2, 0.25])

        def samples(count, centre, offset):
            rotations = Rotation.from_rotvec(rng.uniform(-0.65, 0.65, size=(count, 3)))
            return [pose(centre - rotation.apply(offset), rotation.as_quat()) for rotation in rotations]

        fit, check = samples(18, centre, offset), samples(12, centre, offset)

        def keyed(poses, expected):
            return [[tf.tolist(), Rotation.from_matrix((tf @ expected)[:3, :3]).as_quat().tolist()] for tf in poses]

        calibrated = client.post("/mocopi-recording/tracking/calibration/tcp/optical", json={
            "side": side, "intrinsics_path": intr_path, "extrinsics_path": ext_path,
            "board_path": board_path,
            "fit": [tf.tolist() for tf in fit], "validation": [tf.tolist() for tf in check],
            "orientation_fit": keyed(fit, expected), "orientation_validation": keyed(check, expected),
            "tcp_to_contact_m": contact.tolist(), "fixture_description": "synthetic keyed TCP fixture",
        })
        assert calibrated.status_code == 200, calibrated.text
        np.testing.assert_allclose(calibrated.json()["body_from_tcp"], expected, atol=1e-9)
        tcp_paths[f"tcp_{side}_path"] = calibrated.json()["path"]
    p0_l, q0_l = centers["left"]
    p0_r, q0_r = centers["right"]

    synth_frames = []
    for k in range(10):
        s = k / 9.0
        tcp_l = pose(p0_l + np.array([-0.012 * s, 0.008 * s, 0.0]), q0_l)
        tcp_r = pose(p0_r + np.array([0.012 * s, 0.008 * s, 0.0]), q0_r)
        bl = tcp_l @ inverse(board.body_from_tcp["left"])
        br = tcp_r @ inverse(board.body_from_tcp["right"])
        synth_frames.append(_render_apriltags_scene(640, 480, intrinsic_truth, cam_from_world, board, body_l=bl, body_r=br))

    idx_box = {"i": 0}

    class FakeCam:
        def read(self):
            time.sleep(1 / 30)
            i = min(idx_box["i"], len(synth_frames) - 1)
            idx_box["i"] += 1
            return time.monotonic(), synth_frames[i].copy()

        def release(self):
            pass

    from telegrip.mocopi.dataset.gripper_bundle import SCHEMA, model_identity, signature

    class FakeEncoder:
        def read(self):
            return time.monotonic(), {"count": 1100, "read_duration_s": 0.0}

    profiles, accessory_streams, devices = {}, {}, {}
    for side in centers:
        identifiers = {"sensor_id": f"fake-{side}-encoder", "mount_id": f"fake-{side}-gripper"}
        profiles[side] = {**identifiers, "source_from_tcp": np.eye(4).tolist(), "gripper": {
            "human_calibration_sha256": "fake-encoder-calibration", "human_count_to_angle_deg": [[1000, 0], [2000, 30]],
            "angle_to_robot_joint_deg": [[0, 0], [30, -30]], "safe_robot_joint_deg": [-30, 0],
        }}
        accessory_streams[f"gripper_{side}"] = (FakeEncoder(), 1 / 100, {**identifiers,
            "calibration_sha256": "fake-encoder-calibration", "invert": False})
        devices[side] = {**identifiers, "port": "/dev/fake", "motor_calibration": "mock.json"}
    encoder_calibration = {"schema": SCHEMA, "status": "validated", "robot": model_identity(cfg),
                           "robot_from_world": np.eye(4).tolist(), "sides": profiles}
    encoder_calibration["calibration_id"] = signature(encoder_calibration)
    encoder_path = tmp_path / "jobs" / "fake-encoder-calibration.json"
    encoder_path.write_text(json.dumps(encoder_calibration))
    monkeypatch.setattr(tracking_studio, "capture_source_factory", lambda _req: (FakeCam(), None, accessory_streams))
    cap_start = client.post(
        "/mocopi-recording/tracking/capture/start",
        json={
            "repo_id": "local/gui-mode-c",
            "task": "Pick cube GUI test",
            "tracking_mode": "mode_c_apriltag",
            "ik_mode": "trajectory-opt",
            "tcp_offset_mode": "optical_pivot",
            "active_sides": ["left", "right"],
            "fps": 30,
            "episode_time_s": 2.0,
            "camera": camera,
            "intrinsics_path": intr_path,
            "extrinsics_path": ext_path,
            "base_registration_path": base_path,
            "board_path": board_path,
            **tcp_paths,
            "imu_source_type": "none",
            "grippers": devices,
            "encoder_calibration_path": str(encoder_path),
            "export_dataset": True,
        },
    )
    assert cap_start.status_code == 200, cap_start.text
    cid = cap_start.json()["capture_id"]
    time.sleep(0.4)
    cap_done = client.post(f"/mocopi-recording/tracking/capture/{cid}/stop")
    assert cap_done.status_code == 200
    done_data = cap_done.json()
    wait_until = time.monotonic() + 60
    while done_data["active"] and time.monotonic() < wait_until:
        time.sleep(0.1)
        cap_done = client.get(f"/mocopi-recording/tracking/capture/{cid}")
        assert cap_done.status_code == 200
        done_data = cap_done.json()
    assert done_data["phase"] == "completed", done_data
    conv = done_data["convert_result"]
    assert conv["video_url"] and client.get(conv["video_url"]).status_code == 200
    assert conv["dataset_manifest"]["repo_id"] == "local/gui-mode-c"
    assert conv["dataset_manifest"]["capture_source"] == "fake"
    raw_dir = Path(done_data["raw_dir"])
    assert (raw_dir / "apriltag.jsonl").is_file()
    original = (raw_dir / "session.json").read_bytes()
    camera_rows = [json.loads(line) for line in (raw_dir / "camera.jsonl").read_text().splitlines()]
    assert len(camera_rows) == json.loads(original)["camera_frames"]
    assert all(a["timestamp_s"] < b["timestamp_s"] for a, b in zip(camera_rows, camera_rows[1:], strict=False))
    assert Path(conv["plan_path"]).is_file()

    # Adoption survives independently of the immutable camera and sensor files.
    takes = client.get("/mocopi-recording/tracking/captures")
    assert takes.status_code == 200 and takes.json()[0]["capture_id"] == cid
    selection_url = f"/mocopi-recording/tracking/captures/{cid}/selection"
    assert client.post(selection_url, json={"selection": "discarded"}).json()["selection"] == "discarded"
    batch_options = {
        "capture_ids": [cid],
        "options": {
            "tracking_mode": "mode_c_apriltag", "ik_mode": "temporal-7dof", "tcp_offset_mode": "optical_pivot",
            "intrinsics_path": intr_path, "extrinsics_path": ext_path, "base_registration_path": base_path,
            "board_path": board_path, "encoder_calibration_path": str(encoder_path), "export_video": False, **tcp_paths,
        },
    }
    batch_url = "/mocopi-recording/tracking/conversion-jobs"
    assert client.post(batch_url, json=batch_options).status_code == 400
    assert client.post(selection_url, json={"selection": "accepted"}).json()["selection"] == "accepted"
    assert (raw_dir / "session.json").read_bytes() == original
    batch_response = client.post(batch_url, json=batch_options)
    assert batch_response.status_code == 200, batch_response.text
    batch = batch_response.json()
    wait_until = time.monotonic() + 30
    while batch["status"] == "running" and time.monotonic() < wait_until:
        time.sleep(0.1)
        batch = client.get(f"{batch_url}/{batch['job_id']}").json()
    assert batch["status"] == "completed", batch
    assert Path(batch["results"][0]["result"]["plan_path"]).is_file()

    # 8. Compare Modes (Experiment E) & Experiment A Evaluation on the captured take
    cmp_resp = client.post(
        "/mocopi-recording/tracking/compare-modes",
        json={
            "raw_dir": done_data["raw_dir"],
            "tracking_modes": ["mode_c_apriltag"],
            "ik_modes": ["hand-6dof", "temporal-7dof", "trajectory-opt"],
            "active_sides": ["left", "right"],
            "fps": 30,
            "intrinsics_path": intr_path,
            "extrinsics_path": ext_path,
            "base_registration_path": base_path,
            "board_path": board_path,
            "tcp_offset_mode": "optical_pivot",
            **tcp_paths,
        },
    )
    assert cmp_resp.status_code == 200, cmp_resp.text
    cmp_data = cmp_resp.json()
    assert client.get(cmp_data["plot_url"]).status_code == 200
    assert client.get(cmp_data["csv_url"]).status_code == 200

    exp_a = client.post(
        "/mocopi-recording/tracking/evaluate-experiment",
        json={
            "experiment": "A",
            "plan_path": conv["plan_path"],
            "side": "left",
            "axis": "x",
            "measured_distance_m": 0.06,
        },
    )
    assert exp_a.status_code == 200
    assert exp_a.json()["ground_truth_status"] == "nominal_synthetic_reference"
    assert client.get(exp_a.json()["report_url"]).status_code == 200
    review = client.get(conv["review_url"], params={"side": "left"})
    assert review.status_code == 200, review.text
    assert len(review.json()["robot_deg"][0]["left"]) == 8


def test_live_monitor_dual_imu_separation_and_magnetic_eval(tmp_path, monkeypatch):
    from types import SimpleNamespace

    from telegrip.mocopi.calibration_vision import (
        CameraIntrinsics,
        HeadCameraExtrinsic,
        fit_visible_table_layout,
    )
    from telegrip.mocopi.imu import GripperImuSample

    from lelab import mocopi_recording, server, tracking_studio

    monkeypatch.setattr(tracking_studio, "PROFILES_DIR", tmp_path / "profiles")
    monkeypatch.setattr(tracking_studio, "JOBS_DIR", tmp_path / "jobs")
    monkeypatch.setattr(tracking_studio, "HF_LEROBOT_HOME", tmp_path / "lerobot_home")
    monkeypatch.setattr(tracking_studio, "WORKSPACE", Path(__file__).resolve().parents[2])
    monkeypatch.setattr(mocopi_recording, "STATE_DIR", tmp_path / "rec_state")

    board = build_default_cad_marker_config()
    intrinsic_truth = np.array([[720.0, 0.0, 320.0], [0.0, 720.0, 240.0], [0.0, 0.0, 1.0]], dtype=float)
    camera = {"device": "fake", "name": "Head", "width": 640, "height": 480, "fps": 30}
    intr = CameraIntrinsics(
        intrinsic_truth,
        np.zeros(5),
        (640, 480),
        30.0,
        "2026-12-07T00:00:00+00:00",
        tracking_studio._uvc_calibration_id(tracking_studio.PhysicalCameraSettings(**camera)),
        0.2,
        "synthetic",
    )
    intr_path = tmp_path / "profiles" / "intrinsics" / "intr.json"
    intr.save(intr_path)
    cam_from_world = inverse(pose([0.0, 0.22, 0.95], Rotation.from_euler("xyz", [180, 0, 0], degrees=True).as_quat()))
    board_path = tmp_path / "profiles" / "boards" / "board.json"
    board_path.parent.mkdir(parents=True, exist_ok=True)
    board_path.write_text(json.dumps(board.to_dict()))

    left_body = pose([-0.14, 0.22, 0.16], np.array([0.0, 0.0, 0.0, 1.0]))
    right_body = pose([0.14, 0.22, 0.16], np.array([0.0, 0.0, 0.0, 1.0]))
    scene_img = _render_apriltags_scene(640, 480, intrinsic_truth, cam_from_world, board, body_l=left_body, body_r=right_body)
    board_table, ext, *_ = fit_visible_table_layout([scene_img, scene_img, scene_img], intr, board)
    assert isinstance(ext, HeadCameraExtrinsic)
    ext_path = tmp_path / "profiles" / "extrinsics" / "ext.json"
    ext.save(ext_path)
    board_table_path = tmp_path / "profiles" / "boards" / "table_board.json"
    board_table_path.write_text(json.dumps(board_table.to_dict()))

    img_file = tmp_path / "jobs" / "detect_scene.png"
    img_file.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(img_file), scene_img)

    client = TestClient(server.app)

    # 1. Per-marker diagnostics in detect-frame
    det_resp = client.post(
        "/mocopi-recording/tracking/apriltag/detect-frame",
        json={
            "image_path": str(img_file),
            "intrinsics_path": str(intr_path),
            "extrinsics_path": str(ext_path),
            "board_path": str(board_table_path),
        },
    )
    assert det_resp.status_code == 200, det_resp.text
    det_data = det_resp.json()
    assert "marker_diagnostics" in det_data
    by_mid = {row["marker_id"]: row for row in det_data["marker_diagnostics"]}
    assert {2, 6, 100, 101} <= set(by_mid)
    assert by_mid[100]["detected"] is True
    assert by_mid[100]["incidence_deg"] is not None
    assert by_mid[100]["pose_confidence"] == 1.0

    # 2. Per-marker diagnostics in check-visibility
    class StaticHeadCap:
        def __init__(self, _spec):
            self.closed = False

        def read(self):
            return time.monotonic(), scene_img.copy()

        def close(self):
            self.closed = True

    monkeypatch.setattr("telegrip.mocopi.camera.UvcCamera", StaticHeadCap)
    vis_resp = client.post(
        "/mocopi-recording/tracking/apriltag/check-visibility",
        json={
            "camera": camera,
            "intrinsics_path": str(intr_path),
            "extrinsics_path": str(ext_path),
            "board_path": str(board_table_path),
            "active_sides": ["left", "right"],
        },
    )
    assert vis_resp.status_code == 200, vis_resp.text
    vis_data = vis_resp.json()
    assert vis_data["table_markers"][0]["detection_rate"] >= 0.9
    assert vis_data["sides"]["left"]["detection_rate"] >= 0.0
    assert "mean_pose_confidence" in vis_data["sides"]["left"]

    # 3. Live Multi-Sensor Monitor lifecycle + busy locking + clean close
    closed_flags: list[str] = []

    class FakeMonCam:
        def __init__(self, tag: str, frame: np.ndarray):
            self.tag = tag
            self.frame = frame

        def read(self):
            time.sleep(0.01)
            return time.monotonic(), self.frame.copy()

        def close(self):
            closed_flags.append(self.tag)

    class FakeMonEncoder:
        def __init__(self, side: str, count: int):
            self.side = side
            self.count = count

        def read(self):
            return time.monotonic(), {"count": self.count, "read_duration_s": 0.0}

        def close(self):
            closed_flags.append(f"enc_{self.side}")

    class FakeDualImu:
        def __init__(self):
            self.i = 0

        def read_batch(self):
            self.i += 1
            now = time.monotonic()
            return [
                GripperImuSample(now, "left", accel_mps2=np.array([0.0, 0.0, 9.81]), gyro_rads=np.array([0.05, 0.0, 0.0])),
                GripperImuSample(now + 0.001, "right", accel_mps2=np.array([0.0, 0.0, 9.81]), gyro_rads=np.array([0.0, -0.05, 0.0])),
            ]

        def status(self):
            return {
                "left": {"connected": True, "received": self.i},
                "right": {"connected": True, "received": self.i},
            }

        def close(self):
            closed_flags.append("imu")

    class FakeMocopiRx:
        def __init__(self):
            self.f = 0

        def poll(self):
            self.f += 1
            return [SimpleNamespace(valid=True, stream_epoch=1, frame_id=self.f, timestamp=time.monotonic(), bones={"0": np.eye(4)})]

        def close(self):
            closed_flags.append("mocopi")

    wrist_img = np.full((240, 320, 3), 90, dtype=np.uint8)
    monkeypatch.setattr(
        tracking_studio,
        "live_monitor_source_factory",
        lambda _req: {
            "head": FakeMonCam("head", scene_img),
            "wrist_cameras": {"left": FakeMonCam("wrist_l", wrist_img), "right": FakeMonCam("wrist_r", wrist_img)},
            "grippers": {"left": FakeMonEncoder("left", 1500), "right": FakeMonEncoder("right", 1600)},
            "imu": FakeDualImu(),
            "mocopi": FakeMocopiRx(),
        },
    )

    mon_start = client.post(
        "/mocopi-recording/tracking/live-monitor/start",
        json={
            "active_sides": ["left", "right"],
            "camera": camera,
            "intrinsics_path": str(intr_path),
            "extrinsics_path": str(ext_path),
            "board_path": str(board_table_path),
            "imu_source_type": "udp",
        },
    )
    assert mon_start.status_code == 200, mon_start.text
    mid = mon_start.json()["monitor_id"]
    assert tracking_studio.capture_hardware_busy() is True
    assert client.get("/mocopi-recording/tracking/state").json()["active_live_monitor_id"] == mid

    # Second start must reject while monitor holds hardware
    assert client.post("/mocopi-recording/tracking/live-monitor/start", json={"active_sides": ["left"]}).status_code == 400

    deadline = time.monotonic() + 5.0
    mon_state = client.get(f"/mocopi-recording/tracking/live-monitor/{mid}").json()
    while time.monotonic() < deadline and (
        mon_state["head"]["frames"] < 1
        or not mon_state["wrist_cameras"].get("left", {}).get("connected")
        or not mon_state["encoders"].get("left", {}).get("connected")
        or mon_state["imu_streams"].get("left", {}).get("samples", 0) < 1
        or mon_state["mocopi"].get("frames", 0) < 1
    ):
        time.sleep(0.05)
        mon_state = client.get(f"/mocopi-recording/tracking/live-monitor/{mid}").json()

    assert mon_state["head"]["frames"] >= 1
    assert mon_state["wrist_cameras"]["left"]["connected"] is True
    assert mon_state["wrist_cameras"]["right"]["connected"] is True
    assert mon_state["encoders"]["left"]["count"] == 1500
    assert mon_state["encoders"]["right"]["count"] == 1600
    assert mon_state["imu_streams"]["left"]["samples"] >= 1
    assert mon_state["imu_streams"]["right"]["samples"] >= 1
    assert mon_state["mocopi"]["frames"] >= 1

    for role in ("head", "wrist_left", "wrist_right"):
        frame_resp = client.get(f"/mocopi-recording/tracking/live-monitor/{mid}/frame/{role}.jpg")
        assert frame_resp.status_code == 200, role
        assert frame_resp.content[:2] == b"\xff\xd8"

    mon_stop = client.post(f"/mocopi-recording/tracking/live-monitor/{mid}/stop")
    assert mon_stop.status_code == 200
    assert mon_stop.json()["active"] is False
    assert tracking_studio.capture_hardware_busy() is False
    assert {"head", "wrist_l", "wrist_r", "enc_left", "enc_right", "imu", "mocopi"} <= set(closed_flags)

    # 4. /capture/{cid}/wrist/{side}.jpg + dual imu_left/right.jsonl + /imu/compare-orientations
    cap_cam_idx = {"i": 0}

    class FakeCaptureCam:
        def read(self):
            time.sleep(1 / 30)
            cap_cam_idx["i"] += 1
            return time.monotonic(), scene_img.copy()

        def release(self):
            pass

    class FakeWristStreamCam:
        def read(self):
            time.sleep(1 / 30)
            return time.monotonic(), wrist_img.copy()

    class FakeDualCapImu:
        def read_batch(self):
            now = time.monotonic()
            return [
                GripperImuSample(now, "left", accel_mps2=np.array([0.0, 0.0, 9.81]), gyro_rads=np.zeros(3), orientation_xyzw=np.array([0.0, 0.0, 0.0, 1.0])),
                GripperImuSample(now + 0.001, "right", accel_mps2=np.array([0.0, 0.0, 9.81]), gyro_rads=np.zeros(3), orientation_xyzw=np.array([0.0, 0.0, 0.0, 1.0])),
            ]

        def close(self):
            pass

    monkeypatch.setattr(
        tracking_studio,
        "capture_source_factory",
        lambda _req: (
            FakeCaptureCam(),
            FakeDualCapImu(),
            {"wrist_left": (FakeWristStreamCam(), 0, {"width": 320, "height": 240, "fps": 30})},
        ),
    )
    cap_resp = client.post(
        "/mocopi-recording/tracking/capture/start",
        json={
            "tracking_mode": "mode_c_apriltag",
            "camera": camera,
            "intrinsics_path": str(intr_path),
            "extrinsics_path": str(ext_path),
            "board_path": str(board_table_path),
            "imu_source_type": "udp",
            "raw_only": True,
            "episode_time_s": 2.0,
        },
    )
    assert cap_resp.status_code == 200, cap_resp.text
    cid = cap_resp.json()["capture_id"]
    wrist_deadline = time.monotonic() + 3.0
    wrist_jpg = client.get(f"/mocopi-recording/tracking/capture/{cid}/wrist/left.jpg")
    while wrist_jpg.status_code == 404 and time.monotonic() < wrist_deadline:
        time.sleep(0.05)
        wrist_jpg = client.get(f"/mocopi-recording/tracking/capture/{cid}/wrist/left.jpg")
    assert wrist_jpg.status_code == 200 and wrist_jpg.content[:2] == b"\xff\xd8"

    time.sleep(0.25)
    client.post(f"/mocopi-recording/tracking/capture/{cid}/stop")
    wait_stop = time.monotonic() + 10.0
    cap_state = client.get(f"/mocopi-recording/tracking/capture/{cid}").json()
    while cap_state["active"] and time.monotonic() < wait_stop:
        time.sleep(0.05)
        cap_state = client.get(f"/mocopi-recording/tracking/capture/{cid}").json()
    raw_dir = Path(cap_state["raw_dir"])
    assert (raw_dir / "imu_left.jsonl").is_file()
    assert (raw_dir / "imu_right.jsonl").is_file()

    # Create raw dir testing /imu/compare-orientations with left magnetic drift vs clean right
    mag_raw = tmp_path / "jobs" / "mag_eval_take"
    mag_raw.mkdir(parents=True)
    (mag_raw / "session.json").write_text(json.dumps({"status": "complete", "board_sha256": board_table.content_sha256()}))
    tag_rows = []
    imu_l_rows = []
    imu_r_rows = []
    for k in range(31):
        t = k * (1.0 / 30.0)
        yaw = 15.0 * np.sin(2.0 * t)
        r_body = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
        tf = np.eye(4)
        tf[:3, :3] = r_body
        tag_rows.append({
            "timestamp_s": t,
            "camera_monitor": {"camera_moved": False},
            "poses": {
                "left": {"detected": True, "single_marker_ambiguous": False, "world_from_body": tf.tolist()},
                "right": {"detected": True, "single_marker_ambiguous": False, "world_from_body": tf.tolist()},
            },
        })
    for k in range(101):
        t = k * 0.01
        yaw = 15.0 * np.sin(2.0 * t)
        gz = np.deg2rad(15.0 * 2.0 * np.cos(2.0 * t))
        q_clean = Rotation.from_euler("z", yaw, degrees=True).as_quat().tolist()
        q_warp = Rotation.from_euler("z", yaw + 24.0 * t, degrees=True).as_quat().tolist()
        imu_l_rows.append({"timestamp_s": t, "side": "left", "accel_mps2": [0.0, 0.0, 9.80665], "gyro_rads": [0.0, 0.0, float(gz)], "orientation_xyzw": q_warp})
        imu_r_rows.append({"timestamp_s": t, "side": "right", "accel_mps2": [0.0, 0.0, 9.80665], "gyro_rads": [0.0, 0.0, float(gz)], "orientation_xyzw": q_clean})
    (mag_raw / "apriltag.jsonl").write_text("\n".join(json.dumps(r) for r in tag_rows) + "\n")
    (mag_raw / "imu_left.jsonl").write_text("\n".join(json.dumps(r) for r in imu_l_rows) + "\n")
    (mag_raw / "imu_right.jsonl").write_text("\n".join(json.dumps(r) for r in imu_r_rows) + "\n")

    eval_l = client.post("/mocopi-recording/tracking/imu/compare-orientations", json={"side": "left", "raw_dir": str(mag_raw)})
    assert eval_l.status_code == 200, eval_l.text
    eval_l_data = eval_l.json()
    assert eval_l_data["magnetic_interference_suspected"] is True
    assert eval_l_data["recommended_mode"] == "6axis_plus_apriltag"
    assert eval_l_data["imu_6axis"]["yaw_rmse_deg"] < 1.5
    assert client.get(eval_l_data["report_url"]).status_code == 200

    eval_r = client.post("/mocopi-recording/tracking/imu/compare-orientations", json={"side": "right", "raw_dir": str(mag_raw)})
    assert eval_r.status_code == 200, eval_r.text
    assert eval_r.json()["magnetic_interference_suspected"] is False


def test_cad_and_pivot_cad_tcp_endpoints_and_state_defaults(tmp_path, monkeypatch):
    from telegrip.mocopi.apriltag import MarkerBoardConfig
    from telegrip.mocopi.calibration_tcp import CAD_TCP_TO_CONTACT_M, CAD_TCP_TO_GRASP_BASE_M

    from lelab import server, tracking_studio

    monkeypatch.setattr(tracking_studio, "PROFILES_DIR", tmp_path / "profiles")
    monkeypatch.setattr(tracking_studio, "JOBS_DIR", tmp_path / "jobs")
    (tmp_path / "jobs").mkdir()
    board = build_default_cad_marker_config()
    board_path = board.save(tmp_path / "jobs" / "cad-board.json")

    client = TestClient(server.app)
    state_resp = client.get("/mocopi-recording/tracking/state")
    assert state_resp.status_code == 200
    state_data = state_resp.json()
    assert state_data["bleak_available"] is True
    for side in ("left", "right"):
        np.testing.assert_allclose(state_data["cad_tcp_defaults"][side]["tcp_to_contact_m"], CAD_TCP_TO_CONTACT_M[side])
        np.testing.assert_allclose(state_data["cad_tcp_defaults"][side]["tcp_to_grasp_m"], CAD_TCP_TO_GRASP_BASE_M[side])

    pure_cad = client.post("/mocopi-recording/tracking/calibration/tcp/cad", json={
        "side": "left",
        "board_path": str(board_path),
    })
    assert pure_cad.status_code == 200, pure_cad.text
    pure_data = pure_cad.json()
    assert pure_data["mode"] == "cad"
    np.testing.assert_allclose(pure_data["body_from_tcp"], board.body_from_tcp["left"], atol=1e-9)

    # Partial pivot sweeps must fail cleanly
    partial = client.post("/mocopi-recording/tracking/calibration/tcp/cad", json={
        "side": "left",
        "board_path": str(board_path),
        "fit": [np.eye(4).tolist()],
    })
    assert partial.status_code == 400

    # Pivot position + CAD axes without keyed XYZW fixture
    rng = np.random.default_rng(123)
    expected = board.body_from_tcp["right"]
    offset = expected[:3, 3] + expected[:3, :3] @ CAD_TCP_TO_CONTACT_M["right"]
    centre = np.array([0.08, 0.21, 0.24])

    def pivot_samples(count):
        rots = Rotation.from_rotvec(rng.uniform(-0.6, 0.6, size=(count, 3)))
        return [pose(centre - rot.apply(offset), rot.as_quat()).tolist() for rot in rots]

    pivot_cad = client.post("/mocopi-recording/tracking/calibration/tcp/cad", json={
        "side": "right",
        "board_path": str(board_path),
        "fit": pivot_samples(14),
        "validation": pivot_samples(9),
    })
    assert pivot_cad.status_code == 200, pivot_cad.text
    pivot_data = pivot_cad.json()
    assert pivot_data["mode"] == "pivot"
    np.testing.assert_allclose(np.asarray(pivot_data["body_from_tcp"])[:3, :3], expected[:3, :3], atol=1e-6)
    np.testing.assert_allclose(np.asarray(pivot_data["body_from_tcp"])[:3, 3], expected[:3, 3], atol=1e-3)

    # Verify use-anchor custom size_mm update and fast single-frame detect-frame path
    sized = client.post("/mocopi-recording/tracking/calibration/boards/use-anchor", json={
        "board_path": str(board_path),
        "side": "right",
        "marker_id": 7,
        "size_mm": 42.5,
    })
    assert sized.status_code == 200, sized.text
    assert sized.json()["size_mm"] == 42.5
    reloaded = MarkerBoardConfig.load(sized.json()["path"])
    assert abs(reloaded.by_id()[7].size_m - 0.0425) < 1e-9

    # fast=True requests single frame instead of 5-frame burst
    calls = []

    def single_frame(_cam):
        calls.append(1)
        return np.full((480, 640, 3), 200, dtype=np.uint8)

    monkeypatch.setattr(tracking_studio, "_load_single_camera_frame", single_frame)
    fast_shot = client.post("/mocopi-recording/tracking/apriltag/detect-frame", json={
        "camera": {"device": "fake", "width": 640, "height": 480, "fps": 30},
        "board_path": sized.json()["path"],
        "calibration_side": "right",
        "fast": True,
    })
    assert fast_shot.status_code == 200, fast_shot.text
    assert len(calls) == 1
    assert fast_shot.json()["housing_marker_sizes_mm"]["right"]["7"] == 42.5

    # Verify ruler-measured Marker-to-TCP calibration endpoint updates board orientation/size and saves marker profile
    measured = client.post("/mocopi-recording/tracking/calibration/tcp/measured", json={
        "side": "right",
        "marker_id": 7,
        "size_mm": 42.0,
        "face": "outer_side",
        "sticker_rotation_deg": 90,
        "tcp_in_marker_mm": [2.0, 18.0, -55.0],
        "board_path": str(board_path),
    })
    assert measured.status_code == 200, measured.text
    m_data = measured.json()
    assert m_data["mode"] == "marker"
    assert m_data["size_mm"] == 42.0
    m_board = MarkerBoardConfig.load(m_data["board_path"])
    assert [m.marker_id for m in m_board.markers_for("right")] == [7]
    assert abs(m_board.by_id()[7].size_m - 0.042) < 1e-9
    # Verify +Y_tcp aligns along +X_marker0 after 90deg clockwise rotation -> col 1 of body_from_marker is rotated properly
    m_tcp = np.asarray(m_data["marker_from_tcp"], dtype=float)
    np.testing.assert_allclose(m_tcp[:3, 3], [0.002, 0.018, -0.055], atol=1e-9)
    tcp_doc = json.loads(Path(m_data["path"]).read_text())
    assert tcp_doc["mode"] == "marker"
    assert tcp_doc["board_sha256"] == m_board.gripper_sha256("right")

    # Wrong side marker ID must fail cleanly with 400
    bad_marker = client.post("/mocopi-recording/tracking/calibration/tcp/measured", json={
        "side": "left",
        "marker_id": 7,
        "size_mm": 42.0,
        "face": "outer_side",
        "sticker_rotation_deg": 0,
        "tcp_in_marker_mm": [-2.0, 18.0, -55.0],
        "board_path": str(board_path),
    })
    assert bad_marker.status_code == 400


