"""LeLab routing and explicit Hub upload for managed sessions."""

import json
from hashlib import sha256
from io import BytesIO
from types import SimpleNamespace

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient


@pytest.fixture
def with_camera_view_mapping(tmp_path):
    from telegrip.mocopi.dataset.with_camera_cad import MJCF

    mapping = tmp_path / "view.yaml"
    mapping.write_text(
        json.dumps(
            {
                "mujoco_model_sha256": sha256(MJCF.read_bytes()).hexdigest(),
                "view_gripper_deg": {"left": {"closed": 0, "open": -45}, "right": {"closed": -45, "open": 0}},
            }
        ),
        encoding="utf-8",
    )
    return mapping


def test_settings_validation_and_missing_session(tmp_path, monkeypatch):
    from lelab import mocopi_recording

    monkeypatch.setattr(mocopi_recording, "STATE_DIR", tmp_path)
    app = FastAPI()
    app.include_router(mocopi_recording.router)
    client = TestClient(app)
    assert client.get("/mocopi-recording/sessions").json() == []
    assert client.get("/mocopi-recording/sessions/invalid").status_code == 404
    request = {
        "mode": "human-gripper",
        "repo_id": "local/demo",
        "task": "Pick cube",
        "reference_id": "reference",
        "camera": {"device": 0},
    }
    assert client.post("/mocopi-recording/start", json={**request, "num_episodes": 0}).status_code == 422
    assert client.post("/mocopi-recording/start", json={**request, "mode": "invalid"}).status_code == 422
    assert client.post("/mocopi-recording/start", json={**request, "fake": True}).status_code == 400


def test_gripper_closure_adjustment_applies_to_its_source_calibration(tmp_path, monkeypatch):
    from lelab import mocopi_recording as lab

    monkeypatch.setattr(lab, "STATE_DIR", tmp_path)
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    source_id = "a" * 64
    original = tmp_path / "calibration.json"
    original.write_text(json.dumps({"calibration_id": source_id}))
    unrelated = tmp_path / "different.json"
    unrelated.write_text(json.dumps({"calibration_id": "b" * 64}))
    assert lab._recording_gripper_calibration(str(original)) == str(original)
    adjusted = tmp_path / "jobs" / f"gripper-closure-{source_id}" / "calibration.json"
    adjusted.parent.mkdir(parents=True)
    adjusted.write_text(json.dumps({"gripper_closure": {"source_calibration_id": source_id}}))
    assert lab._recording_gripper_calibration(str(original)) == str(adjusted)
    assert lab._recording_gripper_calibration(str(unrelated)) == str(unrelated)


def test_rejected_take_exposes_seekable_camera_playback(tmp_path, monkeypatch):
    av = pytest.importorskip("av")
    from PIL import Image
    from telegrip.mocopi.dataset.capture import SCHEMA

    from lelab import mocopi_recording as lab

    session = tmp_path / ("a" * 32)
    raw = session / "attempt-0000" / "raw"
    (raw / "images").mkdir(parents=True)
    (raw / "wrist_right").mkdir()
    (raw / "session.json").write_text(
        json.dumps(
            {
                "schema": SCHEMA,
                "status": "complete",
                "camera_role": "head",
                "recording_start_s": 0,
                "accessories": {"wrist_right": {}},
            }
        )
    )
    for folder, stream, color in (("images", "camera", "red"), ("wrist_right", "wrist_right", "blue")):
        rows = []
        for index in range(3):
            file = f"{folder}/{index}.jpg"
            Image.new("RGB", (32, 24), color).save(raw / file)
            rows.append({"timestamp_s": index / 10, "file": file})
        (raw / f"{stream}.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
    row = {"attempt": 0, "status": "rejected", "raw": str(raw)}
    manager = SimpleNamespace(
        directory=session, settings=SimpleNamespace(fps=10), status=lambda: {"episodes": [row]}
    )
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path)
    monkeypatch.setattr(lab, "_manager", lambda _: manager)
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)
    url = f"/mocopi-recording/sessions/{session.name}/attempt/0/playback"
    prepared = client.post(url, json={})
    assert prepared.status_code == 200, prepared.text
    details = prepared.json()
    assert (details["frames"], details["fps"], details["motion"]) == (3, 10, None)
    video_url = f"{url}/{details['video_id']}.mp4"
    video = client.get(video_url)
    assert video.status_code == 200
    assert video.headers["content-type"] == "video/mp4"
    with av.open(BytesIO(video.content)) as container:
        assert len(list(container.decode(video=0))) == 3
    partial = client.get(video_url, headers={"Range": "bytes=0-31"})
    assert partial.status_code == 206
    assert partial.content == video.content[:32]
    assert client.post(url, json={}).json() == details


def test_cube_setup_checks_the_named_table_before_capture(tmp_path, monkeypatch):
    from lelab import mocopi_recording as lab

    monkeypatch.setattr(lab, "WORKSPACE", tmp_path)
    (tmp_path / "workcell.yaml").write_text(
        "schema: dual_scorpion.mocopi.obstacles.v1\n"
        "obstacles: [{name: bench, center_m: [0, 0, 0.08], half_size_m: [0.3, 0.2, 0.02]}]\n"
    )
    scene = tmp_path / "cube.yaml"
    profile = {
        "table_name": "bench",
        "cube_size_m": 0.04,
        "cube_mass_kg": 0.05,
        "surface_friction": 0.6,
        "lift_height_m": 0.03,
        "settle_s": 0.3,
        "placement_tolerance_m": 0.01,
        "cube_start_xy_m": [0.1, 0.0],
        "cube_goal_xy_m": [0.2, 0.05],
    }
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)
    url = "/mocopi-recording/cube-setup/check"
    request = {"side": "right", "obstacles": "workcell.yaml", "scene": "cube.yaml"}
    scene.write_text(json.dumps({**profile, "table_name": "wrong-bench"}))
    rejected = client.post(url, json=request)
    assert rejected.status_code == 400
    assert "wrong-bench" in rejected.json()["detail"]

    scene.write_text(json.dumps(profile))
    accepted = client.post(url, json=request)
    assert accepted.status_code == 200
    assert accepted.json() == {
        "table_name": "bench",
        "table_top_m": 0.1,
        "cube_start_xy_m": profile["cube_start_xy_m"],
        "cube_goal_xy_m": profile["cube_goal_xy_m"],
    }


def test_camera_test_and_robot_operations_share_device_ownership(tmp_path, monkeypatch):
    import time
    from threading import Event

    from telegrip.mocopi.dataset import camera_probe

    from lelab import (
        calibrate,
        mocopi_recording as lab,
        record,
        replay,
        rollout,
        scorpion_mapping,
        teleoperate,
    )

    started, release = Event(), Event()

    def measure(*_args, **_kwargs):
        started.set()
        assert release.wait(4)
        return {"passes": True}

    monkeypatch.setattr(lab, "STATE_DIR", tmp_path)
    monkeypatch.setattr(lab, "_jobs", {})
    monkeypatch.setattr(camera_probe, "run_camera_test", measure)
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)
    url = "/mocopi-recording/cameras/test"
    body = {"fake": True, "cameras": {"head": {"device": "mock"}}}
    with monkeypatch.context() as busy:
        busy.setattr(record, "recording_active", True)
        assert client.post(url, json=body).status_code == 400

    job = client.post(url, json=body)
    assert job.status_code == 200
    try:
        assert started.wait(2)
        assert client.post(url, json=body).status_code == 400
        results = [
            record.handle_start_recording(None),
            replay.handle_start_replay(None),
            rollout.handle_start_inference(None),
            scorpion_mapping.start_mapping_session(None),
            teleoperate.handle_start_teleoperation(None),
            calibrate.calibration_manager.start_calibration(None),
        ]
        assert all(not result["success"] and "camera test" in result["message"] for result in results)
    finally:
        release.set()
        deadline = time.monotonic() + 2
        while lab.active() and time.monotonic() < deadline:
            time.sleep(0.01)
    assert not lab.active()


def test_camera_identification_uses_usb_ports_and_releases_each_camera(tmp_path, monkeypatch):
    import numpy as np
    from telegrip.mocopi.dataset import camera_probe

    from lelab import mocopi_recording as lab, record
    from lerobot.cameras import v4l2

    paths = [f"/dev/v4l/by-path/usb-{port}-video-index0" for port in (1, 3, 5)]
    devices = {
        path: {
            "device": "/dev/v4l/by-id/shared-serial",
            "aliases": [path],
            "physical_id": f"usb-port-{index}",
            "hardware_id": "uvc/shared-serial",
            "capture": True,
            "name": "UVC",
        }
        for index, path in enumerate(paths)
    }
    opened = []
    closed = []

    class PreviewCamera:
        def __init__(self, config, *, require_format):
            assert lab.active() and opened == closed
            self.path = config["device"]
            opened.append(self.path)

        def read(self):
            if self.path == paths[1]:
                raise RuntimeError("camera disconnected")
            return 0, np.zeros((24, 32, 3), dtype=np.uint8)

        def close(self):
            closed.append(self.path)

    monkeypatch.setattr(lab, "STATE_DIR", tmp_path)
    monkeypatch.setattr(v4l2, "list_cameras", lambda **kwargs: [dict(device) for device in devices.values()])
    monkeypatch.setattr(v4l2, "describe_camera", devices.__getitem__)
    monkeypatch.setattr(camera_probe, "UvcCamera", PreviewCamera)
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)
    url = "/mocopi-recording/cameras/previews"
    with monkeypatch.context() as busy:
        busy.setattr(record, "recording_active", True)
        assert client.post(url).status_code == 400
    response = client.post(url)
    assert response.status_code == 200
    result = response.json()
    assert [device["device"] for device in result["devices"]] == paths
    assert result["previews"][paths[0]]["image"].startswith("/9j/")
    assert result["previews"][paths[1]] == {"error": "camera disconnected"}
    assert result["previews"][paths[2]]["image"].startswith("/9j/")
    assert opened == closed == paths
    assert not lab.active() and list(tmp_path.iterdir()) == []


def test_upload_managed_dataset_uses_existing_hub_adapter(tmp_path, monkeypatch):
    import lerobot.datasets
    from lelab import record

    (tmp_path / "meta").mkdir()
    (tmp_path / "meta/human_gripper_dataset.json").write_text(
        json.dumps(
            {
                "action_semantics": "next CAD target",
                "state_semantics": "synthetic CAD state",
                "episodes": [{"ik_mode": "collision-aware", "calibration_id": "synthetic-test"}],
            }
        )
    )
    calls = []
    fake = SimpleNamespace(
        root=tmp_path,
        num_episodes=10,
        fps=30,
        meta=SimpleNamespace(camera_keys=["observation.images.head"]),
        push_to_hub=lambda **kwargs: calls.append(kwargs),
    )
    monkeypatch.setattr(lerobot.datasets, "LeRobotDataset", lambda _: fake)
    monkeypatch.setattr(record, "ensure_episode_index", lambda _: None)
    result = record.handle_upload_dataset(
        record.UploadRequest(
            dataset_repo_id="local/hg",
            tags=["robotics"],
            private=True,
        )
    )
    assert result["success"] and result["num_episodes"] == 10
    assert len(calls) == 1 and calls[0]["private"]
    assert "collision-aware" in calls[0]["dataset_description"]
    assert "synthetic CAD state" in calls[0]["dataset_description"]


def test_hardware_replay_requires_an_exact_review_and_manual_confirmation(tmp_path, monkeypatch):
    import time

    from telegrip.mocopi.dataset import gripper_hardware

    from lelab import mocopi_recording as lab, replay

    monkeypatch.setattr(lab, "STATE_DIR", tmp_path)
    monkeypatch.setattr(lab, "_jobs", {})
    monkeypatch.setattr(lab, "_replay_preflights", {})
    monkeypatch.setattr(lab, "_manager", lambda _id: SimpleNamespace(config={}))
    monkeypatch.setattr(lab, "_device", lambda value, _kind: value)
    monkeypatch.setattr(
        lab,
        "_replay_inputs",
        lambda *_: (
            {},
            {},
            {
                "mapping": "mapping",
                "limits": "limits",
                "calibration_dir": None,
            },
        ),
    )
    report = {"status": "offline_checks_passed", "issues": []}
    monkeypatch.setattr(lab, "_prepare_replay", lambda *_: dict(report))
    calls = []
    started = replay.threading.Event()

    def execute(*args, cancelled, **kwargs):
        calls.append((args, kwargs))
        started.set()
        deadline = time.monotonic() + 4
        while not cancelled() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert cancelled()
        return {"status": "aborted", "reason": "Replay stopped by operator", "commands_sent": 0}

    monkeypatch.setattr(gripper_hardware, "execute", execute)
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    def await_job(id):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            result = client.get("/mocopi-recording/jobs/" + id).json()
            if result["status"] != "running":
                return result
            time.sleep(0.01)
        raise AssertionError("Job did not finish")

    url = "/mocopi-recording/sessions/one/hardware"
    inputs = {
        "attempt": 2,
        "robot_id": "unit-test",
        "mapping": "mapping",
        "limits": "limits",
        "speed_deg_s": 5,
        "gripper_speed_percent_s": 10,
        "speed_factor": 0.3,
    }
    start = {
        "confirm_robot": "unit-test",
        "confirm_ready": True,
        "left_port": "/dev/mock-left",
        "right_port": "/dev/mock-right",
        "control_hz": 25,
    }
    assert client.post(url + "/start", json={**start, "preflight_id": "0" * 32}).status_code == 400
    approval = client.post(url + "/preflight", json=inputs).json()["id"]
    assert await_job(approval)["result"]["replay_status"] == "offline_checks_passed"
    assert calls == []
    assert (
        client.post(
            url + "/start", json={**start, "preflight_id": approval, "confirm_ready": False}
        ).status_code
        == 422
    )
    assert (
        client.post(
            url + "/start", json={**start, "preflight_id": approval, "confirm_robot": "other"}
        ).status_code
        == 400
    )
    assert (
        client.post(
            url + "/start", json={**start, "preflight_id": approval, "right_port": start["left_port"]}
        ).status_code
        == 400
    )
    assert (
        client.post(
            "/mocopi-recording/sessions/other/hardware/start", json={**start, "preflight_id": approval}
        ).status_code
        == 400
    )
    moving_id = client.post(url + "/start", json={**start, "preflight_id": approval}).json()["id"]
    assert started.wait(3)
    assert client.post("/mocopi-recording/jobs/" + moving_id + "/stop-replay", json={}).json()["success"]
    assert await_job(moving_id)["result"]["replay_status"] == "aborted"
    assert len(calls) == 1 and calls[0][1]["control_hz"] == 25
    assert client.post(url + "/start", json={**start, "preflight_id": approval}).status_code == 400


def test_stationary_calibration_endpoints_build_discoverable_calibration(
    monkeypatch, tmp_path, with_camera_view_mapping
):
    import time
    from pathlib import Path

    import numpy as np
    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.dataset import capture, table_calibration as table, with_camera_cad as cad
    from telegrip.mocopi.geometry import MocopiSample, inverse, pose

    from lelab import mocopi_recording as lab

    cfg = load_config(lab.WORKSPACE / "config/mocopi/tracking.yaml")
    closed, _, _ = cad.view_gripper_endpoints(cfg, "right", with_camera_view_mapping)
    contact, _ = cad.cad_contact(cfg, "right", closed)
    p_tcp_contact = np.asarray(contact["tcp_to_contact_m"])
    tcp_align = np.asarray(contact["alignment"]["tcp_from_alignment_rotation"])
    base_table = table.table_axes(
        {"origin": [0.05, 0.15, 0.0], "x_inward": [0.05, 0.30, 0.0], "y_along": [-0.15, 0.15, 0.0]}
    )
    robot_world = pose([0.1, -0.04, 0.02], Rotation.from_euler("xyz", [4, -6, 15], degrees=True).as_quat())
    r_wt = Rotation.from_euler("xyz", [12, -15, 22], degrees=True).as_matrix()
    wrist_to_tcp_m = np.array([0.0, 0.07, 0.0])
    source_tcp = np.eye(4)
    source_tcp[:3, :3] = r_wt
    source_tcp[:3, 3] = r_wt @ wrist_to_tcp_m

    def wrist_for(base_rot, base_point):
        base_tcp = np.eye(4)
        base_tcp[:3, :3] = base_rot
        base_tcp[:3, 3] = base_point - base_rot @ p_tcp_contact
        return inverse(robot_world) @ base_tcp @ inverse(source_tcp)

    current_wrist = {"pose": np.eye(4)}

    class FakeReceiver:
        def __init__(self):
            self.frame_id = 1
            self.closed = False

        def poll(self):
            if self.closed:
                return []
            bones = {bone: np.eye(4) for bone in capture.REQUIRED_BONES}
            bones[18] = current_wrist["pose"].copy()
            sample = MocopiSample(time.monotonic(), bones, frame_id=self.frame_id, stream_epoch=1)
            self.frame_id += 1
            return [sample]

        def close(self):
            self.closed = True

    motor = tmp_path / "HumanGripper_R.json"
    motor.write_text(
        json.dumps({"HumanGripper_R": {"range_min": 1100, "range_max": 2500, "drive_mode": 1}}),
        encoding="utf-8",
    )
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    monkeypatch.setattr(lab, "stationary_receiver_factory", lambda _body: FakeReceiver())
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    start_res = client.post(
        "/mocopi-recording/stationary-calibration/start",
        json={
            "side": "right",
            "reference_id": "stationary-api-ref",
            "view_mapping": str(with_camera_view_mapping),
            "sensor_id": "mocopi-right-wrist",
            "mount_id": "wrist-strap",
            "wrist_to_tcp_mm": [0.0, 70.0, 0.0],
            "table_marks_base_m": {
                "origin": [0.05, 0.15, 0.0],
                "x_inward": [0.05, 0.30, 0.0],
                "y_along": [-0.15, 0.15, 0.0],
            },
            "max_registration_mm": 40.0,
            "max_orientation_deg": 20.0,
            "motor_calibration": str(motor),
            "fake": True,
        },
    )
    assert start_res.status_code == 200, start_res.text
    sid = start_res.json()["id"]
    try:
        nominal_rot = table.tcp_rotation(base_table, ["+y", "+x"]) @ tcp_align.T
        fit_pts = [[0.05, 0.15, 0.0], [0.05, 0.30, 0.0], [-0.15, 0.15, 0.0]]
        val_pts = [[-0.15, 0.30, 0.0], [-0.05, 0.225, 0.0]]
        for idx, pt in enumerate(fit_pts):
            current_wrist["pose"] = wrist_for(nominal_rot, np.array(pt))
            time.sleep(0.03)
            resp = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={"split": "fit", "kind": "position", "index": idx, "robot_point_m": pt, "duration_s": 0.08},
            )
            assert resp.status_code == 200, resp.text
        for idx, axes in enumerate([["+y", "+x"], ["-z", "+x"]]):
            current_wrist["pose"] = wrist_for(table.tcp_rotation(base_table, axes) @ tcp_align.T, np.array(fit_pts[0]))
            time.sleep(0.03)
            resp = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={"split": "fit", "kind": "orientation", "index": idx, "axes": axes, "duration_s": 0.08},
            )
            assert resp.status_code == 200, resp.text
        for idx, pt in enumerate(val_pts):
            current_wrist["pose"] = wrist_for(nominal_rot, np.array(pt))
            time.sleep(0.03)
            resp = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={"split": "validation", "kind": "position", "index": idx, "robot_point_m": pt, "duration_s": 0.08},
            )
            assert resp.status_code == 200, resp.text
        current_wrist["pose"] = wrist_for(nominal_rot, np.array(val_pts[0]))
        time.sleep(0.03)
        resp = client.post(
            f"/mocopi-recording/stationary-calibration/{sid}/sample",
            json={"split": "validation", "kind": "orientation", "index": 0, "axes": ["+y", "+x"], "duration_s": 0.08},
        )
        assert resp.status_code == 200, resp.text

        done = client.post(f"/mocopi-recording/stationary-calibration/{sid}/finish", json={})
        assert done.status_code == 200, done.text
        payload = done.json()
        assert Path(payload["calibration_path"]).is_file()
        assert payload["motor_calibration_path"] == str(motor.resolve())
        assert payload["calibration"]["sides"]["right"]["pivot"]["mode"] == "measured_tcp"
        assert not lab.active()
        listed = client.get("/mocopi-recording/calibrations").json()
        assert any(item["path"] == payload["calibration_path"] for item in listed)
    finally:
        lab.stop_all()


def test_calibration_job_pivot_mocopi_mode(monkeypatch, tmp_path):
    import time

    import numpy as np
    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from PIL import Image
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.dataset import capture
    from telegrip.mocopi.geometry import pose

    from lelab import mocopi_recording as lab

    t = np.linspace(0, 2 * np.pi, 90)
    offset = np.array([-0.04, 0.03, -0.07])

    def build_take(name, phase, shift):
        root = tmp_path / name
        (root / "images").mkdir(parents=True)
        sway = np.c_[0.035 * np.sin(t), 0.025 * np.cos(t), np.zeros_like(t)]
        rots = Rotation.from_rotvec(
            np.c_[0.22 * np.sin(t + phase), 0.16 * np.cos(t + phase), 0.05 * np.sin(2 * t)]
        )
        mocopi_rows = []
        for i, rot in enumerate(rots):
            bones = {str(bone): np.eye(4).tolist() for bone in capture.REQUIRED_BONES}
            bones["7"] = pose(np.array([0.0, 0.0, 1.3]) + sway[i]).tolist()
            bones["18"] = pose(shift + sway[i] - rot.apply(offset), rot.as_quat()).tolist()
            mocopi_rows.append(
                {"timestamp_s": float(i / 30), "frame_id": i + 1, "stream_epoch": 1, "bones": bones}
            )
        (root / "mocopi.jsonl").write_text(
            "\n".join(json.dumps(r) for r in mocopi_rows) + "\n", encoding="utf-8"
        )
        img_name = "images/000000.jpg"
        Image.new("RGB", (16, 16), (0, 0, 0)).save(root / img_name)
        (root / "camera.jsonl").write_text(
            json.dumps({"timestamp_s": 0.0, "frame_index": 0, "file": img_name}) + "\n", encoding="utf-8"
        )
        meta = {
            "schema": capture.SCHEMA,
            "status": "complete",
            "source": "fake",
            "task": name,
            "head_pose_source": "mocopi",
            "head_calibration_sha256": None,
            "camera": {"width": 16, "height": 16, "fps": 30},
            "camera_frames": 1,
            "mocopi_frames": len(mocopi_rows),
            "mocopi": {
                "mode_declared": "upper_body",
                "timestamp": "pc_monotonic_udp_receive_plus_offset",
                "timestamp_offset_s": 0.0,
                "coordinate_axes": "x_forward_y_left_z_up",
                "position_unit": "metre",
                "quaternion_order": "xyzw",
                "bone_space": "mocopi_global",
                "reference_id": "mocopi-pivot-test",
            },
        }
        (root / "session.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        return root

    fit_dir = build_take("fit", 0.0, np.zeros(3))
    val_dir = build_take("val", 0.4, np.array([0.08, -0.03, 0.01]))
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    job = client.post(
        "/mocopi-recording/calibration-jobs",
        json={
            "command": "pivot",
            "side": "right",
            "fit": str(fit_dir),
            "validation": str(val_dir),
            "pivot_mode": "mocopi",
        },
    )
    assert job.status_code == 200, job.text
    job_id = job.json()["id"]
    deadline = time.monotonic() + 10
    result = None
    while time.monotonic() < deadline:
        result = client.get(f"/mocopi-recording/jobs/{job_id}").json()
        if result["status"] != "running":
            break
        time.sleep(0.05)
    assert result is not None and result["status"] == "completed", result
    assert result["result"]["pivot_mode"] == "mocopi"
    assert result["result"]["spine_compensated"] is True
    plot = client.get(f"/mocopi-recording/jobs/{job_id}/files/pivot/pivot.png")
    assert plot.status_code == 200


def test_dual_arm_pivot_plus_desk_touch_builds_dual_calibration(monkeypatch, tmp_path, with_camera_view_mapping):
    import time
    from pathlib import Path

    import numpy as np
    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from PIL import Image
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.dataset import (
        capture,
        gripper_bundle as bundle,
        table_calibration as table,
        with_camera_cad as cad,
    )
    from telegrip.mocopi.geometry import MocopiSample, inverse, pose

    from lelab import mocopi_recording as lab

    cfg = load_config(lab.WORKSPACE / "config/mocopi/tracking.yaml")
    base_table = table.table_axes(
        {"origin": [0.05, 0.15, 0.0], "x_inward": [0.05, 0.30, 0.0], "y_along": [-0.15, 0.15, 0.0]}
    )
    robot_world = pose([0.1, -0.04, 0.02], Rotation.from_euler("xyz", [4, -6, 15], degrees=True).as_quat())
    source_tcps = {
        "right": pose([0.01, 0.07, -0.01], Rotation.from_euler("xyz", [12, -15, 22], degrees=True).as_quat()),
        "left": pose([-0.01, 0.07, 0.01], Rotation.from_euler("xyz", [-10, 14, -18], degrees=True).as_quat()),
    }
    contacts = {}
    true_offsets = {}
    for s in ("left", "right"):
        closed, _, _ = cad.view_gripper_endpoints(cfg, s, with_camera_view_mapping)
        c_info, _ = cad.cad_contact(cfg, s, closed)
        contacts[s] = np.asarray(c_info["tcp_to_contact_m"])
        st = source_tcps[s]
        true_offsets[s] = st[:3, 3] + st[:3, :3] @ contacts[s]

    t = np.linspace(0, 2 * np.pi, 90)

    def build_pivot_take(name, side, phase, shift):
        root = tmp_path / name
        (root / "images").mkdir(parents=True)
        bone_key = "14" if side == "left" else "18"
        sway = np.c_[0.03 * np.sin(t), 0.02 * np.cos(t), np.zeros_like(t)]
        rots = Rotation.from_rotvec(
            np.c_[0.22 * np.sin(t + phase), 0.16 * np.cos(t + phase), 0.05 * np.sin(2 * t)]
        )
        rows = []
        for i, rot in enumerate(rots):
            bones = {str(bone): np.eye(4).tolist() for bone in capture.REQUIRED_BONES}
            bones["7"] = pose(np.array([0.0, 0.0, 1.3]) + sway[i]).tolist()
            bones[bone_key] = pose(shift + sway[i] - rot.apply(true_offsets[side]), rot.as_quat()).tolist()
            rows.append({"timestamp_s": float(i / 30), "frame_id": i + 1, "stream_epoch": 1, "bones": bones})
        (root / "mocopi.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
        img_name = "images/000000.jpg"
        Image.new("RGB", (16, 16), (0, 0, 0)).save(root / img_name)
        (root / "camera.jsonl").write_text(
            json.dumps({"timestamp_s": 0.0, "frame_index": 0, "file": img_name}) + "\n", encoding="utf-8"
        )
        meta = {
            "schema": capture.SCHEMA,
            "status": "complete",
            "source": "fake",
            "task": f"Table pivot {side} {'fit' if 'fit' in name else 'validation'}",
            "head_pose_source": "mocopi",
            "head_calibration_sha256": None,
            "camera": {"width": 16, "height": 16, "fps": 30},
            "camera_frames": 1,
            "mocopi_frames": len(rows),
            "mocopi": {
                "mode_declared": "upper_body",
                "timestamp": "pc_monotonic_udp_receive_plus_offset",
                "timestamp_offset_s": 0.0,
                "coordinate_axes": "x_forward_y_left_z_up",
                "position_unit": "metre",
                "quaternion_order": "xyzw",
                "bone_space": "mocopi_global",
                "reference_id": "dual-pivot-ref",
            },
        }
        (root / "session.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        return root

    left_fit = build_pivot_take("left-fit", "left", 0.0, np.zeros(3))
    left_val = build_pivot_take("left-val", "left", 0.4, np.array([0.07, -0.03, 0.01]))
    right_fit = build_pivot_take("right-fit", "right", 0.1, np.zeros(3))
    right_val = build_pivot_take("right-val", "right", 0.5, np.array([-0.06, 0.04, 0.01]))

    def wrist_for(side, base_rot, base_point):
        base_tcp = np.eye(4)
        base_tcp[:3, :3] = base_rot
        base_tcp[:3, 3] = base_point - base_rot @ contacts[side]
        return inverse(robot_world) @ base_tcp @ inverse(source_tcps[side])

    current_wrists = {"left": np.eye(4), "right": np.eye(4)}

    class FakeDualReceiver:
        def __init__(self):
            self.frame_id = 1
            self.closed = False

        def poll(self):
            if self.closed:
                return []
            bones = {bone: np.eye(4) for bone in capture.REQUIRED_BONES}
            bones[14] = current_wrists["left"].copy()
            bones[18] = current_wrists["right"].copy()
            sample = MocopiSample(time.monotonic(), bones, frame_id=self.frame_id, stream_epoch=1)
            self.frame_id += 1
            return [sample]

        def close(self):
            self.closed = True

    motor_l = tmp_path / "HumanGripper_L.json"
    motor_r = tmp_path / "HumanGripper_R.json"
    motor_l.write_text(json.dumps({"HumanGripper_L": {"range_min": 1000, "range_max": 2400, "drive_mode": 0}}))
    motor_r.write_text(json.dumps({"HumanGripper_R": {"range_min": 1100, "range_max": 2500, "drive_mode": 1}}))
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    monkeypatch.setattr(lab, "stationary_receiver_factory", lambda _body: FakeDualReceiver())

    # Also seed recording.json entries so /recent-pivots discovers both sides.
    for tag, side, kind, raw_dir in (
        ("a" * 32, "left", "fit", left_fit),
        ("b" * 32, "left", "validation", left_val),
        ("c" * 32, "right", "fit", right_fit),
        ("d" * 32, "right", "validation", right_val),
    ):
        sdir = (tmp_path / "state") / tag
        sdir.mkdir(parents=True)
        (sdir / "recording.json").write_text(
            json.dumps(
                {
                    "phase": "completed",
                    "settings": {
                        "raw_only": True,
                        "task": f"Table pivot {side} {kind}",
                        "reference_id": "dual-pivot-ref",
                        "pivot_mode": "mocopi",
                    },
                    "episodes": [{"status": "accepted", "raw": str(raw_dir)}],
                }
            )
        )

    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    recent = client.get("/mocopi-recording/recent-pivots").json()
    assert set(recent["latest_by_side"]) == {"left", "right"}
    assert recent["latest_by_side"]["left"]["fit"] == str(left_fit)
    assert recent["latest_by_side"]["right"]["validation"] == str(right_val)

    start_res = client.post(
        "/mocopi-recording/stationary-calibration/start",
        json={
            "side": "right",
            "sides": ["right", "left"],
            "reference_id": "dual-pivot-ref",
            "view_mapping": str(with_camera_view_mapping),
            "pivot_sources": {
                "left": {
                    "fit": str(left_fit),
                    "validation": str(left_val),
                    "pivot_mode": "mocopi",
                    "motor_calibration": str(motor_l),
                },
                "right": {
                    "fit": str(right_fit),
                    "validation": str(right_val),
                    "pivot_mode": "mocopi",
                    "motor_calibration": str(motor_r),
                },
            },
            "table_marks_base_m": {
                "origin": [0.05, 0.15, 0.0],
                "x_inward": [0.05, 0.30, 0.0],
                "y_along": [-0.15, 0.15, 0.0],
            },
            "max_registration_mm": 50.0,
            "max_orientation_deg": 20.0,
            "fake": True,
        },
    )
    assert start_res.status_code == 200, start_res.text
    sid = start_res.json()["id"]
    try:
        nominal_rot = table.tcp_rotation(base_table, ["+y", "+z"])
        fit_pts = [[0.05, 0.15, 0.0], [0.05, 0.30, 0.0], [-0.15, 0.15, 0.0]]
        val_pts = [[-0.15, 0.30, 0.0], [-0.05, 0.225, 0.0]]
        for idx, pt in enumerate(fit_pts):
            current_wrists["right"] = wrist_for("right", nominal_rot, np.array(pt))
            time.sleep(0.03)
            resp = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={
                    "side": "right",
                    "split": "fit",
                    "kind": "position",
                    "index": idx,
                    "robot_point_m": pt,
                    "duration_s": 0.08,
                },
            )
            assert resp.status_code == 200, resp.text
        for idx, pt in enumerate(val_pts):
            current_wrists["right"] = wrist_for("right", nominal_rot, np.array(pt))
            time.sleep(0.03)
            resp = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={
                    "side": "right",
                    "split": "validation",
                    "kind": "position",
                    "index": idx,
                    "robot_point_m": pt,
                    "duration_s": 0.08,
                },
            )
            assert resp.status_code == 200, resp.text
        for side in ("right", "left"):
            for idx, axes in enumerate([["+y", "+z"], ["+z", "-y"]]):
                current_wrists[side] = wrist_for(side, table.tcp_rotation(base_table, axes), np.array(fit_pts[0]))
                time.sleep(0.03)
                resp = client.post(
                    f"/mocopi-recording/stationary-calibration/{sid}/sample",
                    json={
                        "side": side,
                        "split": "fit",
                        "kind": "orientation",
                        "index": idx,
                        "axes": axes,
                        "axis_frame": "tcp",
                        "duration_s": 0.08,
                    },
                )
                assert resp.status_code == 200, resp.text
            current_wrists[side] = wrist_for(side, nominal_rot, np.array(val_pts[0]))
            time.sleep(0.03)
            resp = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={
                    "side": side,
                    "split": "validation",
                    "kind": "orientation",
                    "index": 0,
                    "axes": ["+y", "+z"],
                    "axis_frame": "tcp",
                    "duration_s": 0.08,
                },
            )
            assert resp.status_code == 200, resp.text

        done = client.post(f"/mocopi-recording/stationary-calibration/{sid}/finish", json={})
        assert done.status_code == 200, done.text
        payload = done.json()
        assert set(payload["sides"]) == {"left", "right"}
        cal = bundle.load_calibration(Path(payload["calibration_path"]), cfg)
        assert set(cal["sides"]) == {"left", "right"}
        assert cal["sides"]["left"]["pivot"]["mode"] == "pivot"
        assert cal["sides"]["right"]["pivot"]["pivot_mode"] == "mocopi"
    finally:
        lab.stop_all()


def test_neutral_pose_dual_arm_calibration_without_desk_marks(monkeypatch, tmp_path, with_camera_view_mapping):
    import time
    from pathlib import Path

    import numpy as np
    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from PIL import Image
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.dataset import capture, gripper_bundle as bundle, recording, with_camera_cad as cad
    from telegrip.mocopi.geometry import MocopiSample, pose

    from lelab import mocopi_recording as lab

    cfg = load_config(lab.WORKSPACE / "config/mocopi/tracking.yaml")
    offsets = {"left": np.array([0.01, -0.09, -0.04]), "right": np.array([-0.01, 0.09, -0.04])}
    t = np.linspace(0, 2 * np.pi, 90)

    def build_pivot(name, side, phase):
        root = tmp_path / name
        (root / "images").mkdir(parents=True)
        bone_key = "14" if side == "left" else "18"
        rots = Rotation.from_rotvec(
            np.c_[0.22 * np.sin(t + phase), 0.16 * np.cos(t + phase), 0.05 * np.sin(2 * t)]
        )
        rows = []
        for i, rot in enumerate(rots):
            bones = {str(bone): np.eye(4).tolist() for bone in capture.REQUIRED_BONES}
            bones["7"] = pose([0.0, 0.0, 1.3]).tolist()
            bones[bone_key] = pose(-rot.apply(offsets[side]), rot.as_quat()).tolist()
            rows.append({"timestamp_s": float(i / 30), "frame_id": i + 1, "stream_epoch": 1, "bones": bones})
        (root / "mocopi.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
        Image.new("RGB", (16, 16), (0, 0, 0)).save(root / "images/000000.jpg")
        (root / "camera.jsonl").write_text(
            json.dumps({"timestamp_s": 0.0, "frame_index": 0, "file": "images/000000.jpg"}) + "\n", encoding="utf-8"
        )
        meta = {
            "schema": capture.SCHEMA,
            "status": "complete",
            "source": "fake",
            "task": f"Table pivot {side} {'fit' if 'fit' in name else 'validation'}",
            "head_pose_source": "mocopi",
            "head_calibration_sha256": None,
            "camera": {"width": 16, "height": 16, "fps": 30},
            "camera_frames": 1,
            "mocopi_frames": len(rows),
            "mocopi": {
                "mode_declared": "upper_body",
                "timestamp": "pc_monotonic_udp_receive_plus_offset",
                "timestamp_offset_s": 0.0,
                "coordinate_axes": "x_forward_y_left_z_up",
                "position_unit": "metre",
                "quaternion_order": "xyzw",
                "bone_space": "mocopi_global",
                "reference_id": "neutral-dual-ref",
            },
        }
        (root / "session.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        return root

    lf, lv = build_pivot("l-fit", "left", 0.0), build_pivot("l-val", "left", 0.4)
    rf, rv = build_pivot("r-fit", "right", 0.1), build_pivot("r-val", "right", 0.5)

    class FakeNeutralReceiver:
        def __init__(self):
            self.frame_id = 1
            self.closed = False

        def poll(self):
            if self.closed:
                return []
            bones = {bone: np.eye(4) for bone in capture.REQUIRED_BONES}
            bones[12] = pose([0.0, 0.16, 1.32])
            bones[16] = pose([0.0, -0.16, 1.32])
            bones[14] = pose([0.25, 0.20, 0.95], Rotation.from_euler("z", -20, degrees=True).as_quat())
            bones[18] = pose([0.25, -0.20, 0.95], Rotation.from_euler("z", 20, degrees=True).as_quat())
            sample = MocopiSample(time.monotonic(), bones, frame_id=self.frame_id, stream_epoch=1)
            self.frame_id += 1
            return [sample]

        def close(self):
            self.closed = True

    motor_l = tmp_path / "HumanGripper_L.json"
    motor_r = tmp_path / "HumanGripper_R.json"
    motor_l.write_text(json.dumps({"HumanGripper_L": {"range_min": 1000, "range_max": 2400, "drive_mode": 0}}))
    motor_r.write_text(json.dumps({"HumanGripper_R": {"range_min": 1100, "range_max": 2500, "drive_mode": 1}}))
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    monkeypatch.setattr(lab, "stationary_receiver_factory", lambda _body: FakeNeutralReceiver())

    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    start_res = client.post(
        "/mocopi-recording/stationary-calibration/start",
        json={
            "calibration_mode": "neutral_pose",
            "pose_preset": "forward_cam_up",
            "side": "right",
            "sides": ["right", "left"],
            "reference_id": "neutral-dual-ref",
            "view_mapping": str(with_camera_view_mapping),
            "pivot_sources": {
                "left": {"fit": str(lf), "validation": str(lv), "pivot_mode": "mocopi", "motor_calibration": str(motor_l)},
                "right": {"fit": str(rf), "validation": str(rv), "pivot_mode": "mocopi", "motor_calibration": str(motor_r)},
            },
            "max_registration_mm": 50.0,
            "max_orientation_deg": 20.0,
            "fake": True,
        },
    )
    assert start_res.status_code == 200, start_res.text
    sid = start_res.json()["id"]
    try:
        time.sleep(0.05)
        for split in ("fit", "validation"):
            r = client.post(
                f"/mocopi-recording/stationary-calibration/{sid}/sample",
                json={"split": split, "kind": "neutral", "index": 0, "duration_s": 0.08},
            )
            assert r.status_code == 200, r.text
        done = client.post(f"/mocopi-recording/stationary-calibration/{sid}/finish", json={})
        assert done.status_code == 200, done.text
        cal_path = Path(done.json()["calibration_path"])
        cal = bundle.load_calibration(cal_path, cfg)
        assert cal["registration"]["mode"] == "neutral_pose"
        assert set(cal["sides"]) == {"left", "right"}
        # Verify RecordingSettings allows empty reference_points with a neutral_pose calibration!
        settings = recording.RecordingSettings(
            mode="human-gripper",
            repo_id="local/neutral-check",
            task="Pick cube",
            reference_id="neutral-dual-ref",
            calibration=str(cal_path),
            accessories=str(motor_l),
            reference_points=[],
            fake=False,
        )
        assert settings.reference_points == []
        # Verify CAD provenance still holds.
        assert cad.require_model(cfg) == cal["model_provenance"]
    finally:
        lab.stop_all()


def test_stationary_start_ignores_offline_cad_job_and_replaces_orphaned_session(
    monkeypatch, tmp_path, with_camera_view_mapping
):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from lelab import mocopi_recording as lab

    receivers = []

    class DummyReceiver:
        def __init__(self):
            self.closed = False
            receivers.append(self)

        def poll(self):
            return []

        def close(self):
            self.closed = True

    motor_r = tmp_path / "HumanGripper_R.json"
    motor_r.write_text(json.dumps({"HumanGripper_R": {"range_min": 1100, "range_max": 2500, "drive_mode": 1}}))
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    monkeypatch.setattr(lab, "_jobs", {"cad123": {"status": "running", "kind": "calibration-cad"}})
    monkeypatch.setattr(lab, "stationary_receiver_factory", lambda _body: DummyReceiver())

    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    payload = {
        "calibration_mode": "neutral_pose",
        "pose_preset": "forward_cam_up",
        "side": "right",
        "reference_id": "cad-overlap-ref",
        "view_mapping": str(with_camera_view_mapping),
        "motor_calibration": str(motor_r),
        "fake": True,
    }
    try:
        # Offline CAD rendering job must not block starting neutral/stationary calibration.
        first = client.post("/mocopi-recording/stationary-calibration/start", json=payload)
        assert first.status_code == 200, first.text
        first_id = first.json()["id"]
        assert len(receivers) == 1 and not receivers[0].closed

        # Starting again cleanly replaces an orphaned previous stationary session (e.g. after browser reload).
        second = client.post("/mocopi-recording/stationary-calibration/start", json=payload)
        assert second.status_code == 200, second.text
        assert second.json()["id"] != first_id
        assert len(receivers) == 2
        assert receivers[0].closed
        assert not receivers[1].closed

        # Hardware/camera jobs must still block with an informative reason.
        lab._jobs["cam123"] = {"status": "running", "kind": "camera-test"}
        blocked = client.post("/mocopi-recording/stationary-calibration/start", json=payload)
        assert blocked.status_code == 400
        assert "camera-test" in blocked.json()["detail"]
    finally:
        lab.stop_all()


def test_stationary_start_ignores_opposite_side_motor_calibration_fallback(
    monkeypatch, tmp_path, with_camera_view_mapping
):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from lelab import mocopi_recording as lab
    from lerobot.utils import constants as lr_constants

    class DummyReceiver:
        def poll(self):
            return []

        def close(self):
            pass

    cal_root = tmp_path / "calibration"
    hg_dir = cal_root / lr_constants.TELEOPERATORS / "human_gripper"
    hg_dir.mkdir(parents=True)
    motor_l = hg_dir / "HumanGripper_L.json"
    motor_r = hg_dir / "HumanGripper_R.json"
    motor_l.write_text(json.dumps({"HumanGripper_L": {"range_min": 1500, "range_max": 3000, "drive_mode": 0}}))
    motor_r.write_text(json.dumps({"HumanGripper_R": {"range_min": 1100, "range_max": 2500, "drive_mode": 1}}))

    monkeypatch.setattr(lab, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(lab, "HF_LEROBOT_HOME", tmp_path)
    monkeypatch.setattr(lr_constants, "HF_LEROBOT_CALIBRATION", cal_root)
    monkeypatch.setattr(lab, "stationary_receiver_factory", lambda _body: DummyReceiver())

    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    try:
        # Simulate stale top-level HumanGripper_R.json sent while starting left-arm calibration.
        res = client.post(
            "/mocopi-recording/stationary-calibration/start",
            json={
                "calibration_mode": "neutral_pose",
                "pose_preset": "forward_cam_up",
                "side": "left",
                "reference_id": "left-after-right-ref",
                "view_mapping": str(with_camera_view_mapping),
                "motor_calibration": str(motor_r),
                "fake": True,
            },
        )
        assert res.status_code == 200, res.text
        assert res.json()["side"] == "left"
    finally:
        lab.stop_all()


def test_view_gripper_endpoints_accepts_checked_in_c270_compatible_mapping(tmp_path):
    import pytest
    import yaml
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.dataset import with_camera_cad as cad

    from lelab import mocopi_recording as lab

    cfg = load_config(lab.WORKSPACE / "config/mocopi/tracking.yaml")

    right_closed, right_open, right_prov = cad.view_gripper_endpoints(cfg, "right")
    assert (right_closed, right_open) == (-45.0, 0.0)
    assert right_prov["mapping"] == "dual_scorpion_follower_2026_1026-mapping.yaml"

    left_closed, left_open, left_prov = cad.view_gripper_endpoints(cfg, "left")
    assert (left_closed, left_open) == (0.0, -45.0)
    assert left_prov["mapping"] == "dual_scorpion_follower_2026_1026-mapping.yaml"

    bad_mapping = tmp_path / "wrong-hash-mapping.yaml"
    bad_mapping.write_text(
        yaml.safe_dump(
            {
                "mujoco_model_sha256": "0" * 64,
                "view_gripper_deg": {"right": {"closed": -45.0, "open": 0.0}},
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="unambiguous right gripper endpoints"):
        cad.view_gripper_endpoints(cfg, "right", bad_mapping)


def test_sessions_summary_counts_editable_takes_and_supports_safe_delete(monkeypatch, tmp_path):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from lelab import mocopi_recording as lab

    state_dir = tmp_path / "mocopi-recordings"
    sid = "a" * 32
    sdir = state_dir / sid
    sdir.mkdir(parents=True)
    (sdir / "recording.json").write_text(
        json.dumps(
            {
                "phase": "stopped",
                "settings": {"repo_id": "local/demo-cube", "task": "Pick cube", "calibration": "cal.json"},
                "episodes": [
                    {"attempt": 0, "status": "rejected", "reason": "Synchronization failed for mocopi"},
                    {
                        "attempt": 1,
                        "status": "rejected",
                        "reason": "Final IK validation failed in 31 frames",
                        "quality": {"passes": True},
                        "reference": "ref.json",
                        "metrics": {"blocking_frames": 31},
                    },
                    {"attempt": 2, "status": "accepted"},
                ],
                "dataset": None,
            }
        )
    )

    monkeypatch.setattr(lab, "STATE_DIR", state_dir)
    monkeypatch.setattr(lab, "_registry", {})
    monkeypatch.setattr(lab, "_jobs", {})
    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    listed = client.get("/mocopi-recording/sessions").json()
    assert len(listed) == 1
    assert listed[0]["id"] == sid
    assert listed[0]["saved_episodes"] == 1
    assert listed[0]["editable_episodes"] == 2
    assert listed[0]["attempted_episodes"] == 3
    assert listed[0]["converted_episodes"] == 0
    assert listed[0]["rejected_episodes"] == 2
    assert isinstance(listed[0]["updated_at"], float)

    # Refuse deletion while an active worker owns the session
    monkeypatch.setitem(lab._registry, sid, SimpleNamespace(worker=SimpleNamespace(is_alive=lambda: True)))
    assert client.delete(f"/mocopi-recording/sessions/{sid}").status_code == 409
    assert sdir.exists()

    # Allow clean removal once idle
    monkeypatch.setitem(lab._registry, sid, SimpleNamespace(worker=SimpleNamespace(is_alive=lambda: False)))
    res = client.delete(f"/mocopi-recording/sessions/{sid}")
    assert res.status_code == 200
    assert res.json() == {"deleted": sid}
    assert not sdir.exists()
    assert client.get("/mocopi-recording/sessions").json() == []
    assert client.delete(f"/mocopi-recording/sessions/{sid}").status_code == 404
    assert client.delete("/mocopi-recording/sessions/not-a-valid-id").status_code == 404
