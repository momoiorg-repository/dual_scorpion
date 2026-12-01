"""LeLab routing and explicit Hub upload for managed sessions."""

import json
from types import SimpleNamespace

from fastapi import FastAPI
from fastapi.testclient import TestClient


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
