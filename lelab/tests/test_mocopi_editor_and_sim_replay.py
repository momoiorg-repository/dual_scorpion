"""Tests for default trajectory-opt IK, MOCOPI video-editor cutter, and Dataset SIM/Real replay."""

from __future__ import annotations

import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient


def _identity_bones():
    ident = np.eye(4).tolist()
    return {str(bone): ident for bone in (0, 10, 12, 13, 14, 16, 17, 18)}


def _build_raw_take(tmp_path):
    from PIL import Image
    from telegrip.mocopi.dataset.capture import REQUIRED_BONES, SCHEMA

    assert 14 in REQUIRED_BONES
    session = tmp_path / ("b" * 32)
    folder = session / "attempt-0000"
    raw = folder / "raw"
    (raw / "images").mkdir(parents=True)
    (raw / "wrist_left").mkdir(parents=True)

    fps = 30
    duration = 2.0
    n_cam = int(round(fps * duration))
    cam_rows = []
    moc_rows = []
    wrist_rows = []
    gripper_rows = []

    for i in range(n_cam):
        t = i / fps
        img_file = f"images/{i:04d}.jpg"
        Image.new("RGB", (32, 24), (20, 40, 60)).save(raw / img_file)
        cam_rows.append({"timestamp_s": t, "frame_id": i, "file": img_file})

        w_file = f"wrist_left/{i:04d}.jpg"
        Image.new("RGB", (32, 24), (60, 40, 20)).save(raw / w_file)
        wrist_rows.append({"timestamp_s": t + 0.004, "frame_id": i, "file": w_file})

    # Real Mocopi & HumanGripper sample at >= 50 Hz (20 ms spacing <= 60 ms sync threshold)
    n_sensor = int(round(50 * (duration + 0.1)))
    for j in range(n_sensor):
        t = -0.02 + j / 50.0
        moc_rows.append(
            {
                "timestamp_s": t,
                "frame_id": 100 + j,
                "stream_epoch": 1,
                "bones": _identity_bones(),
            }
        )
        gripper_rows.append({"timestamp_s": t + 0.002, "count": 2048 + j, "read_duration_s": 0.002})

    for name, rows in (
        ("camera", cam_rows),
        ("mocopi", moc_rows),
        ("wrist_left", wrist_rows),
        ("gripper_left", gripper_rows),
    ):
        (raw / f"{name}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")

    (raw / "session.json").write_text(
        json.dumps(
            {
                "schema": SCHEMA,
                "status": "complete",
                "source": "fake",
                "camera_role": "head",
                "head_pose_source": "mocopi",
                "recording_start_s": 0.0,
                "camera_frames": len(cam_rows),
                "mocopi_frames": len(moc_rows),
                "trim_end_s": 0.0,
                "world": {"reference_id": "world-1", "tracking_mode": "upper_body"},
                "mocopi": {
                    "reference_id": "world-1",
                    "coordinate_axes": "x_forward_y_left_z_up",
                    "position_unit": "metre",
                    "bone_space": "mocopi_global",
                    "mode_declared": "upper_body",
                },
                "camera": {
                    "width": 32,
                    "height": 24,
                    "fps": fps,
                    "nominal_fps": fps,
                    "frame_id_source": "camera_sequence",
                },
                "accessories": {
                    "wrist_left": {
                        "file": "wrist_left.jsonl",
                        "frames": len(wrist_rows),
                        "width": 32,
                        "height": 24,
                        "fps": fps,
                        "nominal_fps": fps,
                    },
                    "gripper_left": {
                        "file": "gripper_left.jsonl",
                        "frames": len(gripper_rows),
                    },
                },
            }
        ),
        encoding="utf-8",
    )

    from telegrip.mocopi.dataset import gripper_bundle

    diag_dir = folder / "plan"
    diag_dir.mkdir(parents=True)
    diag_plan_path = diag_dir / "trajectory-opt.plan.json"
    frames = [
        {
            "index": i,
            "source_time_s": float(i / fps),
            "arms": {
                "left": {"joint_deg": [0.0] * 8},
                "right": {"joint_deg": [0.0] * 8},
            },
        }
        for i in range(n_cam)
    ]
    diag_plan_path.write_text(
        json.dumps(
            {
                "mode": "trajectory-opt",
                "fps": fps,
                "raw_mocopi_sha256": gripper_bundle.digest(raw / "mocopi.jsonl"),
                "blocking_reasons": [
                    {"frame": n_cam - 3, "side": "left", "reason": "outside reachable workspace"},
                    {"frame": n_cam - 2, "side": "left", "reason": "outside reachable workspace"},
                    {"frame": n_cam - 1, "side": "left", "reason": "outside reachable workspace"},
                ],
                "frames": frames,
            }
        ),
        encoding="utf-8",
    )

    row = {
        "attempt": 0,
        "status": "rejected",
        "reason": "Final IK validation failed in 3 frames",
        "raw": str(raw),
        "diagnostic_plan": str(diag_plan_path),
        "start_s": 0.0,
        "end_s": float((n_cam - 1) / fps),
        "duration_s": float((n_cam - 1) / fps),
        "frame_count": n_cam,
    }
    return session, folder, raw, row


def test_trajectory_opt_is_default_ik_mode():
    from telegrip.mocopi.dataset.recording import RecordingSettings

    from lelab.mocopi_recording import StartRequest

    settings = RecordingSettings("human-gripper", "local/hg", "Task", "world-1", calibration="fake", fake=True)
    assert settings.ik_mode == "trajectory-opt"

    req = StartRequest(
        mode="human-gripper",
        repo_id="local/hg",
        task="Task",
        reference_id="world-1",
        camera={
            "device": "/dev/video0",
            "name": "Head camera",
            "enabled": True,
            "width": 640,
            "height": 480,
            "fps": 30,
            "fourcc": "MJPG",
            "rotation": 0,
        },
    )
    assert req.ik_mode == "trajectory-opt"


def test_mocopi_editor_inspect_multisplice_and_reset(tmp_path, monkeypatch):
    pytest.importorskip("av")
    from telegrip.mocopi.dataset.session import Session

    from lelab import mocopi_recording as lab

    session_dir, folder, raw, row = _build_raw_take(tmp_path)

    doc = {"phase": "stopped", "episodes": [row]}

    class DummyManager:
        directory = session_dir
        config = {"robot": {}, "tracking": {"max_pair_dt_s": 0.08}}
        settings = SimpleNamespace(fps=30, task="Pick cube", ik_mode="trajectory-opt", side="left", park=[0] * 8)
        calibration = None
        obstacles = None
        mocopi_gap_s = None
        worker = None
        lock = threading.Lock()

        def __init__(self):
            self.doc = doc

        def _save(self):
            (session_dir / "recording.json").write_text(json.dumps(self.doc))

        def status(self):
            return {"id": session_dir.name, "current_phase": self.doc["phase"], "episodes": self.doc["episodes"]}

    manager = DummyManager()
    manager._save()
    monkeypatch.setattr(lab, "STATE_DIR", tmp_path)
    monkeypatch.setattr(lab, "_manager", lambda _: manager)

    app = FastAPI()
    app.include_router(lab.router)
    client = TestClient(app)

    # 1. Open editor -> reads diagnostic blocking reasons into issue_ranges
    res = client.get(f"/mocopi-recording/sessions/{session_dir.name}/attempt/0/editor")
    assert res.status_code == 200, res.text
    state = res.json()
    assert state["duration_s"] == pytest.approx(59 / 30, abs=0.05)
    assert len(state["issue_ranges"]) == 1
    assert state["issue_ranges"][0]["start_s"] <= 1.9
    assert state["issue_ranges"][0]["end_s"] >= 1.93
    assert state["has_original_backup"] is False

    # 2. Save multi-segment edit: keep [0.2, 0.7] and [0.9, 1.5] (dropping head, middle, and IK-failed tail!)
    save_res = client.post(
        f"/mocopi-recording/sessions/{session_dir.name}/attempt/0/editor/save",
        json={"keep_segments": [[0.2, 0.7], [0.9, 1.5]], "recheck_ik": False},
    )
    assert save_res.status_code == 200, save_res.text
    edited = save_res.json()
    assert edited["editor"]["has_original_backup"] is True
    assert manager.doc["episodes"][0]["status"] == "accepted"
    assert edited["editor"]["frame_count"] < 60
    assert (folder / "raw.original" / "camera.jsonl").is_file()

    # Validate resulting edited take parses cleanly via Telegrip's Session loader & keeps strict timestamps
    sess = Session(raw)
    assert np.all(np.diff(sess.camera_times) > 0)
    assert np.all(np.diff(sess.motion_times) > 0)
    assert len(sess.camera) == edited["editor"]["frame_count"]

    # 3. Reset back to untouched original
    reset_res = client.post(f"/mocopi-recording/sessions/{session_dir.name}/attempt/0/editor/reset", json={})
    assert reset_res.status_code == 200, reset_res.text
    reset_data = reset_res.json()
    assert reset_data["editor"]["frame_count"] == 60
    assert reset_data["editor"]["has_original_backup"] is False
    assert manager.doc["episodes"][0]["status"] == "rejected"


def test_dataset_sim_replay_and_locate_hardware_source(tmp_path, monkeypatch):
    pytest.importorskip("mujoco")
    from telegrip.mocopi.dataset.gripper_pipeline import JOINTS

    from lelab import mocopi_recording as lab, sim_replay

    ds_dir = tmp_path / "local" / "hg-sim-test"
    (ds_dir / "meta").mkdir(parents=True)
    info = {
        "codebase_version": "v3.0",
        "robot_type": "dual_scorpion_kinematic",
        "fps": 30,
        "features": {
            "action": {"dtype": "float32", "shape": [16], "names": JOINTS},
            "observation.state": {"dtype": "float32", "shape": [16], "names": JOINTS},
        },
    }
    (ds_dir / "meta" / "info.json").write_text(json.dumps(info))
    (ds_dir / "meta" / "human_gripper_dataset.json").write_text(
        json.dumps({"episodes": [{"episode_index": 0, "raw_mocopi_sha256": "deadbeef"}]})
    )

    # Synthetic motion on left_joint1 (+20 deg sweep) and gripper close/open
    actions = []
    for k in range(6):
        vec = [0.0] * 16
        vec[8 + 1] = float(k * 5.0)
        vec[8 + 7] = float(k * 3.0)
        actions.append(vec)

    monkeypatch.setattr(sim_replay.episode_media, "resolve_dataset_dir", lambda _repo: ds_dir)
    monkeypatch.setattr(sim_replay.episode_media, "read_info", lambda _dir: info)
    monkeypatch.setattr(sim_replay.episode_media, "load_episode_actions", lambda _dir, _ep: actions)

    res = sim_replay.run_dataset_sim_replay("local/hg-sim-test", 0, render_video=False)
    assert res["frames"] == 6
    assert res["fps"] == 30.0
    assert res["left_span_xy_mm"] > 1.0
    assert res["collision_frames"] == 0
    assert len(res["joint_frames"]) == 6

    # Also test locate_hardware_source matches recording session by raw_mocopi_sha256
    sessions_root = tmp_path / "sessions"
    s_dir = sessions_root / ("c" * 32)
    raw = s_dir / "attempt-0001" / "raw"
    raw.mkdir(parents=True)
    (raw / "mocopi.jsonl").write_text("dummy")
    (s_dir / "recording.json").write_text(
        json.dumps(
            {
                "settings": {"fake": False},
                "episodes": [{"attempt": 1, "status": "converted", "plan": "/tmp/p.json", "raw": str(raw)}],
            }
        )
    )
    from telegrip.mocopi.dataset import gripper_bundle

    sha = gripper_bundle.digest(raw / "mocopi.jsonl")
    (ds_dir / "meta" / "human_gripper_dataset.json").write_text(
        json.dumps({"episodes": [{"episode_index": 0, "raw_mocopi_sha256": sha}]})
    )
    monkeypatch.setattr(lab, "STATE_DIR", sessions_root)
    monkeypatch.setattr("lelab.episode_media.resolve_dataset_dir", lambda _repo: ds_dir)

    found = lab.locate_hardware_source(lab.LocateHardwareSourceRequest(repo_id="local/hg-sim-test", episode_index=0))
    assert found == {"found": True, "session_id": s_dir.name, "attempt": 1}
