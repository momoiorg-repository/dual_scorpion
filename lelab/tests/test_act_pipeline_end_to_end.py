"""End-to-end tests for Dual Scorpion ACT training export, pre-positioning, replay, and reset->countdown flow."""

from __future__ import annotations

import json
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml
from fastapi.testclient import TestClient
from telegrip.mocopi.dataset.gripper_pipeline import JOINTS as KINEMATIC_JOINTS
from telegrip.mocopi.dataset.hardware_dataset import export_human_gripper_follower_dataset

from lerobot.common.control_utils import move_robot_to_pose
from lerobot.configs.video import RGBEncoderConfig
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.robots.dual_scorpion_follower import DualScorpionFollowerConfig
from lerobot.rollout.configs import BaseStrategyConfig, RolloutConfig
from lerobot.rollout.strategies.base import BaseStrategy


def _write_test_mapping(path: Path) -> Path:
    def _side_records(side_label: str, signs: list[int], offsets: list[float]) -> dict[str, dict]:
        return {
            f"joint{i}": {
                "schema": "dual_scorpion.mocopi.hardware_joint_verification.v1",
                "side": side_label,
                "joint": f"joint{i}",
                "motor_id": i + 1,
                "motor_model": "sts3215",
                "model_joint": f"joint{i}_{'R' if side_label == 'right' else 'L'}",
                "sign": signs[i],
                "offset_deg": offsets[i],
                "sign_verified": True,
                "offset_verified": True,
                "verified": True,
                "verification_method": "per_joint_reference_unidirectional",
                "model_angles_deg": [0.0],
                "motor_angles_deg": [offsets[i]],
                "positive_delta_deg": float(signs[i]) * 10.0,
                "scale_basis": "direct_drive_1_to_1",
                "scale_verified": False,
                "verification_evidence": {
                    "measurement_basis": "test",
                    "operator_confirmed_direct_drive_1_to_1": True,
                    "reference_model_deg": 0.0,
                    "reference_motor_deg": offsets[i],
                    "direction_test": {
                        "mode": "unidirectional",
                        "start_motor_deg": offsets[i],
                        "moved_motor_deg": offsets[i] + float(signs[i]) * 10.0,
                        "expected_model_direction": 1,
                        "observed_delta_deg": float(signs[i]) * 10.0,
                    },
                },
            }
            for i in range(7)
        }

    right_signs = [1, -1, -1, 1, 1, -1, 1]
    right_offsets = [10.0, -5.0, -15.0, 2.0, 0.0, 4.0, -3.0]
    left_signs = [-1, 1, 1, -1, 1, 1, -1]
    left_offsets = [-8.0, 6.0, 12.0, -4.0, 1.0, -2.0, 5.0]
    right_doc = {
        "sign": right_signs,
        "offset_deg": right_offsets,
        "joint_verification": _side_records("right", right_signs, right_offsets),
    }
    left_doc = {
        "sign": left_signs,
        "offset_deg": left_offsets,
        "joint_verification": _side_records("left", left_signs, left_offsets),
    }
    doc = {
        "schema": "dual_scorpion.mocopi.hardware_joint_mapping.v1",
        "robot_id": "dual_scorpion_test",
        "verified": True,
        "verification_status": "physically_verified",
        "model_kind": "full_mujoco",
        "sides": {"right": right_doc, "left": left_doc},
        "view_gripper_deg": {
            "right": {"closed": -45.0, "open": 0.0},
            "left": {"closed": 0.0, "open": -45.0},
        },
    }
    path.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return path


def _make_kinematic_dataset(root: Path, repo_id: str) -> Path:
    features = {
        "observation.images.head": {
            "dtype": "video",
            "shape": (3, 48, 64),
            "names": ["channels", "height", "width"],
        },
        "observation.images.wrist_left": {
            "dtype": "video",
            "shape": (3, 48, 64),
            "names": ["channels", "height", "width"],
        },
        "observation.images.wrist_right": {
            "dtype": "video",
            "shape": (3, 48, 64),
            "names": ["channels", "height", "width"],
        },
        "observation.state": {"dtype": "float32", "shape": (16,), "names": KINEMATIC_JOINTS},
        "action": {"dtype": "float32", "shape": (16,), "names": KINEMATIC_JOINTS},
    }
    ds = LeRobotDataset.create(
        repo_id=repo_id,
        fps=10,
        root=root,
        features=features,
        robot_type="dual_scorpion_kinematic",
        use_videos=True,
        rgb_encoder=RGBEncoderConfig(vcodec="h264"),
        image_writer_threads=1,
    )
    # Frame 0: right_joint1=20, right_gripper=-22.5 (50%), left_joint0=15, left_gripper=-45 (100%)
    s0 = np.array([0.0, 20.0, 10.0, 0.0, 0.0, 0.0, 0.0, -22.5, 15.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -45.0], dtype=np.float32)
    s1 = np.array([5.0, 25.0, 15.0, 0.0, 0.0, 0.0, 0.0, -45.0, 20.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
    img = np.full((48, 64, 3), 120, dtype=np.uint8)
    for st, ac in ((s0, s1), (s1, s1)):
        ds.add_frame(
            {
                "task": "Pick cube",
                "observation.images.head": img,
                "observation.images.wrist_left": img,
                "observation.images.wrist_right": img,
                "observation.state": st,
                "action": ac,
            }
        )
    ds.save_episode()
    ds.finalize()
    (root / "meta" / "human_gripper_dataset.json").write_text(
        json.dumps({"schema": "dual_scorpion.human_gripper.dataset.v1", "repo_id": repo_id}),
        encoding="utf-8",
    )
    return root


def test_export_human_gripper_follower_dataset_and_initial_pose(tmp_path: Path) -> None:
    mapping_path = _write_test_mapping(tmp_path / "mapping.yaml")
    src_root = _make_kinematic_dataset(tmp_path / "src_ds", "local/hg-src")
    dst_root = tmp_path / "dst_ds"

    manifest = export_human_gripper_follower_dataset(
        src_root,
        mapping_path,
        dst_root,
        "local/hg-follower",
    )
    assert manifest["robot_type"] == "dual_scorpion_follower"
    assert set(manifest["cameras"]) == {"head", "wrist_left", "wrist_right"}
    assert (dst_root / "meta" / "initial_pose.json").is_file()
    assert (dst_root / "meta" / "dual_scorpion_follower_export.json").is_file()

    # Right joint1 CAD=20, sign=-1, offset=-5 -> -25.0; Right gripper -22.5 -> 50.0%
    init = manifest["initial_pose"]
    assert np.isclose(init["right_joint0.pos"], 10.0)
    assert np.isclose(init["right_joint1.pos"], -25.0)
    assert np.isclose(init["right_joint2.pos"], -25.0)
    assert np.isclose(init["right_gripper.pos"], 50.0)
    # Left joint0 CAD=15, sign=-1, offset=-8 -> -23.0; Left gripper -45 -> 100.0%
    assert np.isclose(init["left_joint0.pos"], -23.0)
    assert np.isclose(init["left_gripper.pos"], 100.0)

    out_ds = LeRobotDataset("local/hg-follower", root=dst_root, video_backend="pyav")
    assert out_ds.meta.robot_type == "dual_scorpion_follower"
    assert len(out_ds) == 2
    assert set(out_ds.meta.camera_keys) == {
        "observation.images.head",
        "observation.images.wrist_left",
        "observation.images.wrist_right",
    }


def test_follower_export_rejects_unresolvable_out_of_range_and_resolves_with_target_pose(tmp_path: Path) -> None:
    import pytest
    from lerobot.configs.video import RGBEncoderConfig
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.full_mujoco import FullMujocoSimulation
    from telegrip.mocopi.geometry import pose as make_pose

    # Create a tight calibration file where left_joint2 has half-range ~ 60 deg
    cal_dir = tmp_path / "cal"
    cal_dir.mkdir()
    cal_doc = {
        f"{side}_joint{j}": {"id": j + 1, "drive_mode": 0, "homing_offset": 0, "range_min": 1365, "range_max": 2730}
        for side in ("left", "right")
        for j in range(7)
    }
    cal_doc["left_gripper"] = {"id": 8, "drive_mode": 0, "homing_offset": 0, "range_min": 1500, "range_max": 2500}
    cal_doc["right_gripper"] = {"id": 8, "drive_mode": 0, "homing_offset": 0, "range_min": 1500, "range_max": 2500}
    (cal_dir / "dual_scorpion_test.json").write_text(json.dumps(cal_doc), encoding="utf-8")

    # 1) Without target_pose, out-of-range joint angle MUST fail instead of emitting broken replay data
    mapping_path = _write_test_mapping(tmp_path / "mapping.yaml")
    bad_src = _make_kinematic_dataset(tmp_path / "bad_src", "local/bad-src")
    # Tighten left_joint2 calibration half-range to ~10 deg so existing left_joint2 (> 10 deg) fails!
    tight_cal = {
        **cal_doc,
        "left_joint2": {"id": 3, "drive_mode": 0, "homing_offset": 0, "range_min": 1950, "range_max": 2150},
    }
    tight_cal_dir = tmp_path / "tight_cal"
    tight_cal_dir.mkdir()
    (tight_cal_dir / "dual_scorpion_test.json").write_text(json.dumps(tight_cal), encoding="utf-8")
    with pytest.raises(ValueError, match="実機校正可動域を超過"):
        export_human_gripper_follower_dataset(
            bad_src, mapping_path, tmp_path / "bad_out", "local/bad-out", calibration_dir=tight_cal_dir
        )
    assert not (tmp_path / "bad_out").exists()

    # 2) With target_pose, out-of-range joint2 is automatically re-solved within calibrated hardware bounds!
    import yaml

    doc = yaml.safe_load(mapping_path.read_text(encoding="utf-8"))
    for side in ("left", "right"):
        doc["sides"][side]["sign"] = [1] * 7
        doc["sides"][side]["offset_deg"] = [0.0] * 7
        for j in range(7):
            rec = doc["sides"][side]["joint_verification"][f"joint{j}"]
            rec["sign"] = 1
            rec["offset_deg"] = 0.0
    mapping_path.write_text(yaml.safe_dump(doc), encoding="utf-8")

    cfg = load_config(Path(__file__).resolve().parents[2] / "config" / "mocopi" / "tracking.yaml")
    sim = FullMujocoSimulation({**cfg["robot"], "fixed_gripper_tcp": True, "start_pose": "neutral"}, gui=False)
    try:
        p0_l, q0_l = sim.arms["left"].solver.fk_solver.compute([15, 0, 10, -45, 0, -25, 0, 0])
        p0_r, q0_r = sim.arms["right"].solver.fk_solver.compute([15, 0, 10, -45, 0, -25, 0, 0])
    finally:
        sim.close()

    pose_names = [f"{s}.{c}" for s in ("right", "left") for c in ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")]
    joint_names = [
        *[f"right_joint{i}.pos" for i in range(7)],
        "right_gripper.pos",
        *[f"left_joint{i}.pos" for i in range(7)],
        "left_gripper.pos",
    ]
    res_src = tmp_path / "res_src"
    ds = LeRobotDataset.create(
        repo_id="local/res-src",
        fps=30,
        root=res_src,
        robot_type="dual_scorpion_kinematic",
        features={
            "observation.images.head": {"dtype": "video", "shape": (3, 32, 32), "names": ["channels", "height", "width"]},
            "observation.state": {"dtype": "float32", "shape": (16,), "names": joint_names},
            "action": {"dtype": "float32", "shape": (16,), "names": joint_names},
            "observation.robot.target_pose": {"dtype": "float32", "shape": (14,), "names": pose_names},
        },
        use_videos=True,
        rgb_encoder=RGBEncoderConfig(vcodec="h264"),
        image_writer_threads=1,
    )
    img = np.zeros((32, 32, 3), dtype=np.uint8)
    tp = np.r_[p0_r, q0_r, p0_l, q0_l].astype(np.float32)
    # Deliberately store left_joint2 = 85 deg (> 60 deg calibrated limit!) in the CAD dataset
    bad_vec = np.array([15, 0, 10, -45, 0, -25, 0, -20, 15, 0, 85, -45, 0, -25, 0, -20], dtype=np.float32)
    for _ in range(4):
        ds.add_frame({"task": "Pick", "observation.images.head": img, "observation.state": bad_vec, "action": bad_vec, "observation.robot.target_pose": tp})
    ds.save_episode()
    ds.finalize()
    (res_src / "meta" / "human_gripper_dataset.json").write_text(
        json.dumps({"schema": "dual_scorpion.human_gripper.dataset.v1", "repo_id": "local/res-src", "active_sides": ["left", "right"]}),
        encoding="utf-8",
    )

    res_out = tmp_path / "res_out"
    manifest = export_human_gripper_follower_dataset(
        res_src, mapping_path, res_out, "local/res-out", calibration_dir=cal_dir
    )
    assert manifest["hardware_limits_verified"] is True
    assert len(manifest["re_solved_episodes"]) == 1
    assert manifest["re_solved_episodes"][0]["after_violations"] == 0
    assert manifest["warnings"] == []
    out_ds = LeRobotDataset("local/res-out", root=res_out, video_backend="pyav")
    acts = np.asarray(out_ds.hf_dataset["action"], dtype=float)
    assert np.all(np.abs(acts[:, 10]) <= 60.0)

    # 3) mapped_raw & identity_raw bypass IK re-solve and keep raw angles (clamping only out-of-range endpoints)
    raw_out = tmp_path / "raw_out"
    raw_man = export_human_gripper_follower_dataset(
        res_src, mapping_path, raw_out, "local/raw-out", calibration_dir=cal_dir, conversion_mode="mapped_raw"
    )
    assert raw_man["conversion_mode"] == "mapped_raw"
    assert raw_man["re_solved_episodes"] == []
    assert raw_man["clamped_values_count"] > 0
    raw_acts = np.asarray(LeRobotDataset("local/raw-out", root=raw_out, video_backend="pyav").hf_dataset["action"], dtype=float)
    assert np.all(np.abs(raw_acts[:, 10]) <= 60.0)

    id_out = tmp_path / "id_out"
    id_man = export_human_gripper_follower_dataset(
        res_src, None, id_out, "local/id-out", robot_id="dual_scorpion_test", calibration_dir=cal_dir, conversion_mode="identity_raw"
    )
    assert id_man["conversion_mode"] == "identity_raw"
    assert id_man["arm_unit"] == "cad_deg_identity"
    id_acts = np.asarray(LeRobotDataset("local/id-out", root=id_out, video_backend="pyav").hf_dataset["action"], dtype=float)
    # right_joint0 was 15 deg CAD -> unchanged 15 deg in identity_raw
    assert np.isclose(id_acts[0, 0], 15.0)
    assert np.all(np.abs(id_acts[:, 10]) <= 60.0)


def test_mocopi_follower_export_api_and_options(monkeypatch, tmp_path: Path) -> None:
    from lelab import mocopi_recording as mr
    from lelab.server import app

    monkeypatch.setattr(mr, "HF_LEROBOT_HOME", tmp_path)
    monkeypatch.setattr(mr, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr("lelab.episode_media.lerobot_cache_root", lambda: tmp_path)
    monkeypatch.setattr(mr, "_config", lambda *_: {"robot": {}, "mocopi": {}, "camera": {}})
    mapping_dir = tmp_path / "mappings"
    mapping_dir.mkdir()
    _write_test_mapping(mapping_dir / "test-mapping.yaml")

    src_root = tmp_path / "local" / "hg-api"
    _make_kinematic_dataset(src_root, "local/hg-api")

    from lelab import scorpion_view

    monkeypatch.setattr(scorpion_view, "SCORPION_MAPPING_DIR", mapping_dir)

    client = TestClient(app)
    opts = client.get("/mocopi-recording/follower-export/options").json()
    assert any(m["name"] == "test-mapping.yaml" for m in opts["mappings"])
    assert any(d["repo_id"] == "local/hg-api" for d in opts["kinematic_datasets"])

    res = client.post(
        "/mocopi-recording/datasets/export-follower",
        json={
            "source_repo_id": "local/hg-api",
            "output_repo_id": "local/hg-api-follower",
            "mapping": "test-mapping.yaml",
        },
    )
    assert res.status_code == 200
    import time as _t

    job_id = res.json()["id"]
    for _ in range(200):
        st = client.get(f"/mocopi-recording/jobs/{job_id}").json()
        if st["status"] != "running":
            break
        _t.sleep(0.05)
    assert st["status"] == "completed", st
    assert st["result"]["exported_repo_id"] == "local/hg-api-follower"
    assert (tmp_path / "local" / "hg-api-follower" / "meta" / "initial_pose.json").is_file()


def test_move_robot_to_pose_bounded_steps_and_rollout_start_pose(monkeypatch, tmp_path: Path) -> None:
    from lelab import replay, rollout

    class FakeFollower:
        def __init__(self, current: dict[str, float]) -> None:
            self.pos = dict(current)
            self.commands: list[dict[str, float]] = []

        def get_joint_positions(self) -> dict[str, float]:
            return dict(self.pos)

        def send_action(self, action: dict[str, float]) -> dict[str, float]:
            self.commands.append(dict(action))
            self.pos.update(action)
            return action

    start = {f"{s}_joint{i}.pos": 0.0 for s in ("left", "right") for i in range(7)}
    start.update({"left_gripper.pos": 0.0, "right_gripper.pos": 0.0})
    goal = {**start, "right_joint1.pos": 24.0, "left_gripper.pos": 60.0}
    fake_bot = FakeFollower(start)

    monkeypatch.setattr("time.sleep", lambda *_: None)
    assert move_robot_to_pose(fake_bot, goal, max_arm_deg_s=12.0, fps=30) is True
    assert np.isclose(fake_bot.pos["right_joint1.pos"], 24.0)
    assert np.isclose(fake_bot.pos["left_gripper.pos"], 60.0)
    # Check max single-tick step <= 0.45 deg (< 0.5 deg hardware cap)
    deltas = [
        abs(b["right_joint1.pos"] - a["right_joint1.pos"])
        for a, b in zip([start, *fake_bot.commands[:-1]], fake_bot.commands, strict=True)
    ]
    assert max(deltas) <= 0.45

    # Verify ReplayRequest defaults & RolloutConfig start_pose_path fields
    assert replay.ReplayRequest(
        robot_model="dual_scorpion",
        follower_left_port="/dev/ttyACM0",
        follower_right_port="/dev/ttyACM1",
        follower_config="ds.json",
        dataset_repo_id="local/ds",
        episode_index=0,
        move_to_initial_pose=True,
    ).move_to_initial_pose is True

    # Verify rollout._resolve_policy_start_pose_path reads train_config -> initial_pose.json
    ds_dir = tmp_path / "local" / "act-ds"
    (ds_dir / "meta").mkdir(parents=True)
    (ds_dir / "meta" / "initial_pose.json").write_text(json.dumps({"initial_pose": goal}), encoding="utf-8")
    ckpt_dir = tmp_path / "ckpt"
    ckpt_dir.mkdir()
    (ckpt_dir / "train_config.json").write_text(
        json.dumps({"dataset": {"repo_id": "local/act-ds", "root": str(ds_dir)}}),
        encoding="utf-8",
    )
    monkeypatch.setattr(rollout, "lerobot_cache_root", lambda: tmp_path / "cache")
    req = rollout.InferenceRequest(
        robot_model="dual_scorpion",
        follower_left_port="/dev/ttyACM0",
        follower_right_port="/dev/ttyACM1",
        follower_config="ds.json",
        policy_ref=str(ckpt_dir),
    )
    resolved = rollout._resolve_policy_start_pose_path(str(ckpt_dir), req)
    assert resolved is not None and json.loads(Path(resolved).read_text()) == goal
    assert (
        RolloutConfig(
            policy=ACTConfig(),
            robot=DualScorpionFollowerConfig(left_arm_port="/dev/ttyACM0", right_arm_port="/dev/ttyACM1"),
            strategy=BaseStrategyConfig(),
            start_pose_path=resolved,
        ).start_pose_path
        == resolved
    )

    # Verify BaseStrategy invokes move_robot_to_pose cleanly when start_pose_path is configured
    shutdown = threading.Event()
    shutdown.set()  # return cleanly immediately after pre-positioning!
    seen_calls: list[dict] = []
    monkeypatch.setattr(
        "lerobot.rollout.strategies.base.move_robot_to_pose",
        lambda inner, tgt, **kw: seen_calls.append(dict(tgt)) or True,
    )
    strat = BaseStrategy(BaseStrategyConfig())
    strat._engine = SimpleNamespace(resume=lambda: None, failed=False, stop=lambda: None)
    strat._interpolator = SimpleNamespace(multiplier=1, needs_new_action=lambda: False, reset=lambda: None)
    ctx = SimpleNamespace(
        runtime=SimpleNamespace(
            cfg=SimpleNamespace(fps=30, duration=1, start_pose_path=resolved, start_pose_max_deg_s=12.0, use_torch_compile=False),
            cadence_report=None,
            shutdown_event=shutdown,
        ),
        hardware=SimpleNamespace(robot_wrapper=SimpleNamespace(inner=fake_bot)),
    )
    strat.run(ctx)
    assert seen_calls == [goal]


def test_mocopi_recording_runs_countdown_after_resetting_expires(tmp_path: Path) -> None:
    import time as _time

    from telegrip.mocopi.dataset.recording import EpisodeRecorder, RecordingSettings

    phases_seen: list[str] = []

    class DummySource:
        def __init__(self, *args, **kwargs):
            self.ep = 0

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def stats(self):
            return {}

        def idle(self):
            return None

        def capture(self, raw, stop_ev, started):
            raw.mkdir(parents=True, exist_ok=True)
            started(0.0, _time.monotonic())
            self.ep += 1

    settings = RecordingSettings(
        mode="mujoco",
        repo_id="local/test-reset-countdown",
        task="Pick",
        reference_id="v",
        num_episodes=2,
        episode_time_s=0.12,
        reset_time_s=0.08,
        countdown_s=0.06,
        fps=10,
    )
    rec = EpisodeRecorder(
        {"robot": {"mujoco_full_model": "dual_scorpion_Full_urdf/with_camera/mujoco/scorpion.xml"}},
        settings,
        tmp_path / "sess",
        tmp_path / "ds",
        source_factory=lambda *a: DummySource(),
    )
    orig_phase = rec._phase

    def track_phase(phase, time_limit_s=None):
        phases_seen.append(phase)
        return orig_phase(phase, time_limit_s)

    rec._phase = track_phase
    rec._validate = lambda row: None
    rec._export = lambda **kw: None
    rec.start()
    rec.worker.join(timeout=10)
    # Between episode 0 and episode 1, resetting MUST be followed by countdown before episode 1 recording!
    assert "resetting" in phases_seen
    idx = phases_seen.index("resetting")
    assert phases_seen[idx + 1] == "countdown"
    assert phases_seen[idx + 2] == "recording"


def test_recording_stops_after_target_episodes_even_when_ik_needs_editing(monkeypatch, tmp_path: Path) -> None:
    import time as _time

    from telegrip.mocopi.dataset import gripper_bundle as gb
    from telegrip.mocopi.dataset.recording import EpisodeRecorder, RecordingSettings

    cal = {
        "calibration_id": "cal-1",
        "sides": {"left": {}, "right": {}},
        "model_provenance": {"fake": True},
        "world": {"reference_id": "ref", "tracking_mode": "upper_body", "source": "mocopi"},
        "evidence": "fake",
    }
    monkeypatch.setattr(gb, "load_calibration", lambda *_: cal)

    class DummySource:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def stats(self):
            return {}

        def idle(self):
            return None

        def capture(self, raw, stop_ev, started):
            raw.mkdir(parents=True, exist_ok=True)
            started(0.0, _time.monotonic())

    # 1) batch mode: if _export() marks synced takes as can_retry_ik, capture MUST NOT loop forever!
    captures_batch = 0

    def validate_synced(row):
        nonlocal captures_batch
        captures_batch += 1
        row.update(start_s=0.0, end_s=1.0, duration_s=1.0, frame_count=30, quality={"passes": True}, reference="ref.json")

    rec_batch = EpisodeRecorder(
        {"mocopi": {"tracking_mode": "upper_body"}},
        RecordingSettings(
            "human-gripper",
            "local/test-no-loop",
            "Pick",
            "ref",
            num_episodes=2,
            episode_time_s=0.1,
            reset_time_s=0.0,
            countdown_s=0.0,
            conversion="batch",
            calibration="fake",
            fake=True,
        ),
        tmp_path / "sess_batch",
        tmp_path / "ds_batch",
        source_factory=lambda *a: DummySource(),
    )
    rec_batch._validate = validate_synced

    def fail_ik(row, **_kw):
        row["metrics"] = {"blocking_frames": 10}
        raise ValueError("Final IK validation failed in 10 frames")

    rec_batch._make_plan = fail_ik
    rec_batch.start()
    rec_batch.worker.join(timeout=10)
    assert captures_batch == 2
    assert len(rec_batch.doc["episodes"]) == 2
    assert all(ep["status"] == "rejected" for ep in rec_batch.doc["episodes"])
    assert all(ep["can_retry_ik"] for ep in rec_batch.status()["episodes"])
    assert rec_batch.status()["current_phase"] == "stopped"

    # 2) defer mode: completes immediately after num_episodes synced captures without running IK!
    captures_defer = 0

    def validate_defer(row):
        nonlocal captures_defer
        captures_defer += 1
        row.update(start_s=0.0, end_s=1.0, duration_s=1.0, frame_count=30, quality={"passes": True}, reference="ref.json")

    rec_defer = EpisodeRecorder(
        {"mocopi": {"tracking_mode": "upper_body"}},
        RecordingSettings(
            "human-gripper",
            "local/test-defer",
            "Pick",
            "ref",
            num_episodes=2,
            episode_time_s=0.1,
            reset_time_s=0.0,
            countdown_s=0.0,
            conversion="defer",
            calibration="fake",
            fake=True,
        ),
        tmp_path / "sess_defer",
        tmp_path / "ds_defer",
        source_factory=lambda *a: DummySource(),
    )
    rec_defer._validate = validate_defer
    rec_defer._export = lambda **kw: (_ for _ in ()).throw(AssertionError("_export must not run in defer mode"))
    rec_defer.start()
    rec_defer.worker.join(timeout=10)
    assert captures_defer == 2
    assert rec_defer.status()["current_phase"] == "completed"
    assert rec_defer.status()["saved_episodes"] == 2


def test_ik_compare_writes_compare_view_and_rebuild_chains_follower_export(monkeypatch, tmp_path: Path) -> None:
    from telegrip.mocopi.dataset import episode_batch, gripper_pipeline

    from lelab import mocopi_recording as mr, scorpion_view
    from lelab.server import app

    state_dir = tmp_path / "state"
    lerobot_home = tmp_path / "lerobot_home"
    mapping_dir = tmp_path / "mappings"
    mapping_dir.mkdir()
    _write_test_mapping(mapping_dir / "test-mapping.yaml")

    sid = "a" * 32
    raw_dir = state_dir / sid / "attempt-0000" / "raw"
    raw_dir.mkdir(parents=True)
    cal_file = tmp_path / "cal.json"
    cal_file.write_text("{}", encoding="utf-8")

    monkeypatch.setattr(mr, "STATE_DIR", state_dir)
    monkeypatch.setattr(mr, "HF_LEROBOT_HOME", lerobot_home)
    monkeypatch.setattr(scorpion_view, "SCORPION_MAPPING_DIR", mapping_dir)
    monkeypatch.setattr(mr, "_recording_gripper_calibration", lambda _p: str(cal_file))
    monkeypatch.setattr(mr, "active", lambda: None)
    monkeypatch.setattr(mr, "stop_all", lambda: None)
    monkeypatch.setattr(mr, "_ensure_idle", lambda: None)

    def _plan_payload(mode_name: str) -> dict:
        frames = []
        for idx in range(3):
            right_q = [float(idx * 5 + j) for j in range(8)]
            left_q = [0.0] * 8
            frames.append(
                {
                    "source_time_s": 10.0 + idx / 30.0,
                    "arms": {
                        "right": {
                            "valid": not (mode_name == "hand-6dof" and idx == 2),
                            "ik_status": "ok",
                            "failure_kind": "out_of_reach" if (mode_name == "hand-6dof" and idx == 2) else None,
                            "joint_deg": right_q,
                            "position_error_m": 0.002 + (0.01 if mode_name == "hand-6dof" else 0.0),
                            "orientation_error_deg": 1.5,
                            "upper_arm_direction_error_deg": 3.0,
                        },
                        "left": {
                            "valid": True,
                            "ik_status": "ok",
                            "failure_kind": None,
                            "joint_deg": left_q,
                            "position_error_m": 0.0,
                            "orientation_error_deg": 0.0,
                            "upper_arm_direction_error_deg": 0.0,
                        },
                    },
                    "collision": {"count": 1 if (mode_name == "hand-6dof" and idx == 1) else 0, "contacts": []},
                }
            )
        return {
            "fps": 30,
            "mode": mode_name,
            "active_sides": ["right"],
            "blocking_reasons": [{"frame": 2, "side": "right", "reason": "out_of_reach"}]
            if mode_name == "hand-6dof"
            else [],
            "frames": frames,
        }

    class FakeManager:
        directory = state_dir / sid
        config = {"robot": {}, "mocopi": {}, "camera": {}}
        settings = SimpleNamespace(
            mode="human-gripper",
            calibration=str(cal_file),
            side="right",
            fps=30,
            obstacles=None,
            ik_mode="trajectory-opt",
        )
        calibration = str(cal_file)
        dataset_root = None

        def status(self):
            return {
                "recording_active": False,
                "dataset": None,
                "settings": {"mode": "human-gripper", "side": "right", "fps": 30},
                "episodes": [
                    {
                        "attempt": 0,
                        "status": "accepted",
                        "raw": str(raw_dir),
                        "quality": {"passes": True},
                        "reference": {"pose": "neutral"},
                        "start_s": 0.0,
                        "end_s": 0.1,
                    }
                ],
            }

        def _make_plan(
            self,
            row,
            *,
            compare=False,
            destination=None,
            mode=None,
            calibration_path=None,
            include_temporal=False,
            compare_modes=None,
            progress_callback=None,
        ):
            dest = Path(destination)
            dest.mkdir(parents=True, exist_ok=True)
            if compare:
                metrics = {}
                modes_to_run = list(compare_modes or ("trajectory-opt", "hand-6dof"))
                for idx, name in enumerate(modes_to_run):
                    if progress_callback is not None:
                        progress_callback(idx, len(modes_to_run), name, "solving")
                    payload = _plan_payload(name)
                    (dest / f"{name}.plan.json").write_text(json.dumps(payload), encoding="utf-8")
                    metrics[name] = {
                        "arms": {
                            "right": {
                                "position_error_m": {"rmse": 0.002 if name == "trajectory-opt" else 0.012, "p95": 0.003, "max": 0.004},
                                "orientation_error_deg": {"rmse": 1.5},
                                "upper_arm_direction_error_deg": {"rmse": 3.0},
                                "success_rate": 1.0 if name == "trajectory-opt" else 0.67,
                                "velocity_deg_s": {"p95": 45.0},
                                "jerk_deg_s3": {"p95": 120.0},
                            }
                        },
                        "collision_rate": 0.0 if name == "trajectory-opt" else 0.33,
                        "ik_time_ms": {"p95": 5.0},
                        "blocking_frames": 0 if name == "trajectory-opt" else 1,
                    }
                    if progress_callback is not None:
                        progress_callback(idx + 1, len(modes_to_run), name, "done")
                return {"metrics": metrics, "path": str(dest)}
            chosen = mode or "trajectory-opt"
            (dest / f"{chosen}.plan.json").write_text(json.dumps(_plan_payload(chosen)), encoding="utf-8")
            return {**row, "plan": str(dest / f"{chosen}.plan.json")}

    monkeypatch.setattr(mr, "_manager", lambda _sid: FakeManager())
    monkeypatch.setattr(gripper_pipeline, "load_plan", lambda path, _cfg: json.loads(Path(path).read_text(encoding="utf-8")))
    monkeypatch.setattr(
        episode_batch,
        "build",
        lambda _cfg, _entries, out_dir, repo_id: (
            _make_kinematic_dataset(Path(out_dir), repo_id),
            (Path(out_dir) / "meta" / "human_gripper_dataset.json").write_text("{}", encoding="utf-8"),
            {"repo_id": repo_id, "episodes": 1, "frames": 2},
        )[-1],
    )

    def _wait_job(job_id: str) -> dict:
        import time as _t

        st: dict = {}
        for _ in range(200):
            st = client.get(f"/mocopi-recording/jobs/{job_id}").json()
            if st["status"] != "running":
                return st
            _t.sleep(0.05)
        return st

    client = TestClient(app)
    cmp_res = client.post(
        f"/mocopi-recording/sessions/{sid}/evaluation/run",
        json={
            "command": "compare",
            "attempt": 0,
            "include_temporal": True,
            "modes": ["trajectory-opt", "hand-6dof"],
        },
    )
    assert cmp_res.status_code == 200, cmp_res.text
    cmp_job_id = cmp_res.json()["id"]
    st = _wait_job(cmp_job_id)
    assert st["status"] == "completed", st
    assert st["result"]["compare_view_file"] == "comparison/compare_view.json"

    view_res = client.get(f"/mocopi-recording/jobs/{cmp_job_id}/files/comparison/compare_view.json")
    assert view_res.status_code == 200, view_res.text
    view = view_res.json()
    assert set(view["modes"]) == {"trajectory-opt", "hand-6dof"}
    assert view["modes"]["trajectory-opt"]["blocking_frames"] == []
    assert view["modes"]["hand-6dof"]["blocking_frames"] == [2]
    assert len(view["modes"]["trajectory-opt"]["joints_deg"]) == 3
    assert len(view["modes"]["trajectory-opt"]["series"]["right"]["max_joint_vel_deg_s"]) == 3

    rebuild_res = client.post(
        f"/mocopi-recording/sessions/{sid}/rebuild/dataset",
        json={
            "repo_id": "local/pick-opt",
            "attempts": [0],
            "ik_mode": "trajectory-opt",
            "follower_output_repo_id": "local/pick-opt-follower",
            "mapping": "test-mapping.yaml",
        },
    )
    assert rebuild_res.status_code == 200, rebuild_res.text
    st = _wait_job(rebuild_res.json()["id"])
    assert st["status"] == "completed", st
    assert st["result"]["repo_id"] == "local/pick-opt"
    assert st["result"]["ik_mode"] == "trajectory-opt"
    assert st["result"]["follower_export"]["exported_repo_id"] == "local/pick-opt-follower"
    assert (lerobot_home / "local" / "pick-opt-follower" / "meta" / "dual_scorpion_follower_export.json").is_file()

    # Overwrite=True cleanly updates both kinematic & follower datasets.
    overwrite_res = client.post(
        f"/mocopi-recording/sessions/{sid}/rebuild/dataset",
        json={
            "repo_id": "local/pick-opt",
            "attempts": [0],
            "ik_mode": "trajectory-opt",
            "overwrite": True,
            "follower_output_repo_id": "local/pick-opt-follower",
            "mapping": "test-mapping.yaml",
        },
    )
    assert overwrite_res.status_code == 200, overwrite_res.text
    st = _wait_job(overwrite_res.json()["id"])
    assert st["status"] == "completed", st
