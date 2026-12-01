"""Offline checks for multi-episode recording, publication and recovery."""

import json
import shutil
import time
from pathlib import Path

import pytest
from telegrip.mocopi.config import load_config
from telegrip.mocopi.dataset import episode_batch, gripper_bundle as bundle, gripper_pipeline as pipeline
from telegrip.mocopi.dataset.recording import EpisodeRecorder, RecordingSettings
from telegrip.mocopi.dataset.table_calibration import tcp_rotation
from telegrip.mocopi.dataset.with_camera_cad import require_model
from telegrip.mocopi.full_mujoco import FullMujocoSimulation
from telegrip.mocopi.geometry import pose

from tests.teleoperators.test_human_gripper_table import _trial

ROOT = Path(__file__).resolve().parents[2]


def make_demo(config, root):
    root.mkdir(parents=True, exist_ok=True)
    raw, recipe, _, _, base_tcp, basis, points, axes = _trial(config, root)
    source, calibration = root / "recipe.json", root / "calibration.json"
    bundle.write_new_json(source, recipe)
    bundle.build_calibration(config, source, calibration)
    sim = FullMujocoSimulation(
        {**config["robot"], "start_pose": "neutral", "fixed_gripper_tcp": True}, gui=False
    )
    try:
        fk = sim.arms["left"].solver.fk_solver
        targets = [pose(*fk.compute([0.12 * i, 0, 0, 0, 0, 0, 0])) for i in range(7)]
    finally:
        sim.close()
    demo = raw(
        "demo", [base_tcp(tcp_rotation(basis, axes[i]), xyz) for i, xyz in enumerate(points)] + targets
    )
    marks = [
        {"side": "left", "timestamp_s": i / 30, "robot_point_m": xyz.tolist()} for i, xyz in enumerate(points)
    ]
    return demo.root, calibration, marks


def fake_source(demo, marks):
    """Timed test source for the web adapter with a synthetic wrist, encoder and camera."""

    class FakeSources:
        def __init__(self, config, settings, calibration, publish):
            self.recorder = publish.__self__
            self.publish = publish

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return None

        def stats(self):
            return {
                "mocopi": {"hz": 60, "age_s": 0},
                "head": {"hz": 30, "age_s": 0},
                "gripper_left": {"hz": 60, "age_s": 0, "count": 1000, "physical_deg": 0, "joint_deg": 0},
            }

        def idle(self):
            return None

        def capture(self, raw, stop, started):
            now = time.monotonic()
            shutil.copytree(demo, raw)
            mocopi = raw / "mocopi.jsonl"
            rows = [json.loads(line) for line in mocopi.read_text().splitlines()]
            for row in rows:
                row["frame_id"] += 100 * int(raw.parent.name.split("-")[1])
            mocopi.write_text("".join(json.dumps(row) + "\n" for row in rows))
            meta = raw / "session.json"
            if not meta.exists():
                meta = raw / "meta.json"
            data = json.loads(meta.read_text())
            data["task"] = self.recorder.settings.task
            meta.write_text(json.dumps(data))
            # The real adapter accepts operator contact marks. This mock provides known reference measurements.
            started(now, now)
            with self.recorder.lock:
                self.recorder.mark_rows = marks
                self.recorder.task_start = 3 / 30
            self.publish(
                {
                    "joints": {"joint0_L": 0.01},
                    "contacts": [],
                    "updated_at": time.time(),
                    "ik_mode": "Synthetic input preview",
                }
            )
            stop.wait(2)

    return FakeSources


def until(recorder, predicate):
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        status = recorder.status()
        if predicate(status):
            return status
        if status["current_phase"] == "failed":
            pytest.fail(status["error"])
        time.sleep(0.01)
    pytest.fail(str(recorder.status()))


def test_hundred_attempts_and_interrupted_take(tmp_path):
    class FastSource:
        def __init__(self, *_):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def stats(self):
            return {}

        def idle(self):
            pass

        def capture(self, raw, stop, started):
            raw.mkdir(parents=True)
            started(time.monotonic(), time.monotonic())

    settings = RecordingSettings(
        "mocopi", "local/test-100", "Task", "world", num_episodes=100, countdown_s=0, reset_time_s=0
    )
    session = tmp_path / "session"
    rec = EpisodeRecorder({}, settings, session, tmp_path / "data", source_factory=FastSource)
    rec.doc.update(phase="recording", episodes=[{"status": "recording", "attempt": 0}])
    rec._save()
    rec = EpisodeRecorder({}, settings, session, tmp_path / "data", source_factory=FastSource)
    assert rec.status()["failed_episodes"] == 1

    def validate(row):
        if row["attempt"] == 1:
            raise ValueError("Fake camera missed frames")

    rec._validate = validate
    rec._export = lambda: None
    rec.start()
    rec.worker.join(15)
    status = rec.status()
    assert status["current_phase"] == "completed"
    assert (status["attempted_episodes"], status["saved_episodes"], status["rejected_episodes"]) == (
        102,
        100,
        1,
    )
    assert [r["attempt"] for r in status["episodes"]] == list(range(102))


def test_record_resume_and_multi_episode_export(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("av")
    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    config["recording_model_provenance"] = require_model(config)
    demo, calibration, marks = make_demo(config, tmp_path / "input")
    directory, output = tmp_path / "session", tmp_path / "dataset"
    settings = RecordingSettings(
        "human-gripper",
        "local/test-episode-resume",
        "Pick cube",
        "fake-epoch",
        num_episodes=3,
        episode_time_s=0.32,
        reset_time_s=2,
        countdown_s=0.05,
        side="left",
        park=[0.0] * 8,
        calibration=str(calibration),
        reference_points=[{k: v for k, v in row.items() if k != "timestamp_s"} for row in marks],
        fake=True,
    )
    factory = fake_source(demo, marks)
    rec = EpisodeRecorder(config, settings, directory, output, source_factory=factory)
    rec.start()
    until(rec, lambda s: s["current_phase"] == "recording")
    rec.control("rerecord")
    until(rec, lambda s: s["attempted_episodes"] == 2 and s["current_phase"] == "recording")
    rec.control("pause")
    until(rec, lambda s: s["current_phase"] == "paused")
    rec.control("resume")
    until(rec, lambda s: s["current_phase"] == "resetting")
    rec.control("next")
    until(rec, lambda s: s["saved_episodes"] == 1 and s["current_phase"] == "resetting")
    rec.control("stop")
    rec.worker.join(5)
    assert rec.status()["current_phase"] == "stopped"
    rec = EpisodeRecorder(config, settings, directory, output, source_factory=factory)
    rec.start(export_only=True)
    rec.worker.join(40)
    assert rec.status()["converted_episodes"] == 1, rec.status()["error"]
    rec.start()
    until(rec, lambda s: s["current_phase"] == "completed")
    rec.worker.join(3)
    status = rec.status()
    assert (status["rejected_episodes"], status["converted_episodes"]) == (2, 3)
    verified = pipeline.verify_dataset(output, config=config)
    assert verified["episodes"] == 3
    assert [r["dataset_episode_index"] for r in status["episodes"] if r["status"] == "converted"] == [0, 1, 2]

    from telegrip.mocopi.dataset.gripper_hardware import dataset_trajectory

    selected = status["episodes"][-1]
    times, joints, report = dataset_trajectory(output, pipeline.load_plan(selected["plan"], config))
    assert report["episode_index"] == 2
    assert joints.shape == (len(times), 16)
    assert report["first_action_time_s"] == pytest.approx(1 / settings.fps)

    # A crash during the final rename restores the last finalized dataset.
    previous = output.with_name("." + output.name + ".previous")
    output.rename(previous)
    with episode_batch.dataset_lock(output) as path:
        episode_batch.recover(path)
    assert pipeline.verify_dataset(output, config=config)["episodes"] == 3


def test_half_rate_camera_rejected_at_30_hz():
    import numpy as np
    from telegrip.mocopi.dataset.gripper_quality import camera_quality

    timestamps = np.arange(60) / 15
    target = np.arange(100) / 30
    quality = camera_quality(timestamps, target, 1 / 30)
    assert not quality["passes"]
    assert quality["duplicate_rate"] > 0.4


@pytest.mark.parametrize("recover_existing", [True, False])
def test_mocopi_publish_protects_existing_data_and_rejects_bad_staging(
    tmp_path, monkeypatch, recover_existing
):
    from telegrip.mocopi.dataset import recording, verify

    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    settings = RecordingSettings("mocopi", "local/atomic", "Camera test", "test-world")
    output = tmp_path / "dataset"
    recorder = EpisodeRecorder(config, settings, tmp_path / "session", output)
    recorder.doc["episodes"].append({"status": "accepted", "raw": "stub", "start_s": 0, "end_s": 1})
    converted = []

    def convert(_paths, staged, *_args, **_kwargs):
        converted.append(staged)
        staged.mkdir()
        (staged / "bad").touch()

    monkeypatch.setattr(recording, "convert_sessions", convert)
    monkeypatch.setattr(
        verify, "verify_dataset", lambda *_args, **_kwargs: {"status": "failed", "errors": ["failed video"]}
    )
    if recover_existing:
        previous = output.with_name(".dataset.previous")
        previous.mkdir()
        (previous / "previously-verified").touch()
        with pytest.raises(ValueError, match="dataset exists"):
            recorder._export()
        assert (output / "previously-verified").exists()
        assert not converted
    else:
        with pytest.raises(ValueError, match="failed video"):
            recorder._export()
        assert not output.exists()
        assert len(converted) == 1 and not converted[0].exists()


def test_receive_detects_world_reset():
    from types import SimpleNamespace

    from telegrip.mocopi.dataset.recording_sources import _Receive

    class Receiver:
        epoch = 0

        def poll(self):
            self.epoch += 1
            return [
                SimpleNamespace(
                    valid=True, timestamp=time.monotonic(), frame_id=self.epoch, stream_epoch=self.epoch
                )
            ]

    device = _Receive(SimpleNamespace(observe=lambda *_: None), Receiver())
    device.poll()
    with pytest.raises(ValueError, match="World reference"):
        device.poll()


def test_managed_trim_keeps_archives_and_omits_tail_from_alignment(tmp_path):
    from telegrip.mocopi.dataset import gripper_pipeline
    from telegrip.mocopi.dataset.session import Session, aligned_segments

    from tests.teleoperators.test_human_gripper_pipeline import _raw_session

    initial = pose()
    raw = _raw_session(
        tmp_path / "raw",
        [{"left": initial, "right": initial} for _ in range(12)],
        {"left": initial, "right": initial},
        active=("left",),
    )
    path = raw.root / "camera.jsonl"
    camera_bytes = path.read_bytes()
    ticks = (raw.root / "gripper_left.jsonl").read_bytes()
    settings = RecordingSettings(
        "mocopi", "local/test-tail", "Cube", "reference", episode_time_s=1, trim_end_s=0.10
    )
    rec = EpisodeRecorder({}, settings, tmp_path / "session", tmp_path / "dataset")
    rec.task_start = 0
    row = {"raw": str(raw.root)}
    rec._validate(row)
    trimmed = Session(raw.root)
    assert row["trim_end_s"] == 0.10
    assert trimmed.usable_end_s == pytest.approx(raw.camera_times[-1] - 0.10)
    assert path.read_bytes() == camera_bytes
    assert (raw.root / "gripper_left.jsonl").read_bytes() == ticks
    assert len(trimmed.camera) < len(raw.camera)
    assert gripper_pipeline._stream(trimmed, "gripper_left")[1][-1] <= trimmed.usable_end_s
    segments, _ = aligned_segments(trimmed, 30, 0.06)
    assert segments[0][-1]["grid_s"] <= trimmed.usable_end_s + 1e-9
    with pytest.raises(ValueError, match="shorter than episode"):
        RecordingSettings("mocopi", "local/test-tail", "Cube", "reference", episode_time_s=1, trim_end_s=1)
