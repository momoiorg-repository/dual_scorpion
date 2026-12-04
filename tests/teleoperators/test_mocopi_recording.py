"""Offline checks for multi-episode recording, publication and recovery."""

import json
import shutil
import time
from pathlib import Path
from threading import Event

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
    from telegrip.mocopi.dataset.capture import CaptureRejectedError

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
            if raw.parent.name == "attempt-0002":
                raise RuntimeError("Tracking interruption") from CaptureRejectedError("Tracking interruption")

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
        103,
        100,
        2,
    )
    assert status["episodes"][2]["reason"] == "Tracking interruption"
    assert [r["attempt"] for r in status["episodes"]] == list(range(103))


def test_redeems_synchronized_ik_rejections_using_pose_solver(tmp_path, monkeypatch):
    cal = {
        "calibration_id": "fake",
        "sides": {"left": {}, "right": {}},
        "model_provenance": {"fake": True},
        "world": {"reference_id": "ref", "tracking_mode": "upper_body", "source": "mocopi"},
        "evidence": "fake",
    }
    monkeypatch.setattr(bundle, "load_calibration", lambda *_: cal)
    settings = RecordingSettings(
        "human-gripper", "local/retry", "Task", "ref", calibration="fake", ik_mode="default", fake=True
    )
    recorder = EpisodeRecorder(
        {"mocopi": {"tracking_mode": "upper_body"}}, settings, tmp_path / "takes", tmp_path / "data"
    )
    row = {
        "attempt": 0,
        "status": "rejected",
        "reason": "IK",
        "raw": str(tmp_path / "takes/attempt-0000/raw"),
        "quality": {"passes": True},
        "reference": "ref.json",
        "metrics": {"blocking_frames": 12},
        "start_s": 0,
        "end_s": 1,
    }
    recorder.doc["episodes"] = [row, {"attempt": 1, "status": "rejected", "reason": "Excluded by operator"}]

    def solve(_config, _raw, _calibration, _path, *, mode, **_rest):
        assert mode == "hand-6dof"
        return {mode: {"blocking_frames": 0}}

    def build(_config, rows, _output, _repo, *, resume):
        assert len(rows) == 1 and rows[0]["attempt"] == 0
        assert Path(rows[0]["plan"]).name == "hand-6dof.plan.json"
        return {"episodes": 1}

    monkeypatch.setattr(pipeline, "run", solve)
    monkeypatch.setattr(episode_batch, "build", build)
    recorder.start(export_only=True, retry_ik=True)
    recorder.worker.join(5)
    status = recorder.status()
    assert status["current_phase"] == "completed", status["error"]
    assert [r["status"] for r in status["episodes"]] == ["converted", "rejected"]
    assert status["episodes"][0]["reason"] is None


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
    until(rec, lambda s: s["current_phase"] == "resetting")
    rec.control("next")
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


def test_reference_points_fail_early_and_use_the_verified_pose_timestamp(tmp_path, monkeypatch):
    from types import SimpleNamespace

    import numpy as np
    from telegrip.mocopi.dataset.recording_sources import RecordingSources

    now = 100.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    points = [[0.0, 0.0, 0.1], [0.1, 0.0, 0.1], [0.0, 0.1, 0.1]]
    settings = RecordingSettings(
        "mocopi",
        "local/test-marks",
        "Cube",
        "test-world",
        reference_time_s=1,
        reference_points=[{"side": "right", "robot_point_m": p} for p in points],
    )
    config = {"tracking": {"max_pair_dt_s": 0.08}}
    recorder = EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")
    offset = np.array([0.02, 0.0, -0.02])
    recorder.calibration = {
        "method": "with_camera_table",
        "robot_from_world": np.eye(4),
        "sides": {"right": {"source_from_tcp": np.eye(4), "tcp_to_contact_m": offset}},
        "registration": {"threshold_m": 0.005},
    }
    sources = RecordingSources(config, settings, recorder.calibration, recorder._set_preview)
    recorder.sources = sources
    recorder._started(now, now)

    with pytest.raises(ValueError, match="stale"):
        recorder.control("mark")
    now = 100.2
    sources.observe("mocopi", now - 0.01, SimpleNamespace(bones={18: pose(points[0])}))
    with pytest.raises(ValueError, match=r"right mark 1: 28\.3 mm"):
        recorder.control("mark")
    assert not recorder.mark_rows
    with pytest.raises(ValueError, match="Confirm the World reference"):
        recorder.control("next")

    for index, point in enumerate(points):
        now = 100.3 + index * 0.1
        sources.observe("mocopi", now - 0.01, SimpleNamespace(bones={18: pose(point - offset)}))
        recorder.control("mark")
        assert recorder.mark_rows[-1]["timestamp_s"] == pytest.approx(now - 100.01)
    assert recorder.task_start == pytest.approx(0.6)
    assert len(recorder.mark_rows) == 3


def test_reference_deadline_ends_the_take_without_starting_the_task(tmp_path):
    settings = RecordingSettings(
        "mocopi",
        "local/test-deadline",
        "Cube",
        "test-world",
        reference_time_s=0.1,
        reference_points=[{"side": "left", "robot_point_m": [0.1, 0.1, 0.1]}],
    )
    recorder = EpisodeRecorder({}, settings, tmp_path / "session", tmp_path / "dataset")

    class Capture:
        def capture(self, _raw, stop, started):
            now = time.monotonic()
            started(now, now)
            assert stop.wait(1)

    recorder._capture(Capture(), tmp_path / "raw")
    assert recorder.task_start is None
    with pytest.raises(ValueError, match="timed out"):
        recorder.control("mark")


def test_cube_setup_snapshot_is_used_after_resuming(tmp_path, monkeypatch):
    from telegrip.mocopi.dataset import cube_trial, recording_sources

    monkeypatch.setattr(
        bundle,
        "load_calibration",
        lambda *_args: {
            "calibration_id": "offline",
            "sides": {"right": {}},
            "model_provenance": {"model": "with-camera"},
            "world": {"reference_id": "test-world", "source": "mocopi", "tracking_mode": "upper_body"},
            "evidence": "fake",
        },
    )
    config = {"mocopi": {"tracking_mode": "upper_body"}}
    obstacle = {"name": "bench", "center_m": [0.1, 0.1, 0.15], "half_size_m": [0.2, 0.3, 0.04]}
    workcell = tmp_path / "workcell.yaml"
    workcell.write_text(json.dumps({"schema": "dual_scorpion.mocopi.obstacles.v1", "obstacles": [obstacle]}))
    scene = tmp_path / "cube.yaml"
    profile = {
        "table_name": "bench",
        "cube_size_m": 0.04,
        "cube_mass_kg": 0.03,
        "surface_friction": 0.4,
        "lift_height_m": 0.05,
        "placement_tolerance_m": 0.02,
        "settle_s": 0.2,
        "cube_start_xy_m": [0.278, 0.1],
        "cube_goal_xy_m": [0.2, 0.2],
    }
    settings = RecordingSettings(
        "human-gripper",
        "local/test-cube",
        "Cube",
        "test-world",
        side="right",
        park=[0.0] * 8,
        fake=True,
        calibration="fake.json",
        obstacles=str(workcell),
        cube_scene=str(scene),
    )
    scene.write_text(json.dumps({**profile, "cube_start_yaw_deg": 45}))
    with pytest.raises(ValueError, match="cube_start_xy_m must fit"):
        EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")

    scene.write_text(json.dumps(profile))
    first = EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")
    assert first.status()["cube_setup"]["table_top_m"] == pytest.approx(0.19)
    assert first.cube_scene["side"] == "right"
    # Changing the YAML paths only affects newly created sessions.
    workcell.write_text("changed workcell")
    scene.write_text("changed scene")
    resumed = EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")
    assert resumed.obstacles == first.obstacles
    assert cube_trial.load_scene(("right",), resumed.obstacles, resumed.cube_scene) == first.cube_scene

    def plan(_config, _raw, _calibration, _output, *, obstacles, **_options):
        assert obstacles == first.obstacles
        return {settings.ik_mode: {"blocking_frames": 0}}

    monkeypatch.setattr(pipeline, "run", plan)
    resumed._make_plan({"raw": str(tmp_path / "raw"), "reference": "marks.json", "start_s": 0, "end_s": 1})
    preview = recording_sources.RecordingSources(
        {**config, "robot": {}, "recording_obstacles": resumed.obstacles},
        settings,
        resumed.calibration,
        lambda _: None,
    )
    simulated = []

    class Simulation:
        def __init__(self, _config, *, gui, obstacles):
            simulated.append((gui, obstacles))
            preview.stop.set()

        def close(self):
            pass

    monkeypatch.setattr(recording_sources, "FullMujocoSimulation", Simulation)
    preview._run_preview()
    assert simulated == [(False, first.obstacles)]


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

    source = SimpleNamespace(
        calibration=None, settings=SimpleNamespace(raw_only=False), observe=lambda *_: None
    )
    device = _Receive(source, Receiver())
    device.poll()
    with pytest.raises(ValueError, match="World reference"):
        device.poll()


def test_raw_calibration_rejects_pose_discontinuity_even_with_continuous_frame_ids():
    from types import SimpleNamespace

    from telegrip.mocopi.dataset.recording_sources import _Receive
    from telegrip.mocopi.sources import fake_pair

    before, _ = fake_pair(0, time.monotonic())
    after, _ = fake_pair(0, time.monotonic())
    before.frame_id, after.frame_id = 10, 11
    jump = pose([0.5, 0, 0])
    after.bones = {bone: jump @ transform for bone, transform in after.bones.items()}
    source = SimpleNamespace(
        config=load_config(ROOT / "config/mocopi/tracking.yaml"),
        calibration=None,
        settings=SimpleNamespace(raw_only=True),
        observe=lambda *_: None,
    )
    samples = iter([[before], [after]])
    receiver = _Receive(source, SimpleNamespace(poll=lambda: next(samples)))
    receiver.start_capture(Event())
    assert receiver.poll()[0] is before
    with pytest.raises(ValueError, match="Head pose discontinuity"):
        receiver.poll()


def test_receive_ignores_pose_changes_at_take_boundaries():
    from types import SimpleNamespace

    from telegrip.mocopi.dataset.recording_sources import _Receive
    from telegrip.mocopi.sources import fake_pair

    def sample(index, x):
        row, _ = fake_pair(0, time.monotonic())
        row.frame_id = index
        row.bones = {bone: pose([x, 0, 0]) @ transform for bone, transform in row.bones.items()}
        return [row]

    samples = iter([sample(0, 0), sample(1, 0.5), sample(2, 1.0), sample(3, 1.5)])
    source = SimpleNamespace(
        config=load_config(ROOT / "config/mocopi/tracking.yaml"),
        calibration={"registration": {"mode": "neutral_pose"}},
        settings=SimpleNamespace(raw_only=False),
        observe=lambda *_: None,
    )
    receiver = _Receive(source, SimpleNamespace(poll=lambda: next(samples)))
    stop = Event()
    receiver.start_capture(stop)
    assert receiver.poll()[0].frame_id == 0
    stop.set()
    assert receiver.poll()[0].frame_id == 1
    receiver.end_capture()
    assert receiver.poll()[0].frame_id == 2
    receiver.start_capture(Event())
    assert receiver.poll()[0].frame_id == 3


def test_raw_pivot_take_publishes_coverage_and_contact_without_changing_raw_capture(tmp_path, monkeypatch):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.dataset import recording_sources

    class PivotMotion(recording_sources.FakeMocopi):
        def poll(self):
            samples = super().poll()
            for sample in samples:
                t = sample.frame_id * 0.13
                orientation = Rotation.from_rotvec([0.26 * np.sin(t), 0.25 * np.cos(t), 0.05 * np.sin(2 * t)])
                offset = np.array([0.04, -0.03, 0.08])
                sample.bones[18] = pose(-orientation.apply(offset), orientation.as_quat())
                sample.bones[14] = pose()
            return samples

    monkeypatch.setattr(recording_sources, "FakeMocopi", PivotMotion)
    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    config["camera"].update(width=96, height=64)
    settings = RecordingSettings(
        "mocopi",
        "local/pivot-live",
        "Synthetic pivot preview",
        "test-world",
        num_episodes=1,
        countdown_s=0.1,
        episode_time_s=2,
        side="right",
        preview=False,
        raw_only=True,
        fake=True,
    )
    recorder = EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")
    recorder.start()
    recorder.worker.join(12)
    assert not recorder.worker.is_alive()
    status = recorder.status()
    assert status["current_phase"] == "completed", status["error"]
    assert status["saved_episodes"] == 1 and status["dataset"] is None
    graph = status["preview"]["pivot"]
    assert graph["second_axis_deg_target"] == 4
    assert graph["inlier_percent_target"] == 70
    assert graph["contact_threshold_mm"] == 5
    points = graph["points"]
    assert 3 <= len(points) <= 8
    assert points[0]["elapsed_s"] >= 0 and points[-1]["elapsed_s"] <= settings.episode_time_s
    assert points[-1]["second_axis_deg"] > 4 and points[-1]["inlier_percent"] == 100
    raw = Path(status["episodes"][0]["raw"]) / "mocopi.jsonl"
    assert len(raw.read_text().splitlines()) > 3 * len(points)


def test_raw_mocopi_pivot_mode_publishes_spine_compensated_preview(tmp_path, monkeypatch):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from telegrip.mocopi.dataset import recording_sources

    class SwayingPivotMotion(recording_sources.FakeMocopi):
        def poll(self):
            samples = super().poll()
            for sample in samples:
                t = sample.frame_id * 0.13
                sway = np.array([0.045 * np.sin(t), 0.035 * np.cos(1.2 * t), 0.0])
                orientation = Rotation.from_rotvec([0.24 * np.sin(t), 0.22 * np.cos(t), 0.05 * np.sin(2 * t)])
                offset = np.array([0.04, -0.03, 0.08])
                sample.bones[7] = pose(np.array([0.0, 0.0, 1.3]) + sway)
                sample.bones[18] = pose(sway - orientation.apply(offset), orientation.as_quat())
                sample.bones[14] = pose()
            return samples

    monkeypatch.setattr(recording_sources, "FakeMocopi", SwayingPivotMotion)
    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    config["camera"].update(width=96, height=64)
    settings = RecordingSettings(
        "mocopi",
        "local/pivot-live-mocopi",
        "Synthetic mocopi pivot preview",
        "test-world",
        num_episodes=1,
        countdown_s=0.1,
        episode_time_s=2,
        side="right",
        preview=False,
        raw_only=True,
        pivot_mode="mocopi",
        fake=True,
    )
    recorder = EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")
    recorder.start()
    recorder.worker.join(12)
    assert not recorder.worker.is_alive()
    status = recorder.status()
    assert status["current_phase"] == "completed", status["error"]
    graph = status["preview"]["pivot"]
    assert graph["second_axis_deg_target"] == 3.0
    assert graph["inlier_percent_target"] == 70
    assert graph["contact_threshold_mm"] == 50
    assert graph["pivot_mode"] == "mocopi"
    assert graph["points"][-1]["second_axis_deg"] > 3.0
    assert graph["points"][-1]["inlier_percent"] >= 90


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


def test_early_next_keeps_task_end_and_advances_to_reset(tmp_path):
    pytest.importorskip("cv2")
    from telegrip.mocopi.dataset.session import Session

    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    config["camera"].update(width=96, height=64)
    settings = RecordingSettings(
        "mocopi",
        "local/test-next",
        "Cube",
        "reference",
        episode_time_s=30,
        trim_end_s=1,
        num_episodes=2,
        reset_time_s=5,
        countdown_s=0,
        preview=False,
        fake=True,
    )
    recorder = EpisodeRecorder(config, settings, tmp_path / "session", tmp_path / "dataset")
    recorder.start()
    try:
        until(recorder, lambda s: s["current_phase"] == "recording" and s["phase_elapsed_seconds"] >= 0.4)
        recorder.control("next")
        status = until(recorder, lambda s: s["current_phase"] == "resetting")
        assert status["saved_episodes"] == 1, status["episodes"]
        row = status["episodes"][0]
        session = Session(row["raw"])
        assert 0.30 < row["duration_s"] < 1
        assert row["end_s"] <= recorder.task_end_s
        assert session.meta["trim_end_s"] == 0
        assert session.usable_end_s is None
    finally:
        if recorder.worker.is_alive():
            recorder.control("stop")
        recorder.worker.join(5)
    assert recorder.status()["current_phase"] == "stopped"
