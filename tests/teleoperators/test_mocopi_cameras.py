"""Offline camera acquisition, synchronization and v3 data checks."""

import json
from pathlib import Path
from threading import Event

import cv2
import numpy as np
import pytest
from telegrip.mocopi.config import load_config
from telegrip.mocopi.dataset.camera_probe import run_camera_test
from telegrip.mocopi.dataset.camera_writer import CameraWriter
from telegrip.mocopi.dataset.capture import FakeCamera
from telegrip.mocopi.dataset.recording import EpisodeRecorder, RecordingSettings
from telegrip.mocopi.dataset.session import Session, camera_profiles
from telegrip.mocopi.dataset.verify import verify_dataset

from lerobot.cameras import v4l2
from lerobot.datasets.camera_profiles import compatible_camera_capture

ROOT = Path(__file__).resolve().parents[2]


def _spec(role, rotation=0, fps=30):
    return {
        "name": role,
        "device": role,
        "width": 96,
        "height": 64,
        "fps": fps,
        "fourcc": "MJPG",
        "rotation": rotation,
        "enabled": True,
    }


@pytest.mark.parametrize(
    ("rotation", "code"),
    [(0, None), (90, cv2.ROTATE_90_CLOCKWISE), (180, cv2.ROTATE_180), (270, cv2.ROTATE_90_COUNTERCLOCKWISE)],
)
def test_rotation_moves_pixels_once(rotation, code):
    reference = FakeCamera(_spec("sample")).read()[1]
    camera = FakeCamera(_spec("sample", rotation))
    image = camera.read()[1]
    assert np.array_equal(image, reference if code is None else cv2.rotate(reference, code))
    assert image.shape == (camera.metadata["height"], camera.metadata["width"], 3)


def test_camera_discovery_rejects_metadata_and_duplicates(monkeypatch):
    cameras = {
        "/dev/video0": {"capture": True, "physical_id": "bus/one", "device": "/dev/video0", "name": "USB"},
        "/dev/video1": {"capture": False, "physical_id": "bus/one", "device": "/dev/video1", "name": "USB"},
        "/dev/v4l/by-path/one": {
            "capture": True,
            "physical_id": "bus/one",
            "device": "/dev/video0",
            "name": "USB",
        },
    }
    monkeypatch.setattr(v4l2, "describe_camera", cameras.__getitem__)
    with pytest.raises(ValueError, match="not a video capture"):
        v4l2.resolve_camera_set({"head": {"device": "/dev/video1"}})
    with pytest.raises(ValueError, match="same physical camera"):
        v4l2.resolve_camera_set(
            {"head": {"device": "/dev/video0"}, "wrist_left": {"device": "/dev/v4l/by-path/one"}}
        )
    with pytest.raises(ValueError, match="different camera"):
        v4l2.resolve_camera_set({"head": {"device": "/dev/video0", "physical_id": "bus/old"}})


def test_list_modes_discards_repeated_intervals():
    listing = """
[0]: 'MJPG'
    Size: Discrete 640x480
        Interval: Discrete 0.033s (30.000 fps)
        Interval: Discrete 0.033s (30.000 fps)
[1]: 'YUYV'
    Size: Discrete 640x480
        Interval: Discrete 0.067s (15.000 fps)"""
    assert [m["fps"] for m in v4l2.parse_camera_modes(listing)] == [[30], [15]]


def test_camera_writer_queue_is_bounded_and_does_not_block_acquisition(tmp_path):
    release = Event()
    entered = Event()
    with (
        (tmp_path / "frames.jsonl").open("w") as index,
        CameraWriter(tmp_path, index, "wrist", frame_limit=1) as writer,
    ):
        save = writer._save

        def slow(*args):
            entered.set()
            assert release.wait(2)
            save(*args)

        writer._save = slow
        color = np.full((64, 96, 3), 120, dtype=np.uint8)
        writer.submit({"file": "first.jpg"}, color)
        assert entered.wait(1)
        try:
            with pytest.raises(RuntimeError, match="saturated"):
                writer.submit({"file": "second.jpg"}, color)
            assert writer.stats()["saturated"] and writer.stats()["max_queue_size"] == 1
            assert not (tmp_path / "first.jpg").exists()
        finally:
            release.set()
    assert (tmp_path / "first.jpg").is_file()
    assert "encode_duration_s" in json.loads((tmp_path / "frames.jsonl").read_text())


@pytest.mark.parametrize(
    ("head", "wrist_sides", "count"),
    [(True, [], 1), (False, ["left", "right"], 1), (True, ["left", "right"], 2)],
)
def test_managed_camera_capture_and_video_roles(tmp_path, head, wrist_sides, count):
    pytest.importorskip("av")
    from lerobot.datasets import LeRobotDataset

    cfg = load_config(ROOT / "config/mocopi/tracking.yaml")
    cfg["camera"] = {**_spec("head"), "enabled": head}
    cfg["wrist_cameras"] = {side: _spec(side, 90 if side == "left" else 270) for side in wrist_sides}
    enabled = ({"head": cfg["camera"]} if head else {}) | {
        f"wrist_{side}": spec for side, spec in cfg["wrist_cameras"].items()
    }
    probe = run_camera_test(enabled, 0.4, 30, fake=True)
    assert probe["passes"] and all(c["status"] == "released" for c in probe["cameras"].values())
    output = tmp_path / "dataset"
    settings = RecordingSettings(
        "mocopi",
        "local/cameras",
        "Camera test",
        "test-world",
        num_episodes=count,
        episode_time_s=0.9,
        countdown_s=0,
        reset_time_s=0,
        fake=True,
        preview=False,
    )
    recorder = EpisodeRecorder(cfg, settings, tmp_path / "session", output)
    recorder.start()
    recorder.worker.join(20)
    assert not recorder.worker.is_alive()
    status = recorder.status()
    assert status["current_phase"] == "completed", str(status["episodes"][-1])
    assert status["converted_episodes"] == count
    dataset = LeRobotDataset(settings.repo_id, root=output, video_backend="pyav")
    assert set(dataset.meta.camera_keys) == {f"observation.images.{name}" for name in enabled}
    frame = dataset[0]
    for role, spec in enabled.items():
        assert tuple(frame[f"observation.images.{role}"].shape) == (
            (3, 96, 64) if spec["rotation"] else (3, 64, 96)
        )
    assert verify_dataset(output)["status"] == "ok"
    raw = Session(status["episodes"][0]["raw"])
    assert not raw.meta["gripper_recorded"]
    assert all(info["writer"]["max_queue_size"] > 0 for info in camera_profiles(raw).values())
    assert all(report["passes"] for report in status["episodes"][0]["quality"]["camera"].values())


def test_camera_probe_rejects_15_fps_for_a_30_fps_dataset():
    report = run_camera_test({"head": _spec("head"), "wrist_left": _spec("left", fps=15)}, 0.5, 30, fake=True)
    assert not report["passes"]
    assert report["cameras"]["wrist_left"]["actual_fps"] < 16


def test_managed_camera_disconnect_marks_episode_failed(tmp_path, monkeypatch):
    from telegrip.mocopi.dataset import recording_sources

    class DisconnectingCamera(FakeCamera):
        def read(self):
            if self.metadata["name"] == "left" and self.index >= 2:
                raise RuntimeError("left camera disconnected")
            return super().read()

    monkeypatch.setattr(recording_sources, "FakeCamera", DisconnectingCamera)
    cfg = load_config(ROOT / "config/mocopi/tracking.yaml")
    cfg["camera"] = _spec("head")
    cfg["wrist_cameras"] = {"left": _spec("left")}
    settings = RecordingSettings(
        "mocopi",
        "local/disconnect",
        "Camera test",
        "test-world",
        num_episodes=1,
        episode_time_s=0.5,
        countdown_s=0,
        fake=True,
        preview=False,
    )
    out = tmp_path / "dataset"
    recorder = EpisodeRecorder(cfg, settings, tmp_path / "raw", out)
    recorder.start()
    recorder.worker.join(8)
    status = recorder.status()
    assert status["current_phase"] == "failed"
    assert "camera disconnected" in status["error"]
    assert not out.exists()


def test_merge_rejects_rotation_even_when_the_image_shape_matches(tmp_path):
    roots = [tmp_path / name for name in ("first", "second")]
    for root, rotation in zip(roots, (0, 180), strict=True):
        (root / "meta").mkdir(parents=True)
        file = root / "meta/human_gripper_dataset.json"
        file.write_text(json.dumps({"cameras": {"head": _spec("head", rotation)}}))
    with pytest.raises(ValueError, match="rotation"):
        compatible_camera_capture(roots)


def test_human_gripper_keeps_sixteen_channels_and_rejects_changed_camera_on_resume(tmp_path):
    import shutil

    from telegrip.mocopi.dataset import episode_batch, gripper_pipeline
    from telegrip.mocopi.dataset.with_camera_cad import require_model

    from lerobot.datasets import LeRobotDataset
    from tests.teleoperators.test_mocopi_recording import fake_source, make_demo

    pytest.importorskip("mujoco")
    pytest.importorskip("av")
    cfg = load_config(ROOT / "config/mocopi/tracking.yaml")
    cfg["recording_model_provenance"] = require_model(cfg)
    demo, calibration, marks = make_demo(cfg, tmp_path / "fixture")
    raw = Session(demo)
    meta = raw.meta
    for role, rotation in (("wrist_left", 90), ("wrist_right", 270)):
        camera = FakeCamera(_spec(role, rotation))
        (raw.root / role).mkdir()
        path = raw.root / f"{role}.jsonl"
        with (
            path.open("w") as index,
            CameraWriter(raw.root, index, role, frame_limit=len(raw.camera)) as writer,
        ):
            for number, stamp in enumerate(raw.camera_times):
                file = f"{role}/{number:03}.jpg"
                writer.submit(
                    {"file": file, "timestamp_s": stamp}, np.full((96, 64, 3), number * 10, dtype=np.uint8)
                )
        meta["accessories"][role] = {**camera.metadata, "frames": len(raw.camera), "file": path.name}
    (raw.root / "session.json").write_text(json.dumps(meta))
    output = tmp_path / "dataset"
    settings = RecordingSettings(
        "human-gripper",
        "local/camera-hg",
        "Pick cube",
        "fake-epoch",
        num_episodes=2,
        episode_time_s=0.34,
        reset_time_s=0,
        countdown_s=0,
        side="left",
        park=[0.0] * 8,
        calibration=str(calibration),
        fake=True,
        reference_points=[{k: v for k, v in row.items() if k != "timestamp_s"} for row in marks],
    )
    recorder = EpisodeRecorder(
        cfg, settings, tmp_path / "recording", output, source_factory=fake_source(demo, marks)
    )
    recorder.start()
    recorder.worker.join(30)
    assert not recorder.worker.is_alive()
    status = recorder.status()
    assert status["current_phase"] == "completed", status["error"]
    assert status["converted_episodes"] == 2
    dataset = LeRobotDataset(settings.repo_id, root=output, video_backend="pyav")
    assert dataset.features["action"]["shape"] == (16,)
    assert dataset.features["observation.state"]["shape"] == (16,)
    assert len(dataset.meta.camera_keys) == 3

    from lerobot.policies.act.configuration_act import ACTConfig
    from lerobot.policies.pi05.configuration_pi05 import PI05Config
    from lerobot.utils.feature_utils import dataset_to_policy_features

    policy_features = dataset_to_policy_features(dataset.features)
    inputs = {name: policy_features[name] for name in (*dataset.meta.camera_keys, "observation.state")}
    for policy in (ACTConfig, PI05Config):
        config = policy(input_features=inputs.copy(), output_features={"action": policy_features["action"]})
        config.validate_features()
        assert set(config.image_features) == set(dataset.meta.camera_keys)
        assert config.image_features["observation.images.wrist_left"].shape == (3, 96, 64)

    entry = status["episodes"][0]
    changed = tmp_path / "changed"
    shutil.copytree(entry["raw"], changed)
    path = changed / "session.json"
    document = json.loads(path.read_text())
    document["accessories"]["wrist_left"]["rotation"] = 270
    path.write_text(json.dumps(document))
    with pytest.raises(ValueError, match="matching camera profiles"):
        episode_batch.build(
            cfg,
            [{**entry, "raw": changed, "calibration": calibration}],
            output,
            settings.repo_id,
            resume=True,
        )
    assert gripper_pipeline.verify_dataset(output, config=cfg)["episodes"] == 2
