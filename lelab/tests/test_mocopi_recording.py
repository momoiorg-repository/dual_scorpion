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
