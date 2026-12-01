# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Tests for lelab.server — FastAPI app and ConnectionManager."""

from __future__ import annotations

import time
from pathlib import Path
from unittest.mock import AsyncMock, MagicMock

import pytest
from fastapi.testclient import TestClient

# A browser sends an Accept header that prefers HTML on navigations/hard-reloads.
BROWSER_ACCEPT = {"accept": "text/html,application/xhtml+xml,application/xml;q=0.9,*/*;q=0.8"}

REQUIRED_PATHS = {
    "/health",
    "/get-configs",
    "/move-arm",
    "/stop-teleoperation",
    "/teleoperation-status",
    "/joint-positions",
    "/start-recording",
    "/stop-recording",
    "/recording-status",
    "/start-calibration",
    "/stop-calibration",
    "/calibration-status",
    "/datasets",
    "/jobs",
    "/available-ports",
    "/setup-human-gripper",
    "/start-human-gripper-calibration",
    "/available-cameras",
    "/mocopi-recording/cameras/devices",
    "/mocopi-recording/cameras/test",
    "/hf-auth-status",
}


def test_app_exposes_required_endpoints() -> None:
    from lelab.server import app

    paths = set(app.openapi()["paths"])
    missing = REQUIRED_PATHS - paths
    assert not missing, f"missing routes: {missing}"


def test_joint_data_websocket_accepts_client(client: TestClient) -> None:
    with client.websocket_connect("/ws/joint-data"):
        pass


def test_shutdown_lets_an_active_recording_finalize(monkeypatch: pytest.MonkeyPatch) -> None:
    """Without this the daemon recording thread dies unfinalized on Ctrl+C."""
    from lelab import record
    from lelab.server import app

    stop = MagicMock()
    monkeypatch.setattr(record, "stop_recording_and_wait", stop)
    with TestClient(app):
        stop.assert_not_called()
    stop.assert_called_once_with()


def test_health_endpoint_returns_200(client: TestClient) -> None:
    response = client.get("/health")
    assert response.status_code == 200


def test_health_endpoint_returns_dict(client: TestClient) -> None:
    response = client.get("/health")
    body = response.json()
    assert isinstance(body, dict)


def test_unknown_route_returns_404(client: TestClient) -> None:
    response = client.get("/this-does-not-exist")
    assert response.status_code == 404


def test_human_gripper_setup_passes_the_selected_port_and_motor_to_lerobot(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    from lelab import server
    from lerobot.motors.human_gripper import HumanGripperSetupConfig

    setup = MagicMock(return_value=1_000_000)
    monkeypatch.setattr(server, "find_available_ports", lambda: ["/dev/test-gripper"])
    monkeypatch.setattr(server, "setup_human_gripper", setup)
    payload = {"name": "HumanGripper_R", "port": "/dev/test-gripper", "model": "scs0009", "motor_id": 2}

    response = client.post("/setup-human-gripper", json=payload)

    assert response.status_code == 200
    assert response.json() == {"name": "HumanGripper_R", "motor_id": 2, "baudrate": 1_000_000}
    setup.assert_called_once_with(
        HumanGripperSetupConfig(name="HumanGripper_R", port="/dev/test-gripper", model="scs0009", motor_id=2)
    )


def test_human_gripper_setup_refuses_to_write_during_recording(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    from lelab import record, server

    setup = MagicMock()
    monkeypatch.setattr(server, "setup_human_gripper", setup)
    monkeypatch.setattr(record, "recording_active", True)

    response = client.post(
        "/setup-human-gripper", json={"name": "HumanGripper_L", "port": "/dev/test-gripper"}
    )

    assert response.status_code == 409
    setup.assert_not_called()


def test_human_gripper_setup_refuses_an_unavailable_port(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    from lelab import server

    setup = MagicMock()
    monkeypatch.setattr(server, "setup_human_gripper", setup)
    monkeypatch.setattr(server, "find_available_ports", list)

    response = client.post(
        "/setup-human-gripper", json={"name": "HumanGripper_L", "port": "/dev/test-gripper"}
    )

    assert response.status_code == 400
    setup.assert_not_called()


@pytest.mark.parametrize("cancel", [False, True])
def test_human_gripper_calibration_checks_session_and_step(
    client: TestClient, monkeypatch: pytest.MonkeyPatch, tmp_path: Path, cancel: bool
) -> None:
    from lelab import calibrate, server

    manager = calibrate.CalibrationManager()
    monkeypatch.setattr(server, "calibration_manager", manager)
    monkeypatch.setattr(server, "find_available_ports", lambda: ["/dev/test-gripper"])
    payload = {"name": "HumanGripper_R", "port": "/dev/test-gripper"}
    path = tmp_path / "HumanGripper_R.json"

    def measure(config, confirm):
        assert (config.name, config.port) == (payload["name"], payload["port"])
        for message in ("Halfway open", "Fully close", "Fully open"):
            confirm(message)
        path.touch()
        return path

    def wait_for(status: str) -> dict:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            result = client.get("/calibration-status").json()
            if result["status"] == status:
                return result
            assert result["status"] != "error", result
            time.sleep(0.01)
        pytest.fail(f"Calibration did not reach {status!r}")

    monkeypatch.setattr(calibrate, "calibrate_human_gripper", measure)
    response = client.post("/start-human-gripper-calibration", json=payload)
    assert response.status_code == 200
    session = response.json()["session_id"]

    try:
        for step in (1, 2, 3):
            status = wait_for("waiting")
            assert status["session_id"] == session
            assert status["step"] == step
            assert client.post("/setup-human-gripper", json=payload).status_code == 409
            assert (
                client.post(
                    "/complete-calibration-step", params={"step": step, "session_id": "old-session"}
                ).json()["success"]
                is False
            )
            assert (
                client.post(
                    "/complete-calibration-step", params={"step": step - 1, "session_id": session}
                ).json()["success"]
                is False
            )
            assert not path.exists()
            if cancel and step == 2:
                assert client.post("/stop-calibration").json()["success"] is False
                assert client.post("/stop-calibration", params={"session_id": session}).json()["success"]
                assert wait_for("idle")["calibration_active"] is False
                assert not path.exists()
                break
            assert client.post(
                "/complete-calibration-step", params={"step": step, "session_id": session}
            ).json()["success"]
        else:
            assert str(path) in wait_for("completed")["message"]
            assert path.is_file()
    finally:
        manager.stop_calibration_process()


@pytest.mark.parametrize("unsafe_name", ["evil..name", "..config", "back\\door"])
def test_delete_calibration_config_rejects_unsafe_name(client: TestClient, unsafe_name: str) -> None:
    """A config name with path-traversal characters is rejected before any
    filesystem access — distinct from the "not found" path, so the guard is
    proven to fire. The validator also blocks "/" and "\\"."""
    response = client.delete(f"/calibration-configs/teleop/{unsafe_name}")
    assert response.status_code == 200
    body = response.json()
    assert body["success"] is False
    assert "Invalid configuration name" in body["message"]


@pytest.fixture
def spa_client(tmp_path: Path) -> TestClient:
    """Serves a stand-in frontend build, since editable installs do not build frontend/dist."""
    from fastapi import FastAPI

    from lelab.server import SPAStaticFiles

    (tmp_path / "index.html").write_text("<!doctype html><html></html>")
    app = FastAPI()
    app.mount("/", SPAStaticFiles(directory=tmp_path, html=True))
    return TestClient(app)


def test_spa_deep_link_serves_index_html(spa_client: TestClient) -> None:
    """A browser hard-reload of a client-side route returns the SPA shell, not a 404."""
    response = spa_client.get("/recording", headers=BROWSER_ACCEPT)
    assert response.status_code == 200
    assert response.text.lstrip().lower().startswith("<!doctype html")


def test_spa_fallback_does_not_mask_api_404(spa_client: TestClient) -> None:
    """Non-HTML clients (XHR, curl, API typos) still get a real 404, not the SPA shell."""
    response = spa_client.get("/recording", headers={"accept": "application/json"})
    assert response.status_code == 404


def test_spa_fallback_respects_explicit_html_refusal(spa_client: TestClient) -> None:
    """`text/html;q=0` is an explicit refusal — it must not get the SPA shell."""
    response = spa_client.get("/recording", headers={"accept": "application/json,text/html;q=0"})
    assert response.status_code == 404


@pytest.mark.parametrize(
    ("accept", "expected"),
    [
        ("text/html,application/xhtml+xml,application/xml;q=0.9,*/*;q=0.8", True),
        ("text/html", True),
        ("text/html;q=0.5", True),
        ("application/json", False),
        ("*/*", False),
        ("", False),
        ("text/html;q=0", False),
        ("application/json,text/html;q=0", False),
        ("text/html;q=bogus", False),
    ],
)
def test_accepts_html(accept: str, expected: bool) -> None:
    from lelab.server import _accepts_html

    assert _accepts_html(accept) is expected


def test_connection_manager_tracks_connect_and_disconnect() -> None:
    from lelab.server import ConnectionManager

    mgr = ConnectionManager()
    fake_ws = MagicMock()
    fake_ws.accept = AsyncMock()

    import asyncio

    asyncio.run(mgr.connect(fake_ws))
    assert fake_ws in mgr.active_connections

    mgr.disconnect(fake_ws)
    assert fake_ws not in mgr.active_connections


def test_connection_manager_broadcast_sync_does_not_block_without_loop() -> None:
    from lelab.server import ConnectionManager

    mgr = ConnectionManager()
    # Should enqueue without raising even if there are no consumers.
    mgr.broadcast_joint_data_sync({"shoulder_pan.pos": 1.0})


def _install_fake_pygrabber(monkeypatch: pytest.MonkeyPatch, filter_graph_cls) -> None:
    import sys
    import types

    module = types.ModuleType("pygrabber.dshow_graph")
    module.FilterGraph = filter_graph_cls
    monkeypatch.setitem(sys.modules, "pygrabber", types.ModuleType("pygrabber"))
    monkeypatch.setitem(sys.modules, "pygrabber.dshow_graph", module)


def _install_fake_comtypes(
    monkeypatch: pytest.MonkeyPatch,
    co_initialize,
    co_uninitialize,
) -> None:
    import sys
    import types

    module = types.ModuleType("comtypes")
    module.CoInitialize = co_initialize
    module.CoUninitialize = co_uninitialize
    monkeypatch.setitem(sys.modules, "comtypes", module)


def test_windows_cameras_initializes_com_in_worker_thread(monkeypatch: pytest.MonkeyPatch) -> None:
    """DirectShow is called only while COM is initialized for this thread."""
    from lelab import server

    events = []

    class _FakeGraph:
        def get_input_devices(self) -> list[str]:
            events.append("enumerate")
            return ["USB webcam"]

    _install_fake_comtypes(
        monkeypatch,
        lambda: events.append("initialize"),
        lambda: events.append("uninitialize"),
    )
    _install_fake_pygrabber(monkeypatch, _FakeGraph)

    assert server._windows_cameras() == [
        {"index": 0, "name": "USB webcam", "available": True},
    ]
    assert events == ["initialize", "enumerate", "uninitialize"]


def test_windows_cameras_uses_real_directshow_names(monkeypatch: pytest.MonkeyPatch) -> None:
    """The Windows path returns pygrabber's real device names in index order so
    the frontend can match each camera to its browser deviceId (issues #12/#16).
    """
    from lelab import server

    class _FakeGraph:
        def get_input_devices(self) -> list[str]:
            return ["USB2.0_CAM1", "ASUS FHD webcam"]

    _install_fake_pygrabber(monkeypatch, _FakeGraph)

    assert server._windows_cameras() == [
        {"index": 0, "name": "USB2.0_CAM1", "available": True},
        {"index": 1, "name": "ASUS FHD webcam", "available": True},
    ]


def test_windows_cameras_falls_back_when_pygrabber_unavailable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """If pygrabber is missing or its COM init fails, enumeration degrades to the
    generic cv2 probe instead of erroring."""
    from lelab import server

    class _BoomGraph:
        def __init__(self) -> None:
            raise RuntimeError("DirectShow/COM unavailable")

    _install_fake_pygrabber(monkeypatch, _BoomGraph)
    sentinel = [{"index": 0, "name": "Camera 0", "available": True}]
    monkeypatch.setattr(server, "_generic_cv2_cameras", lambda backend: sentinel)

    assert server._windows_cameras() == sentinel


@pytest.mark.parametrize("name_present", [True, False])
def test_linux_cameras_use_shared_v4l2_discovery(tmp_path, monkeypatch, name_present) -> None:
    from lelab import server
    from lerobot.cameras import v4l2

    dev, sysfs = tmp_path / "dev", tmp_path / "sys"
    dev.mkdir()
    for index in (0, 1):
        (dev / f"video{index}").touch()
    if name_present:
        (sysfs / "video0").mkdir(parents=True)
        (sysfs / "video0" / "name").write_text("HD Pro Webcam C920\n")
    monkeypatch.setattr(v4l2, "DEV", dev)
    monkeypatch.setattr(v4l2, "SYS", sysfs)
    monkeypatch.setattr(Path, "is_char_device", lambda path: path.parent == dev)
    monkeypatch.setattr(v4l2, "_query", lambda node: (node.name == "video0", "usb-test"))
    cameras = server._linux_cameras()
    assert [(camera["index"], camera["name"]) for camera in cameras] == [
        (0, "HD Pro Webcam C920" if name_present else "video0")
    ]


def test_import_model_route_returns_record(client, monkeypatch) -> None:
    from lelab import server

    fake = {
        "id": "act_imported_x",
        "name": "Imported · model",
        "state": "done",
        "config": {"dataset_repo_id": "(imported)", "policy_type": "act"},
        "output_dir": "/tmp/model",
        "started_at": 1.0,
        "ended_at": 1.0,
        "runner": "imported",
        "hf_repo_id": None,
    }
    from lelab.jobs import JobRecord

    monkeypatch.setattr(
        server.job_registry,
        "register_imported",
        lambda source, name=None: JobRecord(**fake),
    )
    resp = client.post("/jobs/import", json={"source": "/tmp/model"})
    assert resp.status_code == 201
    assert resp.json()["runner"] == "imported"


def test_import_model_route_maps_value_error_to_400(client, monkeypatch) -> None:
    from lelab import server

    def boom(source, name=None):
        raise ValueError("No usable model at '/tmp/x'")

    monkeypatch.setattr(server.job_registry, "register_imported", boom)
    resp = client.post("/jobs/import", json={"source": "/tmp/x"})
    assert resp.status_code == 400
    assert "No usable model" in resp.json()["detail"]


def test_datasets_local_scope_skips_hub_merge(client, monkeypatch) -> None:
    """`?scope=local` returns the local-only listing and never runs the
    Hub-merging path (which would issue a Hugging Face API call)."""
    from lelab import datasets as datasets_mod

    local = [{"repo_id": "pusht", "last_modified": None, "private": False, "source": "local"}]

    def boom() -> list:
        raise AssertionError("list_all_datasets must not run for scope=local")

    monkeypatch.setattr(datasets_mod, "list_local_datasets_with_source", lambda: local)
    monkeypatch.setattr(datasets_mod, "list_all_datasets", boom)

    resp = client.get("/datasets?scope=local")
    assert resp.status_code == 200
    assert resp.json() == local


def test_datasets_default_scope_uses_merged_listing(client, monkeypatch) -> None:
    from lelab import datasets as datasets_mod

    merged = [{"repo_id": "x", "last_modified": None, "private": False, "source": "both"}]
    monkeypatch.setattr(datasets_mod, "list_all_datasets", lambda: merged)

    resp = client.get("/datasets")
    assert resp.status_code == 200
    assert resp.json() == merged


def test_joint_frames_keep_only_the_latest_and_reset_on_restart() -> None:
    from lelab.server import ConnectionManager

    mgr = ConnectionManager()
    mgr.is_running = True
    mgr.active_connections.append(MagicMock())
    mgr.broadcast_joint_data_sync({"type": "joint_update", "timestamp": 1})
    mgr.broadcast_joint_data_sync({"type": "joint_update", "timestamp": 2})
    assert mgr._latest_joint_frame["timestamp"] == 2
    assert mgr.broadcast_queue.empty()

    mgr.is_running = False
    mgr.start_broadcast_thread()
    try:
        assert mgr._latest_joint_frame is None
    finally:
        mgr.stop_broadcast_thread()
