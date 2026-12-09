import asyncio
import struct
import time
from types import SimpleNamespace

import numpy as np
import pytest
from telegrip.mocopi.imu import witmotion


def test_wt901blecl_uses_host_clock_and_separate_register_evidence():
    data = b"\x55\x61" + struct.pack("<9h", 0, -2048, 2048, 16384, 0, 0, 0, 0, 16384)
    sample, raw = witmotion.parse_notification(data, "right", 12.5)
    assert sample.timestamp_s == raw["host_monotonic_s"] == 12.5
    np.testing.assert_allclose(sample.accel_mps2, [0, -9.80665, 9.80665])
    np.testing.assert_allclose(sample.gyro_rads, [np.deg2rad(1000), 0, 0])
    np.testing.assert_allclose(sample.orientation_xyzw, [0, 0, np.sqrt(0.5), np.sqrt(0.5)])
    assert raw["packet_hex"] == data.hex()
    packet = b"\x55\x71\x51\x00" + struct.pack("<8h", 32767, 0, 0, 0, 0, 0, 0, 0)
    sample, reply = witmotion.parse_notification(packet, "right", 12.51)
    assert sample is None
    assert reply["quaternion_xyzw"] == [0, 0, 0, 1]
    with pytest.raises(ValueError, match="length or header"):
        witmotion.parse_notification(data[:-1], "right", 12.6)


def test_dual_wt901blecl_assignments_and_reconnect(monkeypatch):
    addresses = {"left": "left-imu", "right": "right-imu"}
    packet = b"\x55\x61" + struct.pack("<9h", *([0] * 9))
    connections = dict.fromkeys(addresses.values(), 0)
    commands = []
    notifications = []

    class Client:
        def __init__(self, device, timeout):
            self.device = device
            self.is_connected = True
            self.services = SimpleNamespace(get_service=lambda _: self)

        async def __aenter__(self):
            connections[self.device.address] += 1
            return self

        async def __aexit__(self, *_):
            self.is_connected = False

        def get_characteristic(self, uuid):
            return SimpleNamespace(properties=["write"], uuid=uuid)

        async def start_notify(self, uuid, callback):
            assert uuid == witmotion.NOTIFY
            callback(None, packet)
            callback(None, packet[:-1])
            notifications.append(self.device.address)
            if self.device.address == addresses["left"] and connections[self.device.address] == 1:
                self.is_connected = False

        async def write_gatt_char(self, characteristic, data, response):
            commands.append((self.device.address, data))
            await asyncio.sleep(0)

    async def discover(_timeout):
        return {address: (SimpleNamespace(address=address), None) for address in addresses.values()}

    monkeypatch.setattr(witmotion, "_bleak", lambda: (Client, None))
    monkeypatch.setattr(witmotion, "discover_witmotion", discover)
    with pytest.raises(ValueError, match="different"):
        witmotion.WitMotionBleGroup({"left": "X", "right": "x"})

    pair = witmotion.WitMotionBleGroup(addresses, rate_hz=100, configure_rate=True)
    try:
        start = time.monotonic()
        while time.monotonic() - start < 3 and connections[addresses["left"]] < 2:
            time.sleep(0.01)
        samples = pair.read_batch()
        status = pair.status()
        assert {sample.side for sample in samples} == {"left", "right"}
        assert status["left"]["reconnect_attempts"] >= 1
        assert status["left"]["received"] >= 2 and status["right"]["received"] >= 1
        assert status["right"]["invalid_notifications"] == 1
        assert (addresses["right"], b"\xff\xaa\x03\x09\x00") in commands
        assert not status["right"]["packet_drop_counter_available"]
    finally:
        pair.close()


def test_recorded_imu_adapter_isolates_left_and_right_rows(tmp_path):
    import json

    from telegrip.mocopi.imu import RecordedImuAdapter

    imu_file = tmp_path / "imu.jsonl"
    rows = [
        {"timestamp_s": 0.0, "side": "left", "accel_mps2": [1.0, 0.0, 9.81], "gyro_rads": [0.1, 0.0, 0.0]},
        {"timestamp_s": 0.0, "side": "right", "accel_mps2": [-1.0, 0.0, 9.81], "gyro_rads": [-0.1, 0.0, 0.0]},
        {"timestamp_s": 0.02, "side": "left", "accel_mps2": [1.2, 0.0, 9.81], "gyro_rads": [0.2, 0.0, 0.0]},
        {"timestamp_s": 0.02, "side": "right", "accel_mps2": [-1.2, 0.0, 9.81], "gyro_rads": [-0.2, 0.0, 0.0]},
        {"timestamp_s": 0.04, "side": None, "accel_mps2": [0.0, 0.0, 9.81], "gyro_rads": [0.0, 0.0, 0.0]},
    ]
    imu_file.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")

    with pytest.raises(ValueError, match="'left' or 'right'"):
        RecordedImuAdapter(imu_file, "center")

    left_samples = RecordedImuAdapter(imu_file, "left").read_batch()
    right_samples = RecordedImuAdapter(imu_file, "right").read_batch()
    assert len(left_samples) == 3
    assert len(right_samples) == 3
    assert all(s.side == "left" for s in left_samples)
    assert all(s.side == "right" for s in right_samples)
    assert left_samples[0].accel_mps2[0] == pytest.approx(1.0)
    assert right_samples[0].accel_mps2[0] == pytest.approx(-1.0)
    assert left_samples[1].gyro_rads[0] == pytest.approx(0.2)
    assert right_samples[1].gyro_rads[0] == pytest.approx(-0.2)


def test_apriltag_assets_match_default_board_config():
    import json
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    cfg_yaml = (root / "config" / "mocopi" / "apriltag_board.default.yaml").read_text(encoding="utf-8")
    asset_yaml = (root / "assets" / "apriltags" / "apriltag_board_default.yaml").read_text(encoding="utf-8")
    assert cfg_yaml == asset_yaml

    manifest = json.loads((root / "assets" / "apriltags" / "manifest.json").read_text(encoding="utf-8"))
    by_id = {int(row["marker_id"]): row for row in manifest["markers"]}
    assert sorted(by_id) == [2, 3, 6, 7, 100, 101, 102, 103]
    assert by_id[2]["black_border_size_mm"] == pytest.approx(20.0)
    assert by_id[6]["black_border_size_mm"] == pytest.approx(20.0)
    assert by_id[3]["black_border_size_mm"] == pytest.approx(28.0)
    assert by_id[7]["black_border_size_mm"] == pytest.approx(28.0)

