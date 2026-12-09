"""WITMOTION WT901BLECL 5.0 notifications and dual BLE acquisition."""

from __future__ import annotations

import asyncio
import contextlib
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from .base import GripperImuSample

# Vendor BLE 5.0 sample: WITMOTION/WitBluetooth_BWT901BLE5_0, Python device_model.py.
SERVICE = "0000ffe5-0000-1000-8000-00805f9a34fb"
NOTIFY = "0000ffe4-0000-1000-8000-00805f9a34fb"
WRITE = "0000ffe9-0000-1000-8000-00805f9a34fb"
RATES = {10: 0x06, 20: 0x07, 50: 0x08, 100: 0x09, 200: 0x0B}


def _bleak():
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError as exc:
        raise RuntimeError("Install the locked mocopi extra to enable WT901BLECL Bluetooth") from exc
    return BleakClient, BleakScanner


async def discover_witmotion(timeout_s=4.0):
    _, scanner = _bleak()
    return await scanner.discover(timeout=timeout_s, return_adv=True)


async def list_witmotion(timeout_s=4.0):
    devices = await discover_witmotion(timeout_s)
    rows = []
    for device, advertisement in devices.values():
        name = advertisement.local_name or device.name or ""
        if SERVICE in advertisement.service_uuids or name.upper().startswith(("WT", "WIT", "BWT")):
            rows.append({"name": name or "WITMOTION", "address": device.address, "rssi_dbm": advertisement.rssi})
    return sorted(rows, key=lambda item: item["address"])


def parse_notification(data: bytes, side: str, received_s: float) -> tuple[GripperImuSample | None, dict]:
    """Decode one 20-byte GATT notification. No internal clock or sequence is in 0x61."""
    if len(data) != 20 or data[0] != 0x55:
        raise ValueError("Invalid WT901BLECL notification length or header")
    diagnostic = {"side": side, "host_monotonic_s": received_s, "packet_hex": data.hex()}
    if data[1] == 0x61:
        values = np.asarray(struct.unpack_from("<9h", data, 2), dtype=float) / 32768
        roll_pitch_yaw = values[6:] * 180
        diagnostic["euler_deg"] = roll_pitch_yaw.tolist()
        sample = GripperImuSample(
            timestamp_s=received_s, side=side, accel_mps2=values[:3] * (16 * 9.80665),
            gyro_rads=values[3:6] * np.deg2rad(2000),
            orientation_xyzw=Rotation.from_euler("xyz", roll_pitch_yaw, degrees=True).as_quat(),
            source_type="wt901blecl_5.0",
        ).validate()
        return sample, diagnostic
    if data[1] != 0x71:
        raise ValueError(f"Unsupported WT901BLECL notification 0x{data[1]:02x}")
    register = struct.unpack_from("<H", data, 2)[0]
    diagnostic["register"] = register
    if register == 0x3A:
        diagnostic["magnetic_ut"] = (np.asarray(struct.unpack_from("<3h", data, 4)) / 120).tolist()
    if register == 0x51:
        w, x, y, z = np.asarray(struct.unpack_from("<4h", data, 4), dtype=float) / 32768
        quaternion = np.array([x, y, z, w])
        norm = np.linalg.norm(quaternion)
        if not 0.85 <= norm <= 1.15:
            raise ValueError("Invalid WT901BLECL quaternion register response")
        diagnostic["quaternion_xyzw"] = (quaternion / norm).tolist()
    return None, diagnostic


@dataclass
class _DeviceStream:
    address: str
    connected: bool = False
    error: str | None = None
    reconnects: int = 0
    received: int = 0
    invalid: int = 0
    overruns: int = 0
    last_s: float | None = None
    periods: deque = field(default_factory=lambda: deque(maxlen=512))


class WitMotionBleGroup:
    """Receive independent left/right notifications on one BLE event loop."""

    def __init__(self, addresses: dict[str, str], *, rate_hz: int = 100, configure_rate: bool = False):
        normalized = {side: address.strip() for side, address in addresses.items()}
        if (not normalized or not normalized.keys() <= {"left", "right"} or not all(normalized.values())
                or len({value.casefold() for value in normalized.values()}) != len(normalized)):
            raise ValueError("Assign a different BLE device address to each selected gripper")
        if rate_hz not in RATES:
            raise ValueError(f"Choose a WT901BLECL rate from {sorted(RATES)} Hz")
        self.client_type, _ = _bleak()
        self.streams = {side: _DeviceStream(address) for side, address in normalized.items()}
        self.rate_hz, self.configure_rate = rate_hz, configure_rate
        self._samples = deque(maxlen=8192)
        self._notifications = deque(maxlen=8192)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._loop = None
        self._task = None
        self._thread = threading.Thread(target=self._run, name="WT901BLECL", daemon=True)
        self._thread.start()

    def _run(self):
        async def run():
            self._loop, self._task = asyncio.get_running_loop(), asyncio.current_task()
            scan_lock = asyncio.Lock()
            if not self._stop.is_set():
                async with asyncio.TaskGroup() as group:
                    for side, stream in self.streams.items():
                        group.create_task(self._connect(side, stream, scan_lock))

        with contextlib.suppress(asyncio.CancelledError):
            asyncio.run(run())

    async def _connect(self, side, stream, scan_lock):
        device = None
        delay = 0.5
        while not self._stop.is_set():
            try:
                if device is None:
                    async with scan_lock:
                        devices = await discover_witmotion(3.0)
                    device = next((d for d, _ in devices.values() if d.address.casefold() == stream.address.casefold()), None)
                    if device is None:
                        raise RuntimeError("Assigned device was not found in BLE advertisements")
                async with self.client_type(device, timeout=8.0) as client:
                    service = client.services.get_service(SERVICE)
                    if service is None or service.get_characteristic(NOTIFY) is None:
                        raise RuntimeError("Device does not expose the WT901BLECL 5.0 notification service")
                    writer = service.get_characteristic(WRITE)
                    await client.start_notify(NOTIFY, lambda _, data: self._receive(side, stream, bytes(data)))
                    with self._lock:
                        stream.connected, stream.error, stream.last_s = True, None, None
                    delay = 0.5
                    if self.configure_rate and writer is not None:
                        for command in (b"\xff\xaa\x69\x88\xb5", bytes((255, 170, 3, RATES[self.rate_hz], 0))):
                            await client.write_gatt_char(writer, command, response="write" in writer.properties)
                            await asyncio.sleep(0.1)
                    while client.is_connected and not self._stop.is_set():
                        if writer is not None:
                            for address in (0x51, 0x3A):
                                await client.write_gatt_char(writer, bytes((255, 170, 0x27, address, 0)),
                                                             response="write" in writer.properties)
                                await asyncio.sleep(0.25)
                        await asyncio.sleep(0.5)
                    if not self._stop.is_set():
                        raise RuntimeError("WT901BLECL disconnected. Retrying")
            except Exception as exc:
                with self._lock:
                    stream.error = str(exc)
                    stream.reconnects += 1
                device = None
            finally:
                with self._lock:
                    stream.connected = False
            await asyncio.sleep(delay)
            delay = min(delay * 2, 4.0)

    def _receive(self, side, stream, data):
        stamp = time.monotonic()
        with self._lock:
            try:
                sample, diagnostic = parse_notification(data, side, stamp)
            except ValueError as exc:
                stream.invalid += 1
                sample = None
                diagnostic = {"side": side, "host_monotonic_s": stamp, "packet_hex": data.hex(), "error": str(exc)}
            if sample is not None:
                if stream.last_s is not None:
                    stream.periods.append(stamp - stream.last_s)
                stream.last_s = stamp
                stream.received += 1
                stream.overruns += len(self._samples) == self._samples.maxlen
                self._samples.append(sample)
            self._notifications.append(diagnostic)

    def read_batch(self):
        with self._lock:
            samples = list(self._samples)
            self._samples.clear()
        return samples

    def read_notifications(self):
        with self._lock:
            notifications = list(self._notifications)
            self._notifications.clear()
        return notifications

    def status(self):
        with self._lock:
            result = {}
            for side, stream in self.streams.items():
                periods = np.asarray(stream.periods)
                median = float(np.median(periods)) if periods.size else None
                result[side] = {
                    "address": stream.address, "connected": stream.connected, "error": stream.error,
                    "received": stream.received, "invalid_notifications": stream.invalid,
                    "queue_overruns": stream.overruns, "reconnect_attempts": stream.reconnects,
                    "requested_hz": self.rate_hz if self.configure_rate else None,
                    "measured_hz": float(1 / periods.mean()) if periods.size else None,
                    "jitter_ms": float(1000 * periods.std()) if periods.size else None,
                    "long_gaps_in_window": int((periods > 1.8 * median).sum()) if median else 0,
                    "age_s": time.monotonic() - stream.last_s if stream.last_s is not None else None,
                    "packet_drop_counter_available": False,
                }
        return result

    def close(self):
        self._stop.set()
        if self._loop is not None:
            with contextlib.suppress(RuntimeError):
                self._loop.call_soon_threadsafe(self._task.cancel)
        self._thread.join(timeout=10.0)
