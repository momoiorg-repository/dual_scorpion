"""Concrete IMU adapters: mocopi orientation, serial JSON/CSV IMU, UDP IMU, recorded, and fake."""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from ..dataset.gripper_calibration import BONES
from .base import GripperImuSample, ImuCapabilities, ImuProbeResult


class MocopiOrientationImuAdapter:
    """Adapter exposing Sony mocopi wrist bone orientation (NO raw accel/gyro available over UDP).

    Sony's mocopi UDP skeleton stream transmits 27-bone local orientations (`btdt`).
    It does NOT expose raw accelerometer, gyroscope, or sensor temperature registers.
    This adapter exposes only the actual available orientation quaternion at ~50 Hz.
    """

    def __init__(self, side: str):
        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self.side = side
        self.bone_id = int(BONES[side])
        self._caps = ImuCapabilities(
            hardware_model="Sony mocopi wrist sensor (via skeleton UDP)",
            transport="mocopi_udp",
            has_accel=False,
            has_gyro=False,
            has_orientation=True,
            has_temperature=False,
            nominal_hz=50.0,
            timestamp_source="pc_monotonic_udp_receive_plus_offset",
            notes="Sony mocopi skeleton UDP provides filtered bone orientation only; raw accel/gyro are unavailable.",
        )

    def capabilities(self) -> ImuCapabilities:
        return self._caps

    def sample_from_mocopi(self, timestamp_s: float, bones: dict[int | str, np.ndarray]) -> GripperImuSample | None:
        mat = bones.get(self.bone_id) if self.bone_id in bones else bones.get(str(self.bone_id))
        if mat is None:
            return None
        rot = np.asarray(mat, dtype=float)[:3, :3]
        quat = Rotation.from_matrix(rot).as_quat()
        return GripperImuSample(
            timestamp_s=float(timestamp_s),
            side=self.side,
            accel_mps2=None,
            gyro_rads=None,
            orientation_xyzw=quat,
            temperature_c=None,
            calibration_status="mocopi_app_calibrated",
            device_status="ok",
            source_type="mocopi_orientation",
        ).validate()

    def read_batch(self) -> list[GripperImuSample]:
        # Driven from the shared MocopiReceiver stream rather than opening a duplicate socket
        return []

    def close(self) -> None:
        pass


class SerialImuAdapter:
    """Read line-delimited JSON or CSV 6/9-axis IMU packets from a USB/UART serial device."""

    def __init__(
        self,
        side: str,
        port: str,
        *,
        baudrate: int = 115200,
        nominal_hz: float = 100.0,
        hardware_model: str = "USB/UART 6-Axis IMU",
        timeout_s: float = 0.02,
    ):
        import serial

        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self.side = side
        self.port = str(port)
        self.baudrate = int(baudrate)
        self.ser = serial.Serial(self.port, self.baudrate, timeout=timeout_s)
        self._caps = ImuCapabilities(
            hardware_model=hardware_model,
            transport="serial_uart",
            has_accel=True,
            has_gyro=True,
            has_orientation=True,
            has_temperature=True,
            nominal_hz=float(nominal_hz),
            timestamp_source="pc_monotonic_serial_read",
        )

    def capabilities(self) -> ImuCapabilities:
        return self._caps

    def _parse_line(self, line: str, rx_time: float) -> GripperImuSample | None:
        text = line.strip()
        if not text:
            return None
        if text.startswith("{"):
            data = json.loads(text)
            return GripperImuSample(
                timestamp_s=float(data.get("timestamp_s", rx_time)),
                side=self.side,
                accel_mps2=np.asarray(data["accel_mps2"], dtype=float) if data.get("accel_mps2") is not None else None,
                gyro_rads=np.asarray(data["gyro_rads"], dtype=float) if data.get("gyro_rads") is not None else None,
                orientation_xyzw=(
                    np.asarray(data["orientation_xyzw"], dtype=float)
                    if data.get("orientation_xyzw") is not None
                    else None
                ),
                temperature_c=float(data["temperature_c"]) if data.get("temperature_c") is not None else None,
                calibration_status=str(data.get("calibration_status", "raw")),
                device_status=str(data.get("device_status", "ok")),
                source_type="serial_imu",
            ).validate()
        # CSV fallback: ax,ay,az,gx,gy,gz[,qx,qy,qz,qw[,temp]]
        parts = [float(v) for v in text.split(",")]
        if len(parts) < 6:
            return None
        quat = np.asarray(parts[6:10], dtype=float) if len(parts) >= 10 else None
        temp = float(parts[10]) if len(parts) >= 11 else None
        return GripperImuSample(
            timestamp_s=rx_time,
            side=self.side,
            accel_mps2=np.asarray(parts[:3], dtype=float),
            gyro_rads=np.asarray(parts[3:6], dtype=float),
            orientation_xyzw=quat,
            temperature_c=temp,
            calibration_status="raw",
            device_status="ok",
            source_type="serial_imu",
        ).validate()

    def read_batch(self) -> list[GripperImuSample]:
        samples: list[GripperImuSample] = []
        while getattr(self.ser, "in_waiting", 0) > 0:
            raw = self.ser.readline()
            rx_t = time.monotonic()
            if not raw:
                break
            try:
                parsed = self._parse_line(raw.decode("utf-8", errors="ignore"), rx_t)
                if parsed is not None:
                    samples.append(parsed)
            except (ValueError, KeyError, json.JSONDecodeError):
                continue
        return samples

    def close(self) -> None:
        if getattr(self, "ser", None) is not None and self.ser.is_open:
            self.ser.close()


class UdpImuAdapter:
    """Receive JSON IMU datagrams for one gripper side."""

    def __init__(
        self,
        side: str,
        *,
        host: str = "0.0.0.0",
        port: int = 12361,
        nominal_hz: float = 100.0,
        hardware_model: str = "Network JSON 6-Axis IMU",
    ):
        self.side = side
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, int(port)))
        self.sock.setblocking(False)
        self._caps = ImuCapabilities(
            hardware_model=hardware_model,
            transport="udp_json",
            has_accel=True,
            has_gyro=True,
            has_orientation=True,
            has_temperature=True,
            nominal_hz=float(nominal_hz),
            timestamp_source="pc_monotonic_udp_receive",
        )

    def capabilities(self) -> ImuCapabilities:
        return self._caps

    def read_batch(self) -> list[GripperImuSample]:
        out: list[GripperImuSample] = []
        for _ in range(100):
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            rx_t = time.monotonic()
            try:
                payload = json.loads(data.decode("utf-8"))
                if payload.get("side", self.side) != self.side:
                    continue
                sample = GripperImuSample(
                    timestamp_s=float(payload.get("timestamp_s", rx_t)),
                    side=self.side,
                    accel_mps2=np.asarray(payload["accel_mps2"], dtype=float)
                    if payload.get("accel_mps2") is not None
                    else None,
                    gyro_rads=np.asarray(payload["gyro_rads"], dtype=float)
                    if payload.get("gyro_rads") is not None
                    else None,
                    orientation_xyzw=(
                        np.asarray(payload["orientation_xyzw"], dtype=float)
                        if payload.get("orientation_xyzw") is not None
                        else None
                    ),
                    temperature_c=float(payload["temperature_c"]) if payload.get("temperature_c") is not None else None,
                    calibration_status=str(payload.get("calibration_status", "raw")),
                    device_status=str(payload.get("device_status", "ok")),
                    source_type="udp_imu",
                ).validate()
                out.append(sample)
            except (ValueError, KeyError, json.JSONDecodeError):
                continue
        return out

    def close(self) -> None:
        self.sock.close()


class RecordedImuAdapter:
    """Replay saved imu_<side>.jsonl (or side-filtered imu.jsonl) stream."""

    def __init__(self, path: str | Path, side: str):
        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self.side = side
        rows: list[GripperImuSample] = []
        for line in Path(path).read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            raw = json.loads(line)
            row_side = raw.get("side")
            if row_side is not None and row_side != side:
                continue
            rows.append(GripperImuSample.from_dict({**raw, "side": side}))
        self.rows = rows
        stamps = np.array([r.timestamp_s for r in self.rows], dtype=float)
        hz = float((len(stamps) - 1) / max(stamps[-1] - stamps[0], 1e-6)) if len(stamps) > 1 else 0.0
        has_a = any(r.accel_mps2 is not None for r in self.rows)
        has_g = any(r.gyro_rads is not None for r in self.rows)
        has_q = any(r.orientation_xyzw is not None for r in self.rows)
        self._caps = ImuCapabilities(
            hardware_model="Recorded IMU stream",
            transport="recorded_file",
            has_accel=has_a,
            has_gyro=has_g,
            has_orientation=has_q,
            has_temperature=any(r.temperature_c is not None for r in self.rows),
            nominal_hz=hz,
            timestamp_source="recorded_session_timestamp_s",
        )
        self._cursor = 0

    def capabilities(self) -> ImuCapabilities:
        return self._caps

    def read_batch(self) -> list[GripperImuSample]:
        if self._cursor >= len(self.rows):
            return []
        batch = self.rows[self._cursor :]
        self._cursor = len(self.rows)
        return batch

    def close(self) -> None:
        pass


class FakeImuSource:
    """Deterministic synthetic 6-axis IMU source (explicitly marked fake) for offline testing."""

    def __init__(
        self,
        side: str,
        *,
        hz: float = 120.0,
        gyro_bias_rads: tuple[float, float, float] = (0.01, -0.008, 0.005),
        accel_bias_mps2: tuple[float, float, float] = (0.04, -0.03, 0.05),
    ):
        self.side = side
        self.hz = float(hz)
        self.period = 1.0 / self.hz
        self.gyro_bias = np.asarray(gyro_bias_rads, dtype=float)
        self.accel_bias = np.asarray(accel_bias_mps2, dtype=float)
        self.start = time.monotonic()
        self.next_t = self.start
        self._caps = ImuCapabilities(
            hardware_model="Synthetic Fake 6-Axis IMU",
            transport="fake",
            has_accel=True,
            has_gyro=True,
            has_orientation=True,
            has_temperature=True,
            nominal_hz=self.hz,
            timestamp_source="synthetic_monotonic",
            notes="Synthetic IMU for unit and integration testing only.",
        )

    def capabilities(self) -> ImuCapabilities:
        return self._caps

    def read_batch(self) -> list[GripperImuSample]:
        now = time.monotonic()
        if now < self.next_t:
            return []
        t = now - self.start
        self.next_t = now + self.period
        phase = 0.0 if self.side == "left" else 1.1
        rot = Rotation.from_euler("xyz", [8.0 * np.sin(1.2 * t + phase), 12.0 * np.cos(0.9 * t), 15.0 * np.sin(0.7 * t)], degrees=True)
        # Body-frame gravity [0,0,+9.80665] when level (accelerometer measures specific force f = R^T (a - g))
        g_world = np.array([0.0, 0.0, -9.80665], dtype=float)
        accel_imu = rot.as_matrix().T @ (-g_world) + self.accel_bias
        gyro_imu = np.array([0.1 * np.cos(1.2 * t + phase), -0.12 * np.sin(0.9 * t), 0.14 * np.cos(0.7 * t)]) + self.gyro_bias
        return [
            GripperImuSample(
                timestamp_s=now,
                side=self.side,
                accel_mps2=accel_imu,
                gyro_rads=gyro_imu,
                orientation_xyzw=rot.as_quat(),
                temperature_c=28.5,
                calibration_status="fake_uncalibrated",
                device_status="ok",
                source_type="fake",
            )
        ]

    def close(self) -> None:
        pass


def probe_imu_status(imu_cfg: dict[str, Any] | None = None, *, mocopi_active: bool = False) -> dict[str, ImuProbeResult]:
    """Probe configured IMU hardware without fabricating unavailable devices."""
    cfg = imu_cfg or {}
    results: dict[str, ImuProbeResult] = {}
    for side in ("left", "right"):
        scfg = cfg.get(side, {})
        kind = str(scfg.get("adapter", "none"))
        if kind == "serial" and scfg.get("port"):
            port = Path(str(scfg["port"]))
            if port.exists():
                adapter = None
                try:
                    adapter = SerialImuAdapter(side, str(port), baudrate=int(scfg.get("baudrate", 115200)))
                    batch = adapter.read_batch()
                    results[side] = ImuProbeResult(
                        side=side,
                        connected=True,
                        adapter_type="serial",
                        capabilities=adapter.capabilities(),
                        port_or_endpoint=str(port),
                        sample_preview=batch[-1].to_dict() if batch else {},
                    )
                except Exception as exc:
                    results[side] = ImuProbeResult(
                        side=side,
                        connected=False,
                        adapter_type="serial",
                        port_or_endpoint=str(port),
                        error=str(exc),
                    )
                finally:
                    if adapter is not None:
                        adapter.close()
                continue
        if kind == "mocopi_orientation" or (kind == "none" and mocopi_active):
            adapter = MocopiOrientationImuAdapter(side)
            results[side] = ImuProbeResult(
                side=side,
                connected=mocopi_active,
                adapter_type="mocopi_orientation",
                capabilities=adapter.capabilities(),
                port_or_endpoint="udp://0.0.0.0:12351",
                error=None if mocopi_active else "Mocopi stream not active; orientation-only IMU idle",
            )
            continue
        results[side] = ImuProbeResult(
            side=side,
            connected=False,
            adapter_type=kind,
            capabilities=None,
            port_or_endpoint=str(scfg.get("port", "")),
            error="No dedicated raw Gripper IMU configured or connected. Use AprilTag-only, mocopi, or connect a configured IMU.",
        )
    return results
