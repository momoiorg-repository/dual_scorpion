"""Keep input devices open for a whole session and isolate preview from raw acquisition."""

import time
from collections import defaultdict, deque
from contextlib import ExitStack
from pathlib import Path
from threading import Event, Lock, Thread

import numpy as np
import yaml

from lerobot.cameras.v4l2 import resolve_camera_set

from ..camera import UvcCamera
from ..full_mujoco import SUFFIX, FullMujocoSimulation
from ..receiver import MocopiReceiver
from ..runtime import TrackingGate
from . import gripper_bundle as bundle
from .camera_probe import preview_jpeg
from .capture import FakeCamera, FakeMocopi, capture_session
from .contact_ik import contact_details, set_angles
from .gripper_calibration import map_gripper
from .gripper_capture import GripperEncoder


class _Read:
    def __init__(self, owner, name, device):
        self.owner, self.name, self.device = owner, name, device

    def __getattr__(self, name):
        return getattr(self.device, name)

    def report_writer_stats(self, stats):
        with self.owner.lock:
            self.owner.writer_metrics[self.name] = stats

    def read(self):
        stamp, data = self.device.read()
        self.owner.observe(self.name, stamp, data)
        return stamp, data


class _Receive:
    def __init__(self, owner, device):
        self.owner, self.device = owner, device
        self.last = None
        self.started = time.monotonic()
        self.sequence_dropped = 0
        self.tracking = (
            TrackingGate(owner.config["tracking"]) if getattr(owner, "calibration", None) else None
        )

    @property
    def bad_packets(self):
        return getattr(self.device, "bad_packets", 0)

    def poll(self):
        rows = self.device.poll()
        for sample in rows:
            if not sample.valid:
                continue
            if self.last is not None:
                previous = self.last
                if sample.stream_epoch != previous.stream_epoch or (
                    sample.frame_id >= 0 and previous.frame_id >= sample.frame_id
                ):
                    raise ValueError("Mocopi stream epoch changed. Renew the World reference.")
                if previous.frame_id >= 0:
                    self.sequence_dropped += max(0, sample.frame_id - previous.frame_id - 1)
            if self.tracking is not None and self.tracking.accept((sample, None), time.monotonic()) is None:
                raise ValueError(f"Mocopi tracking interrupted: {self.tracking.reason}")
            self.last = sample
            self.owner.observe("mocopi", sample.timestamp, sample)
        if not rows and time.monotonic() - (self.last.timestamp if self.last else self.started) > (
            0.6 if self.last else 15
        ):
            raise RuntimeError("Mocopi tracking stopped")
        return rows


class RecordingSources:
    def __init__(self, config, settings, calibration, publish):
        self.config, self.settings = config, settings
        self.calibration, self.publish = calibration, publish
        self.close_stack = ExitStack()
        self.stop = Event()
        self.lock = Lock()
        self.latest = {}
        self.samples = defaultdict(lambda: deque(maxlen=120))
        self.accessories = {}
        self.cameras = {}
        self.writer_metrics = {}
        self.last_idle = 0.0
        self.preview = None

    def _resource(self, source):
        self.close_stack.callback(source.close)
        return source

    def __enter__(self):
        try:
            config, s = self.config, self.settings
            path = Path(s.accessories).resolve() if s.accessories else None
            options = yaml.safe_load(path.read_text()) if path else {}
            wrists = options.get("wrist_cameras", config.get("wrist_cameras", {}))
            if not set(wrists) <= set(SUFFIX):
                raise ValueError("Wrist camera side must be left or right")
            cameras = resolve_camera_set(
                {"head": config["camera"], **{f"wrist_{side}": spec for side, spec in wrists.items()}},
                fake=s.fake,
            )
            self.primary_role = next(iter(cameras))
            self.capture_config = {**config, "camera": cameras[self.primary_role]}
            for key, spec in cameras.items():
                source = self._resource(FakeCamera(spec) if s.fake else UvcCamera(spec))
                self.cameras[key] = _Read(self, key, source)
                if key != self.primary_role:
                    self.accessories[key] = (self.cameras[key], 0, dict(source.metadata))
            mc = config["mocopi"]
            device = (
                FakeMocopi(s.fps * 2)
                if s.fake
                else MocopiReceiver(mc["host"], mc["port"], mc["source_ip"], mc["timestamp_offset_s"])
            )
            self.receiver = _Receive(self, self._resource(device))
            if s.mode == "human-gripper":
                if s.fake:
                    raise ValueError(
                        "HumanGripper Fake capture uses injected calibrated sources in the offline tests"
                    )
                active = (s.side,) if s.side else ("left", "right")
                ports = [Path(options["grippers"][side]["port"]).resolve() for side in active]
                if len(set(ports)) != len(ports):
                    raise ValueError("Gripper controller ports must be distinct")
                for side in active:
                    spec = options["grippers"][side]
                    profile = self.calibration["sides"][side]
                    if any(spec[key] != profile[key] for key in ("sensor_id", "mount_id")):
                        raise ValueError(f"{side} sensor or mount differs from the calibration")
                    source = self._resource(
                        GripperEncoder(side, spec, (path.parent / spec["motor_calibration"]).resolve())
                    )
                    if source.calibration_sha256 != profile["gripper"]["human_calibration_sha256"]:
                        raise ValueError(f"{side} encoder calibration does not match")
                    key = f"gripper_{side}"
                    self.accessories[key] = (
                        _Read(self, key, source),
                        1 / 60,
                        {
                            **{k: spec[k] for k in ("sensor_id", "mount_id")},
                            "calibration_sha256": source.calibration_sha256,
                            "timestamp": "pc_monotonic_read_midpoint",
                        },
                    )
            self.preview = Thread(target=self._run_preview, name="recording-preview", daemon=True)
            self.preview.start()
            return self
        except BaseException:
            self.close_stack.close()
            raise

    def __exit__(self, *_exc):
        self.stop.set()
        if self.preview:
            self.preview.join(timeout=4)
        self.close_stack.close()

    def observe(self, name, stamp, data):
        with self.lock:
            self.latest[name] = (stamp, data)
            self.samples[name].append(stamp)

    def stats(self):
        with self.lock:
            now = time.monotonic()
            result = {
                name: {
                    "hz": (len(stamps) - 1) / (stamps[-1] - stamps[0])
                    if len(stamps) > 1 and stamps[-1] > stamps[0]
                    else 0,
                    "age_s": max(0, now - stamps[-1]),
                }
                for name, stamps in self.samples.items()
            }
            sample = self.latest.get("mocopi")
            if sample:
                result["mocopi"].update(
                    bones=[int(k) for k in sample[1].bones],
                    gaps=self.receiver.sequence_dropped,
                    invalid=self.receiver.bad_packets,
                    epoch=sample[1].stream_epoch,
                )
            for name, camera in self.cameras.items():
                result.setdefault(name, {"hz": 0, "age_s": 0})
                result[name].update(
                    camera.metadata, **camera.last_metrics, writer=self.writer_metrics.get(name)
                )
            for name, (_, data) in self.latest.items():
                if name.startswith("gripper_"):
                    result[name].update(data)
                    side = name.removeprefix("gripper_")
                    try:
                        physical, angle = map_gripper(
                            self.calibration["sides"][side]["gripper"], data["count"]
                        )
                    except ValueError as exc:
                        result[name]["error"] = str(exc)
                    else:
                        result[name].update(physical_deg=physical, joint_deg=angle)
            return result

    def idle(self):
        self.receiver.poll()
        if time.monotonic() - self.last_idle >= 0.15:
            self.last_idle = time.monotonic()
            self.cameras[self.primary_role].read()
            for read, _, _ in self.accessories.values():
                read.read()

    def capture(self, raw, stop, started):
        self.receiver.poll()
        s = self.settings
        return capture_session(
            self.capture_config,
            raw,
            s.episode_time_s + (s.reference_time_s if s.reference_points else 0),
            s.task,
            fake=s.fake,
            receiver=self.receiver,
            camera=self.cameras[self.primary_role],
            camera_role=self.primary_role,
            reference_id=s.reference_id,
            manual_stop=stop,
            keep_devices=True,
            accessory_sources=self.accessories or None,
            on_started=started,
        )

    def _run_preview(self):

        sim = None
        error = None
        mappings = None
        if not self.settings.raw_only and self.settings.preview:
            try:
                sim = FullMujocoSimulation(
                    {
                        **self.config["robot"],
                        "fixed_gripper_tcp": True,
                        "start_pose": "neutral",
                        "ik_mode": "hand-6dof",
                        "max_joint_step_deg": 12.0,
                    },
                    gui=False,
                )
            except Exception as exc:
                error = str(exc)
        try:
            while not self.stop.wait(0.15):
                with self.lock:
                    latest = dict(self.latest)
                preview = {"images": {}, "error": error, "updated_at": time.time()}
                for name, (_, data) in latest.items():
                    if name not in ("head", "wrist_left", "wrist_right"):
                        continue
                    preview["images"][name] = preview_jpeg(data)
                if sim and "mocopi" in latest:
                    try:
                        if self.calibration:
                            preview.update(self._preview_joints(sim, latest))
                        else:
                            from ..__main__ import anchors
                            from ..geometry import world_hands

                            sample = latest["mocopi"][1]
                            head = sample.bones[10]
                            hands = world_hands(head, sample)
                            if mappings is None:
                                mappings = anchors(self.config, sim, hands, head, sample)
                            sim.update({side: mappings[side].target(hands[side]) for side in SUFFIX})
                            preview.update(
                                {
                                    "joints": {
                                        f"joint{i}_{SUFFIX[side]}": float(np.deg2rad(angle))
                                        for side, arm in sim.arms.items()
                                        for i, angle in enumerate(arm.last_valid_target)
                                    },
                                    "contacts": contact_details(sim),
                                    "ik_mode": "Relative Mocopi preview",
                                }
                            )
                    except (KeyError, ValueError, RuntimeError) as exc:
                        preview["error"] = str(exc)
                self.publish(preview)
        finally:
            if sim:
                sim.close()

    def _preview_joints(self, sim, latest):
        sample = latest["mocopi"][1]
        bones = {str(key): value for key, value in sample.bones.items()}
        targets = bundle.absolute_targets(bones, self.calibration)
        settings = self.settings
        active = (settings.side,) if settings.side else tuple(SUFFIX)
        commands = {}
        for side in SUFFIX:
            if side not in active:
                commands[side] = settings.park
                continue
            shaft = latest[f"gripper_{side}"][1]["count"]
            _, gripper = map_gripper(self.calibration["sides"][side]["gripper"], shaft)
            arm = sim.arms[side]
            target = targets[side]
            from scipy.spatial.transform import Rotation

            q = arm.solver.solve(
                target[:3, 3], Rotation.from_matrix(target[:3, :3]).as_quat(), arm.last_valid_target
            )
            arm.last_valid_target = np.r_[q, 0.0]
            commands[side] = np.r_[q, gripper]
        set_angles(sim, commands)
        details = {}
        for side in active:
            site = sim.data.site(f"{side}/tcp_site")
            target = targets[side]
            details[side] = {
                "target_m": target[:3, 3].tolist(),
                "tcp_m": site.xpos.tolist(),
                "position_error_m": float(np.linalg.norm(target[:3, 3] - site.xpos)),
                "orientation_error_deg": float(
                    np.rad2deg(Rotation.from_matrix(target[:3, :3].T @ site.xmat.reshape(3, 3)).magnitude())
                ),
                "wrist_m": bones["14" if side == "left" else "18"][:3, 3].tolist(),
            }
        return {
            "joints": {
                f"joint{i}_{SUFFIX[side]}": float(np.deg2rad(angle))
                for side in SUFFIX
                for i, angle in enumerate(commands[side])
            },
            "tcp": details,
            "contacts": contact_details(sim),
            "ik_mode": "hand-6dof live preview",
        }
