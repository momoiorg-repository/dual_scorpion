"""Keep input devices open for a whole session and isolate preview from raw acquisition."""

import time
from collections import defaultdict, deque
from contextlib import ExitStack
from pathlib import Path
from threading import Event, Lock, Thread

import numpy as np
import yaml

from ..camera import UvcCamera, recording_camera_specs
from ..full_mujoco import SUFFIX, FullMujocoSimulation
from ..obstacles import load_obstacles
from ..receiver import MocopiReceiver
from ..runtime import TrackingGate
from . import gripper_bundle as bundle
from .camera_probe import preview_jpeg
from .capture import CaptureRejectedError, FakeCamera, FakeMocopi, capture_session
from .contact_ik import contact_details, set_angles
from .gripper_calibration import (
    BONES,
    CHEST_BONE,
    MIN_PIVOT_INLIER_FRACTION,
    MIN_SECOND_AXIS_DEG,
    MOCOPI_MIN_SECOND_AXIS_DEG,
    MOCOPI_PIVOT_CONTACT_M,
    MOCOPI_PIVOT_HUBER_M,
    MOCOPI_PIVOT_RIDGE,
    TABLE_PIVOT_CONTACT_M,
    live_pivot_metrics,
    map_gripper,
)
from .gripper_capture import open_gripper_sources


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
        self.tracking = None
        self.capture_stop = None

    def start_capture(self, stop):
        self.capture_stop = stop
        if self.owner.calibration or self.owner.settings.raw_only:
            self.tracking = TrackingGate(self.owner.config["tracking"])

    def end_capture(self):
        self.tracking = self.capture_stop = None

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
                    raise ValueError(
                        f"Mocopi stream epoch changed (epoch {previous.stream_epoch} → {sample.stream_epoch}, "
                        f"frame {previous.frame_id} → {sample.frame_id}). Renew the World reference."
                    )
                if previous.frame_id >= 0:
                    self.sequence_dropped += max(0, sample.frame_id - previous.frame_id - 1)
            self.last = sample
            if self.tracking is not None and not self.capture_stop.is_set():
                tracked = self.tracking.accept((sample, None), time.monotonic())
                # The operator can finish while the pose is being checked.
                if tracked is None and not self.capture_stop.is_set():
                    reason = f"Mocopi tracking interrupted: {self.tracking.reason}"
                    if self.owner.settings.raw_only:
                        raise ValueError(reason)
                    raise CaptureRejectedError(reason)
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
        self.pivot_bone = int(BONES[settings.side]) if settings.raw_only and settings.side in BONES else None
        self.chest_bone = int(CHEST_BONE)
        self.pivot_started = None
        self.pivot_recording = False
        self.pivot_samples = deque(maxlen=512)
        self.neutral_anchor_epoch = 0
        self._preview_anchor_epoch = -1
        self._preview_neutral_anchor = None

    def _resource(self, source):
        self.close_stack.callback(source.close)
        return source

    def __enter__(self):
        try:
            config, s = self.config, self.settings
            path = Path(s.accessories).resolve() if s.accessories else None
            options = yaml.safe_load(path.read_text()) if path else {}
            wrists = options.get("wrist_cameras", config.get("wrist_cameras", {}))
            cameras = recording_camera_specs(config["camera"], wrists, fake=s.fake)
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
                grippers = open_gripper_sources(
                    options["grippers"],
                    path,
                    self.close_stack,
                    sides=(s.side,) if s.side else tuple(SUFFIX),
                    calibration=self.calibration,
                )
                for key, (source, period, metadata) in grippers.items():
                    self.accessories[key] = (_Read(self, key, source), period, metadata)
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
            if name == "mocopi" and self.pivot_recording:
                elapsed = stamp - self.pivot_started
                wrist = data.bones.get(self.pivot_bone)
                chest = data.bones.get(self.chest_bone)
                if (
                    wrist is not None
                    and 0 <= elapsed <= self.settings.episode_time_s
                    and (not self.pivot_samples or elapsed - self.pivot_samples[-1][0] >= 0.05)
                ):
                    self.pivot_samples.append((elapsed, wrist, chest))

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
                            self.calibration["sides"][side]["gripper"],
                            data["count"],
                            invert=self.accessories[name][2]["invert"],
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

    def reference_sample(self, now, earliest):
        with self.lock:
            stamp, sample = self.latest.get("mocopi", (None, None))
        if stamp is None or stamp < earliest or abs(now - stamp) > self.config["tracking"]["max_pair_dt_s"]:
            raise ValueError("Mocopi pose is stale. Hold the reference point and mark again.")
        return stamp, {str(key): value for key, value in sample.bones.items()}

    def capture(self, raw, stop, started):
        # Drain packets received during validation and reset the pose baseline for this take.
        self.receiver.poll()
        self.receiver.start_capture(stop)
        s = self.settings

        def capture_started(origin, start):
            with self.lock:
                self.neutral_anchor_epoch += 1
                if self.pivot_bone is not None:
                    self.pivot_started = start
                    self.pivot_samples.clear()
                    self.pivot_recording = True
            started(origin, start)

        try:
            return capture_session(
                self.capture_config,
                raw,
                s.episode_time_s + (s.reference_time_s if s.reference_points else 0) + s.task_start_buffer_s,
                s.task,
                fake=s.fake,
                receiver=self.receiver,
                camera=self.cameras[self.primary_role],
                camera_role=self.primary_role,
                reference_id=s.reference_id,
                manual_stop=stop,
                keep_devices=True,
                accessory_sources=self.accessories or None,
                on_started=capture_started,
            )
        finally:
            self.receiver.end_capture()
            with self.lock:
                self.pivot_recording = False

    def _run_preview(self):
        sim = None
        error = None
        mappings = None
        pivot_start = None
        pivot_history = deque(maxlen=96)
        if not self.settings.raw_only and self.settings.preview:
            try:
                obstacles = self.config.get("recording_obstacles")
                if isinstance(obstacles, (str, Path)):
                    obstacles = load_obstacles(obstacles)
                sim = FullMujocoSimulation(
                    {
                        **self.config["robot"],
                        "fixed_gripper_tcp": True,
                        "start_pose": "neutral",
                        "ik_mode": "hand-6dof",
                        "max_joint_step_deg": 12.0,
                    },
                    gui=False,
                    obstacles=obstacles,
                )
            except Exception as exc:
                error = str(exc)
        try:
            while not self.stop.wait(0.15):
                with self.lock:
                    latest = dict(self.latest)
                    if pivot_start != self.pivot_started:
                        pivot_start = self.pivot_started
                        pivot_history.clear()
                    pivot_samples = ()
                    if len(self.pivot_samples) >= 3 and (
                        not pivot_history
                        or self.pivot_samples[-1][0] - pivot_history[-1]["elapsed_s"] >= 0.30
                    ):
                        pivot_samples = tuple(self.pivot_samples)
                preview = {"images": {}, "error": error, "updated_at": time.time()}
                if pivot_start is not None:
                    mocopi_pivot = self.settings.pivot_mode == "mocopi"
                    target_axis = MOCOPI_MIN_SECOND_AXIS_DEG if mocopi_pivot else MIN_SECOND_AXIS_DEG
                    contact_m = MOCOPI_PIVOT_CONTACT_M if mocopi_pivot else TABLE_PIVOT_CONTACT_M
                    if pivot_samples:
                        try:
                            poses = np.stack([pose for _, pose, _ in pivot_samples])
                            if mocopi_pivot:
                                spine = (
                                    np.stack([chest[:3, 3] for _, _, chest in pivot_samples])
                                    if all(chest is not None for _, _, chest in pivot_samples)
                                    else None
                                )
                                metrics = live_pivot_metrics(
                                    poses,
                                    spine=spine,
                                    inlier_m=contact_m,
                                    ridge=MOCOPI_PIVOT_RIDGE,
                                    huber_m=MOCOPI_PIVOT_HUBER_M,
                                )
                            else:
                                metrics = live_pivot_metrics(poses)
                        except (ValueError, np.linalg.LinAlgError) as exc:
                            preview["error"] = f"Pivot preview unavailable: {exc}"
                        else:
                            pivot_history.append({"elapsed_s": round(pivot_samples[-1][0], 3), **metrics})
                    preview["pivot"] = {
                        "second_axis_deg_target": target_axis,
                        "inlier_percent_target": MIN_PIVOT_INLIER_FRACTION * 100,
                        "contact_threshold_mm": contact_m * 1000,
                        "pivot_mode": self.settings.pivot_mode,
                        "points": list(pivot_history),
                    }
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
        with self.lock:
            anchor_epoch = self.neutral_anchor_epoch
        if anchor_epoch != self._preview_anchor_epoch:
            self._preview_anchor_epoch = anchor_epoch
            self._preview_neutral_anchor = None
            if (self.calibration.get("registration") or {}).get("mode") == "neutral_pose":
                for arm in sim.arms.values():
                    arm.last_valid_target = np.zeros(8, dtype=float)
        if self._preview_neutral_anchor is None:
            self._preview_neutral_anchor = bundle.neutral_anchor(self.calibration, bones)
        targets = bundle.absolute_targets(bones, self.calibration, anchor=self._preview_neutral_anchor)
        settings = self.settings
        active = (settings.side,) if settings.side else tuple(SUFFIX)
        commands = {}
        for side in SUFFIX:
            if side not in active:
                commands[side] = settings.park
                continue
            name = f"gripper_{side}"
            shaft = latest[name][1]["count"]
            _, gripper = map_gripper(
                self.calibration["sides"][side]["gripper"], shaft, invert=self.accessories[name][2]["invert"]
            )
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
