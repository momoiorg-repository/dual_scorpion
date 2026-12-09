"""Shared, durable episode management for the CLI and LeLab."""

import json
import math
import os
import shutil
import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import UTC, datetime
from pathlib import Path

import numpy as np

from ..obstacles import load_obstacles
from . import episode_batch, gripper_bundle as bundle, gripper_pipeline as pipeline, simulation_recording
from .capture import CaptureRejectedError, set_usable_end
from .convert import convert_sessions
from .gripper_quality import sync_failure_message, sync_report
from .session import Session, aligned_segments, camera_grid_start, common_stream_end


@dataclass
class RecordingSettings:
    mode: str
    repo_id: str
    task: str
    reference_id: str
    num_episodes: int = 10
    episode_time_s: float = 30
    trim_end_s: float = 0
    reset_time_s: float = 10
    countdown_s: float = 3
    fps: int = 30
    calibration: str | None = None
    accessories: str | None = None
    side: str | None = None
    park: list[float] | None = None
    obstacles: str | None = None
    ik_mode: str = "trajectory-opt"
    conversion: str = "batch"
    reference_points: list[dict] = field(default_factory=list)
    reference_time_s: float = 40
    preview: bool = True
    raw_only: bool = False
    pivot_mode: str = "strict"
    fake: bool = False
    resume_dataset: bool = False
    cube_scene: str | None = None

    @property
    def task_start_buffer_s(self):
        return min(0.1, self.episode_time_s / 4) if self.reference_points else 0

    def __post_init__(self):
        if self.mode not in ("mocopi", "human-gripper", "mujoco") or self.conversion not in (
            "defer",
            "batch",
            "episode",
        ):
            raise ValueError("Unsupported recording or conversion mode")
        if self.pivot_mode not in ("strict", "mocopi"):
            raise ValueError("Unsupported pivot mode")
        if self.ik_mode not in pipeline.SUPPORTED_IK_MODES:
            raise ValueError("Unsupported IK mode")
        if not self.task.strip() or not self.reference_id.strip():
            raise ValueError("Task and World reference ID are required")
        import re

        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*/[A-Za-z0-9][A-Za-z0-9_.-]*", self.repo_id):
            raise ValueError("Use a namespace/dataset Repo ID")
        if type(self.num_episodes) is not int or not 1 <= self.num_episodes <= 1000:
            raise ValueError("Choose 1–1000 episodes")
        if type(self.fps) is not int or not 1 <= self.fps <= 60:
            raise ValueError("Choose 1–60 fps")
        limits = [self.episode_time_s, self.reset_time_s, self.countdown_s, self.reference_time_s]
        if (
            not all(math.isfinite(x) for x in limits)
            or not 0.1 <= limits[0] <= 3600
            or not all(0 <= x <= 600 for x in limits[1:])
        ):
            raise ValueError("Invalid episode/countdown/reset/reference durations")
        if not math.isfinite(self.trim_end_s) or not 0 <= self.trim_end_s < self.episode_time_s:
            raise ValueError("End trim must be nonnegative and shorter than episode time")
        if self.reference_points and self.reference_time_s == 0:
            raise ValueError("Reference marks need a positive time limit")
        if self.trim_end_s and (self.raw_only or self.mode == "mujoco"):
            raise ValueError("End trim is available for Mocopi and HumanGripper task recordings")
        if self.raw_only and self.mode != "mocopi":
            raise ValueError("Calibration takes use Mocopi with the same World and tracking settings")
        if self.mode == "mocopi" and self.resume_dataset:
            raise ValueError("Mocopi pose sessions can resume capture and export to a new dataset")
        if self.cube_scene and (self.mode != "human-gripper" or not self.side or not self.obstacles):
            raise ValueError(
                "Cube setup requires a single active HumanGripper arm and a static workcell YAML"
            )
        if self.mode == "human-gripper":
            if not self.calibration or (not self.accessories and not self.fake):
                raise ValueError("Select the HumanGripper calibration and device settings")
            if self.side not in (None, "left", "right"):
                raise ValueError("Select left, right or dual arm")
            if self.side and (
                np.shape(self.park) != (8,)
                or not np.isfinite(self.park).all()
                or np.max(np.abs(self.park)) > 180
            ):
                raise ValueError("A single-arm episode requires eight idle-arm CAD angles")
            if not self.fake or self.reference_points:
                allow_empty_neutral = False
                if not self.reference_points and self.calibration and Path(self.calibration).is_file():
                    try:
                        cal_doc = json.loads(Path(self.calibration).read_text(encoding="utf-8"))
                        allow_empty_neutral = (
                            cal_doc.get("registration", {}).get("mode") == "neutral_pose"
                        )
                    except (OSError, ValueError):
                        allow_empty_neutral = False
                if not allow_empty_neutral:
                    marks = np.asarray([p["robot_point_m"] for p in self.reference_points], dtype=float)
                    if (
                        marks.ndim != 2
                        or marks.shape[0] < 3
                        or marks.shape[1] != 3
                        or not np.isfinite(marks).all()
                    ):
                        raise ValueError("Enter three measured robot-base marks")
                    if np.linalg.matrix_rank(marks - marks.mean(axis=0), tol=1e-4) < 2:
                        raise ValueError("Reference marks must be noncollinear")
                    if any(
                        p["side"] not in (("left", "right") if self.side is None else (self.side,))
                        for p in self.reference_points
                    ):
                        raise ValueError("Reference marks must use an active arm")


class EpisodeRecorder:
    """One capture worker. A browser disconnect never controls its lifetime."""

    def __init__(self, config, settings, directory, dataset_root, *, source_factory=None):
        from .recording_sources import RecordingSources

        self.config, self.settings = config, settings
        self.directory, self.dataset_root = Path(directory).resolve(), Path(dataset_root).resolve()
        self.index = self.directory / "recording.json"
        self.source_factory = source_factory or (
            simulation_recording.SimulationSources if settings.mode == "mujoco" else RecordingSources
        )
        self.lock = threading.RLock()
        self.worker = None
        self.sources = None
        self.capture_stop = threading.Event()
        self.wake = threading.Event()
        self.command = None
        self.phase_clock = time.monotonic()
        self.phase_limit = None
        self.capture_origin = None
        self.task_start = None
        self.task_end_s = None
        self.reference_deadline = None
        self.mark_rows = []
        self.preview_state = {}
        self.calibration = None
        if settings.mode == "human-gripper":
            self.calibration = bundle.load_calibration(settings.calibration, config)
            active = (settings.side,) if settings.side else ("left", "right")
            if any(side not in self.calibration["sides"] for side in active):
                raise ValueError("The selected calibration is missing an active arm")
            if not self.calibration.get("model_provenance"):
                raise ValueError("A validated With Camera calibration is required")
            if self.calibration["world"]["reference_id"] != settings.reference_id:
                raise ValueError("World reference differs from the selected calibration")
            if self.calibration["world"]["source"] != "mocopi":
                raise ValueError("This recorder uses the Mocopi World; SLAM remains available in capture")
            if self.calibration["world"]["tracking_mode"] != config["mocopi"]["tracking_mode"]:
                raise ValueError("The recording tracking mode differs from the calibration")
            if self.calibration["evidence"] != ("fake" if settings.fake else "real"):
                raise ValueError("Calibration evidence differs from the recording source")
        self.calibration_id = self.calibration["calibration_id"] if self.calibration else None
        # Body-anchored recordings can interpolate brief Mocopi UDP gaps independently of cameras/encoders.
        registration = self.calibration.get("registration", {}) if self.calibration else {}
        self.mocopi_gap_s = 0.15 if registration.get("mode") == "neutral_pose" else None
        if self.index.exists():
            self.doc = json.loads(self.index.read_text())
            if (
                {
                    "raw_only": False,
                    "trim_end_s": 0,
                    "cube_scene": None,
                    "pivot_mode": "strict",
                    **self.doc["settings"],
                }
                != asdict(settings)
                or self.doc["dataset_root"] != str(self.dataset_root)
                or self.doc.get("calibration_id") != self.calibration_id
                or self.doc.get("model") != config.get("recording_model_provenance")
            ):
                raise ValueError("Resume requires the original recording settings and calibration")
            if self.doc["phase"] not in ("idle", "stopped", "failed", "completed"):
                for row in self.doc["episodes"]:
                    if row["status"] in ("recording", "validating", "saving"):
                        row.update(status="failed", reason="Interrupted before the episode was committed")
                self.doc["phase"] = "stopped"
                self._save()
        else:
            workcell = None
            if settings.mode == "human-gripper":
                from .cube_trial import load_scene

                obstacles = load_obstacles(settings.obstacles) if settings.obstacles else []
                scene = (
                    load_scene((settings.side,), obstacles, settings.cube_scene)
                    if settings.cube_scene
                    else None
                )
                workcell = {"obstacles": obstacles, "cube_scene": scene}
            self.directory.mkdir(parents=True, exist_ok=True)
            self.doc = {
                "settings": asdict(settings),
                "dataset_root": str(self.dataset_root),
                "phase": "idle",
                "episodes": [],
                "calibration_id": self.calibration_id,
                "model": config.get("recording_model_provenance"),
                "error": None,
                "dataset": None,
                "workcell": workcell,
            }
            self._save()
        workcell = self.doc.get("workcell")
        self.obstacles = settings.obstacles if workcell is None else workcell["obstacles"]
        self.cube_scene = None if workcell is None else workcell["cube_scene"]

    def _save(self):
        temporary = self.index.with_suffix(".tmp")
        with temporary.open("w") as output:
            json.dump(self.doc, output, ensure_ascii=False, allow_nan=False)
            output.flush()
            os.fsync(output.fileno())
        temporary.replace(self.index)
        descriptor = os.open(self.directory, os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)

    def _phase(self, phase, limit=None):
        with self.lock:
            self.doc["phase"] = phase
            self.phase_clock = time.monotonic()
            self.phase_limit = limit
            self._save()

    def status(self):
        with self.lock:
            rows = self.doc["episodes"]
            counts = {
                k: sum(row["status"] == k for row in rows)
                for k in ("accepted", "converted", "rejected", "failed")
            }
            saved = counts["accepted"] + counts["converted"]
            started = self.phase_clock
            limit = self.phase_limit
            if self.doc["phase"] == "recording" and self.task_start is not None:
                started, limit = self.capture_origin + self.task_start, self.settings.episode_time_s
            elapsed = max(0, time.monotonic() - started)
            return {
                "current_phase": self.doc["phase"],
                "recording_active": bool(self.worker and self.worker.is_alive()),
                "current_episode": min(saved + 1, self.settings.num_episodes),
                "total_episodes": self.settings.num_episodes,
                "saved_episodes": saved,
                "attempted_episodes": len(rows),
                **counts,
                "accepted_episodes": saved,
                "converted_episodes": counts["converted"],
                "rejected_episodes": counts["rejected"],
                "failed_episodes": counts["failed"],
                "phase_elapsed_seconds": elapsed,
                "phase_time_limit_s": limit,
                "remaining_s": None if limit is None else max(0, limit - elapsed),
                "reference_index": len(self.mark_rows),
                "reference_required": len(self.settings.reference_points),
                "cube_setup": (
                    {key: self.cube_scene[key] for key in ("table_name", "table_top_m")}
                    if self.cube_scene
                    else None
                ),
                "settings": self.doc["settings"],
                "error": self.doc["error"],
                "dataset": self.doc["dataset"],
                "episodes": [{**row, "can_retry_ik": self._can_retry_ik(row)} for row in rows],
                "disk_free_bytes": shutil.disk_usage(self.directory).free,
                "preview": self.preview_state,
                "device_status": self.sources.stats() if self.sources else {},
                "model": self.doc.get("model"),
                "calibration_id": self.calibration_id,
            }

    def _can_retry_ik(self, row):
        return bool(
            self.calibration
            and row["status"] == "rejected"
            and (row.get("quality") or {}).get("passes")
            and row.get("reference")
            and (row.get("metrics") or {}).get("blocking_frames")
        )

    def start(self, *, export_only=False, retry_ik=False):
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError("Recording is already active")
            if export_only and (
                self.settings.raw_only
                or not any(
                    row["status"] in ("accepted", "converted") or (retry_ik and self._can_retry_ik(row))
                    for row in self.doc["episodes"]
                )
            ):
                raise ValueError("There are no eligible episodes to export")
            self.command = None
            self.doc["error"] = None
            self._phase("preparing")
            self.worker = threading.Thread(target=self._run, args=(export_only, retry_ik), daemon=True)
            self.worker.start()

    def control(self, action):
        with self.lock:
            phase = self.doc["phase"]
            allowed = {
                "recording": {"stop", "next", "rerecord", "pause", "mark"},
                "paused": {"resume", "stop"},
                "resetting": {"next", "pause", "stop"},
                "countdown": {"next", "pause", "stop"},
                "preparing": {"stop"},
                "validating": {"stop"},
                "saving": {"stop"},
                "converting": {"stop"},
            }
            if action not in allowed.get(phase, ()):
                raise ValueError(f"{action} is unavailable while {phase}")
            if action == "mark":
                if self.reference_deadline is None or self.task_start is not None:
                    raise ValueError("No reference mark is pending")
                now = time.monotonic()
                if now >= self.reference_deadline:
                    raise ValueError("Reference check timed out. Repeat the marks on the next take.")
                index = len(self.mark_rows)
                point = self.settings.reference_points[index]
                stamp = now
                if self.calibration:
                    if self.sources is None:
                        raise ValueError("Wait for a fresh Mocopi pose before marking the reference")
                    earliest = self.reference_deadline - self.settings.reference_time_s
                    stamp, bones = self.sources.reference_sample(now, earliest)
                    position = pipeline.reference_position(bones, self.calibration, point["side"])
                    error_m = np.linalg.norm(position - point["robot_point_m"])
                    limit_m = self.calibration["registration"]["threshold_m"]
                    if error_m > limit_m:
                        raise ValueError(
                            f"{point['side']} mark {index + 1}: {error_m * 1000:.1f} mm from the Base point "
                            f"(limit {limit_m * 1000:.1f} mm). Hold the correct point and mark again."
                        )
                timestamp = stamp - self.capture_origin
                if self.mark_rows and timestamp <= self.mark_rows[-1]["timestamp_s"]:
                    raise ValueError("Wait for a new Mocopi pose before marking the next reference")
                self.mark_rows.append({**point, "timestamp_s": timestamp})
                if len(self.mark_rows) == len(self.settings.reference_points):
                    self.task_start = now - self.capture_origin + self.settings.task_start_buffer_s
            else:
                if self.command == "stop":
                    raise ValueError("Stop is already pending")
                if action == "next" and phase == "recording":
                    if self.task_start is None:
                        raise ValueError("Confirm the World reference marks before ending the task")
                    if self.task_end_s is None:
                        self.task_end_s = min(
                            time.monotonic() - self.capture_origin,
                            self.task_start + self.settings.episode_time_s,
                        )
                self.command = action
                if phase == "recording":
                    self.capture_stop.set()
                self.wake.set()

    def exclude(self, attempt):
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError("Stop capture before excluding a saved take")
            if attempt >= len(self.doc["episodes"]) or self.doc["episodes"][attempt]["status"] != "accepted":
                raise ValueError("Only accepted takes awaiting conversion can be excluded")
            self.doc["episodes"][attempt].update(status="rejected", reason="Excluded by operator")
            self._save()

    def simulation_target(self, joints):
        with self.lock:
            if self.settings.mode != "mujoco" or self.sources is None:
                raise ValueError("Virtual recording must be active")
            self.sources.target(joints)

    def _wait(self, phase, seconds, source):
        self._phase(phase, seconds)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and self.command is None:
            source.idle()
            self.wake.wait(min(0.03, max(0, deadline - time.monotonic())))
            self.wake.clear()
        if self.command == "pause":
            self._pause(source)
        skipped = self.command == "next"
        if skipped:
            self.command = None
        return skipped

    def _pause(self, source):
        self.command = None
        self._phase("paused")
        while self.command not in ("resume", "stop"):
            source.idle()
            self.wake.wait(0.05)
            self.wake.clear()
        if self.command == "resume":
            self.command = None

    def _started(self, origin, start):
        with self.lock:
            self.capture_origin = origin
            if not self.settings.reference_points:
                self.task_start = start - origin
            else:
                self.reference_deadline = start + self.settings.reference_time_s
            self._phase(
                "recording",
                self.settings.reference_time_s if self.task_start is None else self.settings.episode_time_s,
            )

    def _capture(self, source, raw):
        self.capture_stop.clear()
        self.capture_origin = self.task_start = self.task_end_s = self.reference_deadline = None
        self.mark_rows = []
        stopped = threading.Event()

        def limit():
            while not stopped.wait(0.02):
                with self.lock:
                    deadline = (
                        self.reference_deadline
                        if self.task_start is None
                        else (self.capture_origin + self.task_start + self.settings.episode_time_s)
                    )
                    if self.command == "stop" or (deadline is not None and time.monotonic() >= deadline):
                        self.capture_stop.set()
                        return

        timer = threading.Thread(target=limit, daemon=True)
        timer.start()
        try:
            return source.capture(raw, self.capture_stop, self._started)
        finally:
            stopped.set()
            timer.join()

    def _validate(self, row):
        settings = self.settings
        if settings.mode == "mujoco":
            frames = simulation_recording.read(row["raw"])
            if len(frames) < 3:
                raise ValueError("Virtual episode has fewer than three frames")
            row.update(
                frame_count=len(frames),
                duration_s=frames[-1]["time_s"],
                capture_fps=len(frames) / max(0.001, frames[-1]["wall_time_s"]),
            )
            return
        session = Session(row["raw"])
        if settings.raw_only:
            row.update(frame_count=len(session.camera), duration_s=float(np.ptp(session.motion_times)))
            return
        if len(self.mark_rows) != len(settings.reference_points) or self.task_start is None:
            if self.reference_deadline is not None and time.monotonic() >= self.reference_deadline:
                raise ValueError("Reference check timed out. Repeat the marks on the next take.")
            raise ValueError("Episode ended before all World reference marks were recorded")
        if settings.trim_end_s and self.task_end_s is None:
            archived_end_s = float(session.camera_times[-1])
            cutoff = archived_end_s - settings.trim_end_s
            if cutoff - max(float(session.camera_times[0]), self.task_start) < 2 / settings.fps:
                raise ValueError("Too little task footage remains after end trim")
            set_usable_end(session.root, session.meta, end_s=cutoff, trim_end_s=settings.trim_end_s)
            session = Session(row["raw"])
            row.update(trim_end_s=settings.trim_end_s, archived_end_s=archived_end_s)
        start = camera_grid_start(session.camera_times, self.task_start)
        # Fit the grid to the common end of all streams; interpolation still rejects interior gaps.
        end = common_stream_end(session, 0.06)
        if self.task_end_s is not None:
            end = min(end, self.task_end_s)
        if end - start < 2 / settings.fps:
            raise ValueError("Episode has fewer than three target timestamps")
        row.update(start_s=start, end_s=end, duration_s=end - start, frame_count=len(session.camera))
        if self.calibration:
            neutral_ref = (
                self.calibration.get("registration", {}).get("mode") == "neutral_pose"
                and not settings.reference_points
            )
            reference = Path(row["raw"]).parent / "reference.json"
            bundle.write_new_json(
                reference,
                {
                    "mocopi_sha256": bundle.digest(session.root / "mocopi.jsonl"),
                    "point_kind": "neutral_pose" if neutral_ref else "contact",
                    "points": self.mark_rows,
                },
            )
            row["reference"] = str(reference)
            row["reference_quality"] = pipeline._verify_reference(
                session, self.calibration, reference, self.config
            )
        quality = sync_report(
            session, settings.fps, start, end, max_gap_s=0.06, mocopi_gap_s=self.mocopi_gap_s
        )
        row["quality"] = quality
        if not quality["passes"]:
            raise ValueError(sync_failure_message(quality))
        if not self.calibration:
            segments, _ = aligned_segments(session, settings.fps, 0.06, start_s=start, end_s=end)
            if len([segment for segment in segments if len(segment) >= 2]) != 1:
                raise ValueError("Mocopi capture did not form one contiguous episode")

    def _make_plan(
        self,
        row,
        *,
        compare=False,
        destination=None,
        mode=None,
        calibration_path=None,
        include_temporal=False,
        compare_modes=None,
        progress_callback=None,
        joint_limits_by_side=None,
    ):
        s = self.settings
        mode = mode or s.ik_mode
        if mode == "default" and not compare:
            # Older managed sessions used "default" even though that solver omits wrist orientation.
            mode = "hand-6dof"
        root = Path(row["raw"]).parent
        path = destination or root / ("comparison" if compare else "plan")
        if path.exists():
            # A retry writes into a new directory, preserving the earlier diagnostics.
            path = path.with_name(f"{path.name}-{time.time_ns()}")
        report = pipeline.run(
            self.config,
            row["raw"],
            s.calibration if calibration_path is None else calibration_path,
            path,
            fps=s.fps,
            gap=0.06,
            reference=row["reference"],
            start=row["start_s"],
            end=row["end_s"],
            obstacles=self.obstacles,
            mode=mode,
            side=s.side,
            park=s.park,
            compare=compare,
            include_temporal=include_temporal,
            compare_modes=compare_modes,
            mocopi_gap_s=self.mocopi_gap_s,
            progress_callback=progress_callback,
            joint_limits_by_side=joint_limits_by_side,
        )
        if compare:
            return {"metrics": report, "path": str(path)}
        row["metrics"] = report[mode]
        plan_path = str(path / f"{mode}.plan.json")
        if blocked := row["metrics"]["blocking_frames"]:
            row["diagnostic_plan"] = plan_path
            raise ValueError(f"Final IK validation failed in {blocked} frames")
        row["plan"] = plan_path
        return row

    def _export(self, *, retry_ik=False):
        if self.settings.raw_only:
            return
        self._phase("converting")
        rows = [
            row
            for row in self.doc["episodes"]
            if row["status"] == "accepted" or (retry_ik and self._can_retry_ik(row))
        ]
        if not rows:
            return
        is_simulation = self.settings.mode == "mujoco"
        resume = self.settings.resume_dataset or self.doc["dataset"] is not None
        if not resume and self.dataset_root.is_dir() and (is_simulation or self.calibration):
            relative = (
                simulation_recording.MANIFEST if is_simulation else Path("meta/human_gripper_dataset.json")
            )
            manifest = self.dataset_root / relative
            if manifest.exists():
                info = json.loads(manifest.read_text())
                key = "raw_sha256" if is_simulation else "raw_mocopi_sha256"
                filename = "simulation.jsonl" if is_simulation else "mocopi.jsonl"
                known = {entry[key] for entry in info.get("episodes", [info])}
                resume = all(bundle.digest(Path(row["raw"]) / filename) in known for row in rows)
        if is_simulation:
            result = simulation_recording.build(
                self.config, rows, self.dataset_root, self.settings.repo_id, self.settings.fps, resume=resume
            )
        elif self.calibration:
            for row in rows:
                if self.command == "stop":
                    return
                if row["status"] == "rejected" or "plan" not in row:
                    try:
                        self._make_plan(row)
                    except ValueError as exc:
                        row.update(status="rejected", reason=str(exc))
                    else:
                        row.update(status="accepted", reason=None)
                    finally:
                        self._save()
            rows = [row for row in rows if row["status"] == "accepted"]
            if not rows:
                return
            result = episode_batch.build(
                self.config,
                [{**r, "calibration": self.settings.calibration} for r in rows],
                self.dataset_root,
                self.settings.repo_id,
                resume=resume,
            )
        else:
            # The existing Human Pose converter already combines raw captures.
            from .verify import verify_dataset

            with episode_batch.dataset_lock(self.dataset_root) as root:
                staged, _ = episode_batch.recover(root)
                if root.exists():
                    raise ValueError("Mocopi dataset exists. Use a new Repo ID for a new export.")
                try:
                    convert_sessions(
                        [r["raw"] for r in rows],
                        staged,
                        self.settings.repo_id,
                        fps=self.settings.fps,
                        max_sync_s=0.06,
                        windows=[(r["start_s"], r["end_s"]) for r in rows],
                    )
                    validation = verify_dataset(staged, sample_frames=2)
                    if validation["status"] != "ok" or validation["episodes"] != len(rows):
                        raise ValueError(
                            f"Mocopi export verification failed: {', '.join(validation['errors']) or 'episode count mismatch'}"
                        )
                    # This export never replaces an existing dataset.
                    staged.rename(root)
                finally:
                    if staged.exists():
                        shutil.rmtree(staged)
            result = {"repo_id": self.settings.repo_id, "path": str(self.dataset_root), "episodes": len(rows)}
        indices = result.pop("indices", None)
        for i, row in enumerate(rows):
            if indices is not None:
                filename = "simulation.jsonl" if is_simulation else "mocopi.jsonl"
                i = indices[bundle.digest(Path(row["raw"]) / filename)]
            row.update(status="converted", dataset_episode_index=i)
        self.doc["dataset"] = result
        self._save()

    def _run(self, export_only, retry_ik=False):
        source = None
        try:
            if not export_only:
                with self.source_factory(
                    {**self.config, "recording_obstacles": self.obstacles},
                    self.settings,
                    self.calibration,
                    self._set_preview,
                ) as source:
                    self.sources = source
                    self._wait("countdown", self.settings.countdown_s, source)
                    while self.command != "stop":
                        if self.status()["saved_episodes"] >= self.settings.num_episodes:
                            if self.settings.conversion != "defer":
                                self._export()
                            if (
                                self.status()["saved_episodes"] >= self.settings.num_episodes
                                or any(self._can_retry_ik(r) for r in self.doc["episodes"])
                            ):
                                break
                            self._wait("resetting", self.settings.reset_time_s, source)
                            continue
                        attempt = len(self.doc["episodes"])
                        raw = self.directory / f"attempt-{attempt:04d}" / "raw"
                        row = {
                            "attempt": attempt,
                            "captured_at_utc": datetime.now(UTC).isoformat(),
                            "task": self.settings.task,
                            "raw": str(raw),
                            "status": "recording",
                            "calibration_id": self.calibration_id,
                        }
                        self.doc["episodes"].append(row)
                        self._save()
                        rejection = None
                        try:
                            self._capture(source, raw)
                        except (ValueError, RuntimeError, OSError) as exc:
                            if isinstance(exc, CaptureRejectedError) or isinstance(
                                exc.__cause__, CaptureRejectedError
                            ):
                                rejection = str(exc)
                            elif self.command not in ("stop", "rerecord", "pause"):
                                row.update(status="failed", reason=str(exc))
                                raise
                        with self.lock:
                            command = self.command
                            if command == "next":
                                self.command = None
                            if command not in ("stop", "rerecord", "pause"):
                                row["status"] = "validating"
                                self._phase("validating")
                        if command in ("stop", "rerecord", "pause"):
                            row.update(
                                status="rejected",
                                reason={
                                    "stop": "Stopped",
                                    "rerecord": "Re-record requested",
                                    "pause": "Paused; incomplete take retained",
                                }[command],
                            )
                        elif rejection is not None:
                            row.update(status="rejected", reason=rejection)
                        else:
                            try:
                                self._validate(row)
                                if self.settings.conversion == "episode" and self.calibration:
                                    self._make_plan(row)
                                self._phase("saving")
                                row["status"] = "accepted"
                            except ValueError as exc:
                                row.update(status="rejected", reason=str(exc))
                        self._save()
                        if self.command == "stop":
                            break
                        if self.command == "pause":
                            self._pause(source)
                            if self.command == "stop":
                                break
                        if self.command == "rerecord":
                            self.command = None
                        if (
                            self.settings.conversion == "episode"
                            and self.calibration
                            and row["status"] == "accepted"
                        ):
                            self._export()
                        if self.status()["saved_episodes"] < self.settings.num_episodes:
                            skipped = False
                            if self.settings.reset_time_s > 0:
                                skipped = self._wait("resetting", self.settings.reset_time_s, source)
                            if (
                                not skipped
                                and self.command != "stop"
                                and not self.settings.raw_only
                                and self.settings.countdown_s > 0
                            ):
                                self._wait("countdown", self.settings.countdown_s, source)
            if export_only:
                self._export(retry_ik=retry_ik)
            self._phase(
                "completed"
                if self.command != "stop"
                and (export_only or self.status()["saved_episodes"] >= self.settings.num_episodes)
                else "stopped"
            )
        except Exception as exc:
            self.doc["error"] = str(exc)
            self._phase("failed")
        finally:
            self.sources = None

    def _set_preview(self, state):
        with self.lock:
            self.preview_state = state
