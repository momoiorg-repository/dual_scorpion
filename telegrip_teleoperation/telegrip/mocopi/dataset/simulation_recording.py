"""Standalone virtual camera and joint recording on the With Camera MJCF."""

import base64
import json
import shutil
import time
from contextlib import ExitStack
from pathlib import Path

import numpy as np

from ..full_mujoco import SUFFIX, FullMujocoSimulation
from . import episode_batch, gripper_bundle as bundle
from .contact_ik import contact_details
from .gripper_pipeline import JOINTS, ROBOT_ORDER

CAMERAS = {"sim_overview": None, "sim_wrist_left": "l_wrist_camera", "sim_wrist_right": "r_wrist_camera"}
MANIFEST = Path("meta/scorpion_simulation.json")


class SimulationSources:
    def __init__(self, config, settings, calibration, publish):
        self.config, self.settings, self.publish = config, settings, publish
        self.targets = np.zeros(16)
        self.resources = ExitStack()
        self.frames = 0
        self.last_preview = -1.0
        self.created = time.monotonic()

    def __enter__(self):
        import mujoco

        try:
            self.sim = FullMujocoSimulation(
                {**self.config["robot"], "fixed_gripper_tcp": True, "start_pose": "neutral"}, gui=False
            )
            self.resources.callback(self.sim.close)
            self.renderer = mujoco.Renderer(
                self.sim.model, width=self.config["camera"]["width"], height=self.config["camera"]["height"]
            )
            self.resources.callback(self.renderer.close)
            self.camera = mujoco.MjvCamera()
            self.camera.lookat[:] = [0, 0.14, 0.22]
            self.camera.azimuth, self.camera.elevation, self.camera.distance = 125, -25, 1.3
            self.options = mujoco.MjvOption()
            self.options.geomgroup[3] = 0
            for side in SUFFIX:
                for i in range(1, 9):
                    self.sim.model.body_gravcomp[self.sim.model.body(f"{side[0]}_link_{i}").id] = 1.0
            self.actuators = [
                self.sim.model.actuator(f"joint{i}_{SUFFIX[side]}_position").id
                for side in ROBOT_ORDER
                for i in range(8)
            ]
            self.qpos = np.concatenate([self.sim.qpos_indices[s] for s in ROBOT_ORDER])
            return self
        except BaseException:
            self.resources.close()
            raise

    def __exit__(self, *_exc):
        self.resources.close()

    def target(self, joints):
        values = np.asarray(joints, dtype=float)
        if values.shape != (16,) or not np.isfinite(values).all() or np.max(np.abs(values)) > 180:
            raise ValueError("Provide sixteen virtual joint targets in CAD degrees")
        self.targets = values.copy()

    def _tick(self):
        self.sim.data.ctrl[self.actuators] = np.deg2rad(self.targets)
        step = max(1, round(1 / self.settings.fps / self.sim.model.opt.timestep))
        self.sim.mujoco.mj_step(self.sim.model, self.sim.data, nstep=step)
        return np.rad2deg(self.sim.data.qpos[self.qpos]).tolist(), self.targets.tolist()

    def _images(self):
        output = {}
        for name, camera in CAMERAS.items():
            self.renderer.update_scene(
                self.sim.data, camera=camera if camera else self.camera, scene_option=self.options
            )
            output[name] = self.renderer.render().copy()
        return output

    def _preview(self, state, images):
        import cv2

        now = time.monotonic()
        if now - self.last_preview < 0.18:
            return
        self.last_preview = now
        joints = {
            f"joint{i}_{SUFFIX[s]}": float(np.deg2rad(state[k * 8 + i]))
            for k, s in enumerate(ROBOT_ORDER)
            for i in range(8)
        }
        frames = {
            name: base64.b64encode(cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_RGB2BGR))[1]).decode()
            for name, image in images.items()
        }
        self.publish(
            {
                "joints": joints,
                "images": frames,
                "contacts": contact_details(self.sim),
                "updated_at": time.time(),
                "ik_mode": "Virtual joint control",
            }
        )

    def stats(self):
        return {"mujoco": {"hz": self.frames / max(0.1, time.monotonic() - self.created), "age_s": 0.0}}

    def idle(self):
        if time.monotonic() - self.last_preview >= 0.2:
            state, _ = self._tick()
            self._preview(state, self._images())

    def capture(self, raw, stop, started):
        import cv2

        raw = Path(raw)
        raw.mkdir(parents=True)
        image_root = raw / "images"
        image_root.mkdir()
        origin = time.monotonic()
        started(origin, origin)
        with (raw / "simulation.jsonl").open("x") as file:
            index = 0
            while not stop.is_set() and index / self.settings.fps < self.settings.episode_time_s:
                state, action = self._tick()
                images = self._images()
                files = {}
                for name, image in images.items():
                    path = image_root / f"{name}-{index:06d}.jpg"
                    if not cv2.imwrite(str(path), cv2.cvtColor(image, cv2.COLOR_RGB2BGR)):
                        raise OSError("Cannot save virtual camera image")
                    files[name] = str(path.relative_to(raw))
                elapsed = time.monotonic() - origin
                file.write(
                    json.dumps(
                        {
                            "index": index,
                            "time_s": index / self.settings.fps,
                            "take_id": raw.parent.name,
                            "origin": origin,
                            "wall_time_s": elapsed,
                            "state": state,
                            "action": action,
                            "images": files,
                        },
                        allow_nan=False,
                    )
                    + "\n"
                )
                self._preview(state, images)
                index += 1
                self.frames += 1
                stop.wait(max(0, origin + index / self.settings.fps - time.monotonic()))


def read(raw):
    with (Path(raw) / "simulation.jsonl").open() as source:
        return [json.loads(line) for line in source]


def build(config, episodes, output, repo_id, fps, *, resume=False):
    import cv2

    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets import LeRobotDataset

    features = {
        key: {"dtype": "float32", "shape": (16,), "names": JOINTS} for key in ("action", "observation.state")
    }
    cfg = config["camera"]
    for key in CAMERAS:
        features[f"observation.images.{key}"] = {
            "dtype": "video",
            "shape": (3, cfg["height"], cfg["width"]),
            "names": ["channels", "height", "width"],
        }
    with episode_batch.dataset_lock(output) as root:
        staged, previous = episode_batch.recover(root)
        existing = root.exists()
        if existing and (not resume or not (root / MANIFEST).is_file()):
            raise ValueError("Choose a matching virtual dataset or a new Repo ID")
        model = config["recording_model_provenance"]
        details = {
            "mode": "mujoco-simulation",
            "fps": fps,
            "repo_id": repo_id,
            "model_provenance": model,
            "action_semantics": "virtual motor position target in CAD degrees",
            "state_semantics": "dynamic MuJoCo joint positions in CAD degrees",
            "camera_source": "virtual",
            "episodes": [],
        }
        options = {"root": staged, "rgb_encoder": RGBEncoderConfig(vcodec="h264"), "image_writer_threads": 2}
        dataset = None
        try:
            if existing:
                old = json.loads((root / MANIFEST).read_text())
                if any(old.get(k) != details[k] for k in details if k != "episodes"):
                    raise ValueError("Virtual dataset model or schema differs")
                details = old
                shutil.copytree(root, staged)
                dataset = LeRobotDataset.resume(repo_id, **options)
                if episode_batch._features_key(dataset.features) != episode_batch._features_key(features):
                    raise ValueError("Virtual camera resolution or channel schema changed")
            else:
                dataset = LeRobotDataset.create(
                    repo_id, fps, features, robot_type="dual_scorpion_kinematic", **options
                )
            known = {row["raw_sha256"]: row["episode_index"] for row in details["episodes"]}
            for entry in episodes:
                raw = Path(entry["raw"])
                digest = bundle.digest(raw / "simulation.jsonl")
                if digest in known:
                    continue
                rows = read(raw)
                for row in rows:
                    data = {
                        "task": entry["task"],
                        "action": np.array(row["action"], dtype=np.float32),
                        "observation.state": np.array(row["state"], dtype=np.float32),
                    }
                    for name, rel in row["images"].items():
                        data[f"observation.images.{name}"] = cv2.cvtColor(
                            cv2.imread(str(raw / rel)), cv2.COLOR_BGR2RGB
                        )
                    dataset.add_frame(data)
                dataset.save_episode()
                index = len(details["episodes"])
                details["episodes"].append(
                    {"episode_index": index, "raw_sha256": digest, "task": entry["task"], "frames": len(rows)}
                )
                known[digest] = index
            dataset.finalize()
            dataset = None
            (staged / MANIFEST).unlink(missing_ok=True)
            bundle.write_new_json(staged / MANIFEST, details)
            verify_dataset(staged, config=config)
            episode_batch._publish(root, staged, previous)
            return {"repo_id": repo_id, "episodes": len(known), "path": str(root), "indices": known}
        finally:
            if dataset is not None:
                dataset.finalize()
            if staged.exists():
                shutil.rmtree(staged)


def verify_dataset(root, *, config):
    from lerobot.datasets import LeRobotDataset

    root = Path(root)
    details = json.loads((root / MANIFEST).read_text())
    provenance = config.get("recording_model_provenance")
    if provenance is None:
        from .with_camera_cad import require_model

        provenance = require_model(config)
    if details["mode"] != "mujoco-simulation" or details["model_provenance"] != provenance:
        raise ValueError("Virtual Dataset provenance differs from the With Camera model")
    data = LeRobotDataset(details["repo_id"], root=root, video_backend="pyav")
    for key in ("action", "observation.state"):
        spec = data.features[key]
        if tuple(spec["shape"]) != (16,) or spec["names"] != JOINTS:
            raise ValueError("Virtual Dataset has invalid joint channels")
    if data.num_episodes != len(details["episodes"]) or data.fps != details["fps"] or not data.num_frames:
        raise ValueError("Virtual Dataset episode metadata differs")
    for index in {0, data.num_frames - 1}:
        frame = data[index]
        if any(frame[f"observation.images.{name}"].shape[0] != 3 for name in CAMERAS):
            raise ValueError("Virtual Dataset video is unreadable")
    return {"kind": "mujoco-simulation", "ok": True, "episodes": data.num_episodes, "frames": data.num_frames}
