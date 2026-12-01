"""Publish a verified local dataset without modifying its current revision in place."""

import fcntl
import json
import shutil
from contextlib import contextmanager
from pathlib import Path

from lerobot.datasets.camera_profiles import merge_camera_profiles

from . import gripper_bundle as bundle, gripper_pipeline as pipeline
from .session import Session


@contextmanager
def dataset_lock(root):
    root = Path(root).resolve()
    root.parent.mkdir(parents=True, exist_ok=True)
    with (root.parent / f".{root.name}.record.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield root


def recover(root):
    """Roll back an interrupted rename. Never publish incomplete staging data."""
    previous = root.with_name(f".{root.name}.previous")
    staged = root.with_name(f".{root.name}.staging")
    if previous.exists():
        if root.exists():
            shutil.rmtree(previous)
        else:
            previous.rename(root)
    if staged.exists():
        shutil.rmtree(staged)
    return staged, previous


def _publish(root, staged, previous):
    if root.exists():
        root.rename(previous)
    try:
        staged.rename(root)
    except BaseException:
        if previous.exists():
            previous.rename(root)
        raise
    if previous.exists():
        shutil.rmtree(previous)


def _features_key(features):
    return {
        key: (value["dtype"], tuple(value["shape"]), value.get("names"))
        for key, value in features.items()
        if key not in {"frame_index", "episode_index", "index", "timestamp", "task_index"}
    }


def build(config, episodes, output, repo_id, *, resume=False):
    """Append independently validated Raw/Plan pairs to one LeRobot v3 dataset."""
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets import LeRobotDataset

    if not episodes:
        raise ValueError("There are no accepted episodes to export")
    with dataset_lock(output) as root:
        staged, previous = recover(root)
        exists = root.exists()
        if exists and not resume:
            raise FileExistsError("Dataset already exists. Enable Resume to append.")
        manifest_path = Path("meta/human_gripper_dataset.json")
        existing = json.loads((root / manifest_path).read_text()) if exists else None
        if existing and not existing.get("model_provenance"):
            raise ValueError("Resume requires With Camera model provenance in the existing dataset")
        records = (existing.get("episodes") or [existing]) if existing else []
        records = [{**item, "episode_index": index} for index, item in enumerate(records)]
        known = {item["raw_mocopi_sha256"]: i for i, item in enumerate(records)}
        dataset = None
        spec = None
        manifest = existing
        encoder = RGBEncoderConfig(vcodec="h264")
        try:
            if exists:
                shutil.copytree(root, staged)
                dataset = LeRobotDataset.resume(
                    repo_id, root=staged, rgb_encoder=encoder, image_writer_threads=2
                )
                spec = _features_key(dataset.features)
            for entry in episodes:
                session = Session(entry["raw"])
                plan = pipeline.load_plan(entry["plan"], config)
                calibration = bundle.load_calibration(entry["calibration"], config)
                if (
                    not plan.get("model_provenance")
                    or plan["calibration_id"] != calibration["calibration_id"]
                    or plan["raw_mocopi_sha256"] != bundle.digest(session.root / "mocopi.jsonl")
                    or pipeline._blocking_reasons(plan, config)
                ):
                    raise ValueError("Episode has incompatible provenance, IK errors or collisions")
                details = pipeline.episode_manifest(session, plan, repo_id, calibration)
                for field in (
                    "model_provenance",
                    "robot",
                    "state_semantics",
                    "action_semantics",
                    "active_sides",
                    "capture_source",
                    "repo_id",
                ):
                    if manifest is not None and manifest.get(field) != details.get(field):
                        raise ValueError(f"Cannot append episode with different {field}")
                if manifest is not None:
                    existing_angles = manifest.get(
                        "gripper_angle_source", dict.fromkeys(manifest["active_sides"], "measured")
                    )
                    if existing_angles != details["gripper_angle_source"]:
                        raise ValueError("Cannot append episodes with different gripper angle sources")
                    manifest = {
                        **manifest,
                        "cameras": merge_camera_profiles(manifest.get("cameras"), details["cameras"]),
                    }
                if details["raw_mocopi_sha256"] in known:
                    continue
                features, _, _ = pipeline.dataset_features(session, plan)
                if dataset is None:
                    dataset = LeRobotDataset.create(
                        repo_id,
                        fps=plan["fps"],
                        root=staged,
                        features=features,
                        robot_type="dual_scorpion_kinematic",
                        use_videos=True,
                        rgb_encoder=encoder,
                        image_writer_threads=2,
                    )
                    manifest, spec = details, _features_key(features)
                if dataset.fps != plan["fps"] or _features_key(features) != spec:
                    raise ValueError("Dataset FPS, camera or feature schema changed")
                pipeline.append_episode(dataset, session, plan)
                records.append(
                    {
                        **details,
                        "episode_index": len(records),
                        "task": session.meta["task"],
                        "frames": len(plan["frames"]) - 1,
                        "ik_mode": plan["mode"],
                        "captured_at_utc": entry.get("captured_at_utc"),
                        "reference_quality": plan.get("session_reference"),
                        "calibration_method": calibration.get("method"),
                        "sync_quality": plan.get("sync_quality"),
                        "metrics": pipeline.plan_metrics(plan),
                    }
                )
                known[details["raw_mocopi_sha256"]] = len(records) - 1
            dataset.finalize()
            dataset = None
            report = {**manifest, "episodes": records}
            (staged / manifest_path).unlink(missing_ok=True)
            bundle.write_new_json(staged / manifest_path, report)
            pipeline.verify_dataset(staged, config=config)
            _publish(root, staged, previous)
            return {"repo_id": repo_id, "episodes": len(records), "path": str(root), "indices": known}
        finally:
            if dataset is not None:
                dataset.finalize()
            if staged.exists():
                shutil.rmtree(staged)
