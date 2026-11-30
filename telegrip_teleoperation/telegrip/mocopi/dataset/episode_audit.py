"""Offline audit of a real capture, its datasets, and a Full CAD replay plan."""

import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import FullMujocoSimulation
from .gripper_bundle import digest, write_new_json
from .gripper_calibration import errors
from .session import Session, pose_vectors


def _dataset(path, episode):
    import pyarrow.parquet as pq

    root = Path(path)
    info = json.loads((root / "meta/info.json").read_text())
    files = sorted((root / "data").rglob("*.parquet"))
    if not files:
        raise ValueError(f"No frames in {root}")
    rows = [
        row
        for file in files
        for row in pq.read_table(file, filters=[("episode_index", "=", episode)]).to_pylist()
    ]
    if not rows:
        raise ValueError(f"No episode {episode} in {root}")
    return info, sorted(rows, key=lambda row: row["frame_index"])


def _feature(rows, info, name):
    feature = info["features"][name]
    values = np.asarray([row[name] for row in rows], dtype=float)
    if values.ndim != 2 or tuple(values.shape[1:]) != tuple(feature["shape"]):
        raise ValueError(f"{name} shape differs between Parquet and metadata")
    channels = []
    for col in values.T:
        finite = col[np.isfinite(col)]
        channels.append(
            {
                "min": float(finite.min()) if len(finite) else None,
                "max": float(finite.max()) if len(finite) else None,
                "std": float(finite.std()) if len(finite) else None,
                "missing": int(len(col) - len(finite)),
            }
        )
    duplicates = [
        [a, b] for a in range(values.shape[1]) for b in range(a) if np.array_equal(values[:, a], values[:, b])
    ]
    return values, {
        "dtype": feature["dtype"],
        "shape": feature["shape"],
        "names": feature["names"],
        "channels": channels,
        "identical_channel_pairs": duplicates,
    }


def _error_pair(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return {
        "position_m": errors(np.linalg.norm(a[:, :3] - b[:, :3], axis=1)),
        "orientation_deg": errors(
            np.rad2deg((Rotation.from_quat(a[:, 3:]).inv() * Rotation.from_quat(b[:, 3:])).magnitude())
        ),
    }


def _scalar(row, key):
    return float(np.asarray(row[key]).reshape(-1)[0])


def audit(config, raw, human, joint, plot_dataset, plan_path, output, episode=0):
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    session = Session(raw)
    plan_path = Path(plan_path)
    plan = json.loads(plan_path.read_text())
    if plan["episode"] != episode or plan["model_kind"] != "full_mujoco":
        raise ValueError("Use a Full CAD comparison plan for the audited episode")
    from ..full_mujoco import full_model_path

    if plan["mujoco_model_sha256"] != digest(full_model_path(config["robot"])):
        raise ValueError("Audit plan belongs to a different MJCF")

    result = {
        "scope": "stage consistency and modeled FK",
        "absolute_physical_ground_truth": False,
        "raw_source": session.meta["source"],
        "raw_gripper_recorded": session.meta["gripper_recorded"],
        "dataset_audit": {},
        "comparisons": {},
        "plan_sha256": digest(plan_path),
    }
    datasets = {}
    for label, path in (("human", human), ("joint", joint), ("view", plot_dataset)):
        info, rows = _dataset(path, episode)
        actions, action_info = _feature(rows, info, "action")
        states, state_info = _feature(rows, info, "observation.state")
        times = np.array([row["timestamp"] for row in rows])
        result["dataset_audit"][label] = {
            "path": str(Path(path).resolve()),
            "fps": info["fps"],
            "frame_count": len(rows),
            "timestamp_s": [float(times[0]), float(times[-1])],
            "timestamps_increasing": bool((np.diff(times) > 0).all()),
            "action": action_info,
            "observation.state": state_info,
        }
        datasets[label] = info, rows, actions, states

    _, rows, _, states = datasets["human"]
    source_frames = {row["frame_id"]: row for row in session.motion}
    raw_poses = [
        pose_vectors(source_frames[int(_scalar(row, "observation.capture.mocopi_frame_id"))]) for row in rows
    ]
    result["sync_camera_mocopi_s"] = errors(
        [
            abs(
                _scalar(row, "observation.capture.camera_time_s")
                - _scalar(row, "observation.capture.mocopi_time_s")
            )
            for row in rows
        ]
    )
    result["raw_mocopi_period_s"] = errors(np.diff(session.motion_times))
    result["raw_camera_period_s"] = errors(np.diff(session.camera_times))
    _, joint_rows, joint_actions, joint_states = datasets["joint"]
    result["comparisons"]["saved_joint_next_frame_max_deg"] = float(
        np.max(np.abs(joint_actions[:-1] - joint_states[1:]))
    )
    sim = FullMujocoSimulation(
        {**config["robot"], "start_pose": plan["start_pose"]}, gui=False, obstacles=plan["obstacles"]
    )
    try:
        for side, feature in (("left", slice(21, 28)), ("right", slice(42, 49))):
            source = np.stack([row[f"{side}_hand"] for row in raw_poses])
            arm_rows = [frame["arms"][side] for frame in plan["frames"]]
            fk = [
                np.concatenate(sim.arms[side].solver.fk_solver.compute(arm["joint_deg"])) for arm in arm_rows
            ]
            pose_slice = slice(0, 7) if side == "right" else slice(7, 14)
            saved = [row["observation.robot.tcp_pose"][pose_slice] for row in joint_rows]
            saved_target = [row["observation.robot.target_pose"][pose_slice] for row in joint_rows]
            result["comparisons"][side] = {
                "raw_vs_human_state": _error_pair(source, states[:, feature]),
                "target_vs_plan_fk": _error_pair(
                    [a["target_pose"] for a in arm_rows], [a["simulated_pose"] for a in arm_rows]
                ),
                "recomputed_fk_vs_plan": _error_pair(fk, [a["simulated_pose"] for a in arm_rows]),
                "archived_joint_dataset_target_vs_fk": _error_pair(saved_target, saved),
            }
    finally:
        sim.close()

    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    write_new_json(output / "audit.json", result)
    _, visual_rows, values, _ = datasets["view"]
    times = [row["timestamp"] for row in visual_rows]
    labels = result["dataset_audit"]["view"]["action"]["names"]
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True, layout="constrained")
    for ax, side in zip(axes, ("right", "left"), strict=True):
        for column, name in enumerate(labels):
            if name.startswith(side):
                ax.plot(times, values[:, column], label=name.removeprefix(f"{side}_").removesuffix(".pos"))
        ax.set_ylabel(f"{side.title()} action (deg)")
        ax.legend(ncol=4, fontsize=8)
        ax.grid(alpha=0.2)
    axes[-1].set_xlabel("Episode time (s)")
    fig.savefig(output / "independent-action.png", dpi=140)
    fig.savefig(output / "independent-action.svg")
    plt.close(fig)
    return result
