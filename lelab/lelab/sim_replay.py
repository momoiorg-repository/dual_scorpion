"""Dataset-level MuJoCo simulation replay (FK/contact verification + offscreen MP4)."""

from __future__ import annotations

import logging
import math
import re
import shutil
import tempfile
import threading
import uuid
from pathlib import Path
from typing import Any

import numpy as np

from lerobot.utils.constants import HF_LEROBOT_HOME

from . import episode_media, scorpion_view

logger = logging.getLogger(__name__)

WORKSPACE_ROOT = Path(__file__).resolve().parents[2]
SIM_REPLAY_DIR = HF_LEROBOT_HOME / "sim-replay-jobs"
RIGHT = ["joint0_R", "joint1_R", "joint2_R", "joint3_R", "joint4_R", "joint5_R", "joint6_R", "joint7_R"]
LEFT = ["joint0_L", "joint1_L", "joint2_L", "joint3_L", "joint4_L", "joint5_L", "joint6_L", "joint7_L"]

_sim_lock = threading.Lock()
_sim_jobs: dict[str, dict[str, Any]] = {}


def _extract_cad_deg_sequence(
    repo_id: str,
    episode_index: int,
    robot_name: str | None = None,
) -> tuple[list[dict[str, np.ndarray]], list[dict[str, Any]], str, float]:
    dataset_dir = episode_media.resolve_dataset_dir(repo_id)
    info = episode_media.read_info(dataset_dir)
    robot_type = str(info.get("robot_type") or "")
    fps = float(info.get("fps") or 30.0)
    if robot_type not in ("dual_scorpion_kinematic", "dual_scorpion_follower", "so101_dual_follower"):
        raise ValueError(
            f"MuJoCo SIM 再生は Dual Scorpion 系データセット専用です (robot_type={robot_type or 'unknown'})"
        )

    if robot_type == "dual_scorpion_kinematic":
        action_info = info["features"].get("action") or info["features"].get("observation.state") or {}
        names = list(action_info.get("names") or [])
        if not names:
            raise ValueError("データセットに関節チャンネル名が含まれていません")
        try:
            vectors = episode_media.load_episode_actions(dataset_dir, episode_index)
        except Exception:
            vectors = episode_media.load_episode_vectors(dataset_dir, episode_index, "observation.state")

        name_to_idx = {name: i for i, name in enumerate(names)}
        deg_frames: list[dict[str, np.ndarray]] = []
        joint_frames: list[dict[str, Any]] = []
        for vec in vectors:
            left_deg = np.zeros(8, dtype=float)
            right_deg = np.zeros(8, dtype=float)
            urdf_rad: dict[str, float] = {}
            for idx in range(7):
                lk = f"left_joint{idx}.pos"
                rk = f"right_joint{idx}.pos"
                if lk in name_to_idx:
                    left_deg[idx] = float(vec[name_to_idx[lk]])
                if rk in name_to_idx:
                    right_deg[idx] = float(vec[name_to_idx[rk]])
                urdf_rad[f"joint{idx}_L"] = math.radians(left_deg[idx])
                urdf_rad[f"joint{idx}_R"] = math.radians(right_deg[idx])
            if "left_gripper.pos" in name_to_idx:
                left_deg[7] = float(vec[name_to_idx["left_gripper.pos"]])
            if "right_gripper.pos" in name_to_idx:
                right_deg[7] = float(vec[name_to_idx["right_gripper.pos"]])
            urdf_rad["joint7_L"] = math.radians(left_deg[7])
            urdf_rad["joint7_R"] = math.radians(right_deg[7])
            deg_frames.append({"left": left_deg, "right": right_deg})
            joint_frames.append({"robot_model": "dual_scorpion", "joints": urdf_rad, "motor_positions": {}})
        return deg_frames, joint_frames, robot_type, fps

    recorded = scorpion_view.recorded_joint_frames(repo_id, episode_index, robot_name)
    deg_frames = []
    joint_frames = []
    for item in recorded:
        j = item["joints"]
        left_deg = np.asarray([math.degrees(j.get(name, 0.0)) for name in LEFT], dtype=float)
        right_deg = np.asarray([math.degrees(j.get(name, 0.0)) for name in RIGHT], dtype=float)
        deg_frames.append({"left": left_deg, "right": right_deg})
        joint_frames.append(item)
    return deg_frames, joint_frames, robot_type, fps


def _render_mp4(sim: Any, deg_frames: list[dict[str, np.ndarray]], fps: float, output_path: Path) -> str | None:
    """Best-effort offscreen MuJoCo video rendering; returns note if GL context is unavailable."""
    import av
    import mujoco

    try:
        renderer = mujoco.Renderer(sim.model, height=480, width=640)
    except Exception as exc:
        return f"ヘッドレス環境のため MuJoCo 動画レンダリングを省略しました（ブラウザ内 3D ビューアで再生可能です）: {exc}"

    try:
        cam = mujoco.MjvCamera()
        mujoco.mjv_defaultFreeCamera(sim.model, cam)
        cam.lookat[:] = [0.0, 0.25, 0.22]
        cam.distance = 0.92
        cam.azimuth = 135.0
        cam.elevation = -24.0

        stride = max(1, len(deg_frames) // 450)
        eff_fps = max(1, round(fps / stride))
        output_path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=output_path.parent) as tmp:
            staged = Path(tmp) / output_path.name
            with av.open(str(staged), mode="w", options={"movflags": "faststart"}) as media:
                stream = media.add_stream("libx264", rate=eff_fps, options={"preset": "veryfast", "crf": "23"})
                stream.width = 640
                stream.height = 480
                stream.pix_fmt = "yuv420p"
                for angles in deg_frames[::stride]:
                    sim.data.qpos[:] = 0
                    for side in ("left", "right"):
                        sim.data.qpos[sim.qpos_indices[side]] = np.deg2rad(angles[side])
                    mujoco.mj_forward(sim.model, sim.data)
                    renderer.update_scene(sim.data, camera=cam)
                    rgb = renderer.render()
                    media.mux(stream.encode(av.VideoFrame.from_ndarray(rgb, format="rgb24")))
                media.mux(stream.encode())
            staged.replace(output_path)
        return None
    except Exception as exc:
        return f"MuJoCo 映像エンコードをスキップしました: {exc}"
    finally:
        renderer.close()


def run_dataset_sim_replay(
    repo_id: str,
    episode_index: int,
    *,
    robot_name: str | None = None,
    render_video: bool = True,
    output_dir: Path | None = None,
) -> dict[str, Any]:
    """Run MuJoCo kinematic & collision verification across a dataset episode."""
    from telegrip.mocopi.config import load_config
    from telegrip.mocopi.dataset.contact_ik import contact_details
    from telegrip.mocopi.full_mujoco import FullMujocoSimulation

    deg_frames, joint_frames, robot_type, fps = _extract_cad_deg_sequence(
        repo_id, episode_index, robot_name=robot_name
    )
    if not deg_frames:
        raise ValueError("再生対象のフレームがありません")

    cfg = load_config(WORKSPACE_ROOT / "config/mocopi/tracking.yaml")
    sim = FullMujocoSimulation({**cfg["robot"], "fixed_gripper_tcp": True}, gui=False)
    collision_frames = 0
    left_tcp_pts: list[np.ndarray] = []
    right_tcp_pts: list[np.ndarray] = []
    max_step_deg = 0.0
    prev_angles: dict[str, np.ndarray] | None = None
    render_note: str | None = None
    video_path = (output_dir / "sim_replay.mp4") if output_dir else None

    try:
        for angles in deg_frames:
            sim.data.qpos[:] = 0
            for side in ("left", "right"):
                sim.data.qpos[sim.qpos_indices[side]] = np.deg2rad(angles[side])
            sim.mujoco.mj_forward(sim.model, sim.data)
            left_tcp_pts.append(sim.data.site("left/tcp_site").xpos.copy())
            right_tcp_pts.append(sim.data.site("right/tcp_site").xpos.copy())
            if contact_details(sim):
                collision_frames += 1
            if prev_angles is not None:
                for side in ("left", "right"):
                    max_step_deg = max(max_step_deg, float(np.max(np.abs(angles[side] - prev_angles[side]))))
            prev_angles = angles

        if render_video and video_path is not None:
            render_note = _render_mp4(sim, deg_frames, fps, video_path)
    finally:
        sim.close()

    left_arr = np.asarray(left_tcp_pts, dtype=float)
    right_arr = np.asarray(right_tcp_pts, dtype=float)
    left_span_xy = float(np.linalg.norm(np.ptp(left_arr[:, :2], axis=0)) * 1000.0) if len(left_arr) else 0.0
    right_span_xy = float(np.linalg.norm(np.ptp(right_arr[:, :2], axis=0)) * 1000.0) if len(right_arr) else 0.0

    has_video = bool(video_path and video_path.is_file())
    return {
        "repo_id": repo_id,
        "episode_index": episode_index,
        "robot_type": robot_type,
        "frames": len(deg_frames),
        "fps": fps,
        "collision_frames": collision_frames,
        "max_joint_step_deg": round(max_step_deg, 2),
        "max_joint_vel_deg_s": round(max_step_deg * fps, 1),
        "left_span_xy_mm": round(left_span_xy, 1),
        "right_span_xy_mm": round(right_span_xy, 1),
        "has_video": has_video,
        "render_note": render_note,
        "joint_frames": joint_frames,
    }


def start_sim_replay_job(repo_id: str, episode_index: int, *, robot_name: str | None = None) -> dict[str, Any]:
    job_id = uuid.uuid4().hex
    root = SIM_REPLAY_DIR / job_id
    root.mkdir(parents=True, exist_ok=True)
    with _sim_lock:
        _sim_jobs[job_id] = {"job_id": job_id, "status": "running", "video_url": None}

    def worker() -> None:
        try:
            result = run_dataset_sim_replay(
                repo_id,
                episode_index,
                robot_name=robot_name,
                render_video=True,
                output_dir=root,
            )
            video_url = f"/dataset-sim-replay/{job_id}/video.mp4" if result.get("has_video") else None
            payload = {"job_id": job_id, "status": "completed", "result": result, "video_url": video_url}
        except Exception as exc:
            logger.exception("Dataset SIM replay failed")
            shutil.rmtree(root, ignore_errors=True)
            payload = {"job_id": job_id, "status": "failed", "error": str(exc), "video_url": None}
        with _sim_lock:
            _sim_jobs[job_id] = payload

    threading.Thread(target=worker, daemon=True).start()
    return {"job_id": job_id, "status": "running"}


def get_sim_replay_job(job_id: str) -> dict[str, Any] | None:
    if not re.fullmatch(r"[a-f0-9]{32}", job_id):
        return None
    with _sim_lock:
        return _sim_jobs.get(job_id)


def sim_replay_video_path(job_id: str) -> Path | None:
    if not re.fullmatch(r"[a-f0-9]{32}", job_id):
        return None
    path = (SIM_REPLAY_DIR / job_id / "sim_replay.mp4").resolve()
    if not path.is_relative_to(SIM_REPLAY_DIR.resolve()) or not path.is_file():
        return None
    return path
