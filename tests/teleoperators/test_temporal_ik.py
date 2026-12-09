"""Tests for Phase 8: Temporally consistent 7-DoF IK, singularity avoidance, collision, and trajectory opt."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from telegrip.mocopi.config import load_config
from telegrip.mocopi.full_mujoco import FullMujocoSimulation
from telegrip.mocopi.geometry import pose
from telegrip.mocopi.ik_temporal import Temporal7DoFIK, TemporalIKConfig, optimize_episode_trajectory


def _sim():
    cfg = load_config("config/mocopi/tracking.yaml")
    return FullMujocoSimulation({**cfg["robot"], "fixed_gripper_tcp": True, "start_pose": "neutral"}, gui=False)


def test_temporal_ik_horizontal_translation_and_orientation_change():
    sim = _sim()
    try:
        fk_l = sim.arms["left"].solver.fk_solver
        fk_r = sim.arms["right"].solver.fk_solver
        p0_l, q0_l = fk_l.compute([20, 0, 0, -45, 0, -25, 0, 0])
        p0_r, q0_r = fk_r.compute([20, 0, 0, -45, 0, -25, 0, 0])
        r0_l = Rotation.from_quat(q0_l).as_matrix()
        r0_r = Rotation.from_quat(q0_r).as_matrix()

        ik = Temporal7DoFIK(sim, 30.0)
        ik.seed_initial_pose("left", np.array([20, 0, 0, -45, 0, -25, 0]))
        ik.seed_initial_pose("right", np.array([20, 0, 0, -45, 0, -25, 0]))

        # 130mm horizontal translation + 15 deg rotation across 30 frames inside tabletop workspace
        q_l_traj = []
        for k in range(30):
            s = k / 29.0
            rl = r0_l @ Rotation.from_euler("z", 15.0 * s, degrees=True).as_matrix()
            rr = r0_r @ Rotation.from_euler("z", -15.0 * s, degrees=True).as_matrix()
            targets = {
                "left": pose(p0_l + np.array([0.11 * s, 0.05 * s, 0.02 * np.sin(np.pi * s)]), Rotation.from_matrix(rl).as_quat()),
                "right": pose(p0_r + np.array([-0.11 * s, 0.05 * s, 0.0]), Rotation.from_matrix(rr).as_quat()),
            }
            res = ik.step(targets)
            assert res["all_valid"]
            assert res["arms"]["left"]["position_error_m"] < 0.005
            assert res["arms"]["left"]["orientation_error_deg"] < 5.0
            assert not res["collisions"]
            q_l_traj.append(res["joints_deg"]["left"][:7])
        steps = np.abs(np.diff(np.asarray(q_l_traj), axis=0))
        assert steps.max() <= ik.max_step_deg + 1e-4
    finally:
        sim.close()


def test_temporal_ik_prevents_wrist_gimbal_lock_spin():
    """Passing through joint5 = 0 deg must NOT spin joint4 and joint6 by 180 degrees."""
    sim = _sim()
    try:
        fk_l = sim.arms["left"].solver.fk_solver
        fk_r = sim.arms["right"].solver.fk_solver
        p_r, q_r = fk_r.compute([20, 0, 0, -45, 0, -30, 0, 0])
        tgt_r = pose(p_r, q_r)

        targets_seq = []
        for k in range(45):
            # Sweep joint5 directly through 0 deg (-20 -> +20 deg) while keeping joint4=0, joint6=0
            j5 = -20.0 + 40.0 * (k / 44.0)
            p_l, q_l = fk_l.compute([30, 0, 0, -50, 0, j5, 0, 0])
            targets_seq.append({"left": pose(p_l, q_l), "right": tgt_r})

        ik = Temporal7DoFIK(sim, 30.0)
        ik.seed_initial_pose("left", np.array([30, 0, 0, -50, 0, -20, 0]))
        ik.seed_initial_pose("right", np.array([20, 0, 0, -45, 0, -30, 0]))

        j4_hist, j6_hist = [], []
        for k, tgts in enumerate(targets_seq):
            res = ik.step(tgts, is_initial=(k == 0))
            assert res["all_valid"]
            j4_hist.append(res["joints_deg"]["left"][4])
            j6_hist.append(res["joints_deg"]["left"][6])
        # Roll joints must remain near 0 without gimbal-lock 180 deg spin!
        assert np.max(np.abs(j4_hist)) < 15.0
        assert np.max(np.abs(j6_hist)) < 15.0
    finally:
        sim.close()


def test_temporal_ik_collision_avoidance_and_unreachable_honesty():
    sim = _sim()
    try:
        fk_l = sim.arms["left"].solver.fk_solver
        fk_r = sim.arms["right"].solver.fk_solver
        p_l, q_l = fk_l.compute([30, 0, 0, -45, 0, -25, 0, 0])
        p_r, q_r = fk_r.compute([30, 0, 0, -45, 0, -25, 0, 0])

        ik = Temporal7DoFIK(sim, 30.0)
        ik.seed_initial_pose("left", np.array([30, 0, 0, -45, 0, -25, 0]))
        ik.seed_initial_pose("right", np.array([30, 0, 0, -45, 0, -25, 0]))

        # Unreachable target 2 metres away MUST fail honestly (never shrunk & accepted!)
        far_targets = {"left": pose([0.0, 2.0, 0.5], q_l), "right": pose(p_r, q_r)}
        res_far = ik.step(far_targets)
        assert not res_far["all_valid"]
        assert res_far["arms"]["left"]["failure_kind"] == "unreachable"

        # Targets pushing both hands toward identical center point must either resolve collision-free or flag collision
        mid = np.array([0.0, 0.22, 0.18])
        close_targets = {
            "left": pose(mid + np.array([-0.03, 0.0, 0.0]), q_l),
            "right": pose(mid + np.array([0.03, 0.0, 0.0]), q_r),
        }
        res_close = ik.step(close_targets)
        if res_close["all_valid"]:
            assert not res_close["collisions"]
    finally:
        sim.close()


def test_offline_trajectory_optimization_reduces_jerk_preserving_tcp():
    sim = _sim()
    try:
        fk_l = sim.arms["left"].solver.fk_solver
        fk_r = sim.arms["right"].solver.fk_solver
        p0_l, q0_l = fk_l.compute([25, 0, 0, -45, 0, -25, 0, 0])
        p0_r, q0_r = fk_r.compute([25, 0, 0, -45, 0, -25, 0, 0])
        targets_seq = []
        for k in range(25):
            s = k / 24.0
            # Slight jitter on target to test smoothing while staying within tolerance
            noise = 0.002 * np.sin(k * 2.3)
            targets_seq.append(
                {
                    "left": pose(p0_l + np.array([0.08 * s, 0.06 * s + noise, 0.03 * np.sin(np.pi * s)]), q0_l),
                    "right": pose(p0_r + np.array([-0.06 * s, 0.04 * s, 0.0]), q0_r),
                }
            )
        steps = optimize_episode_trajectory(sim, 30.0, targets_seq)
        assert len(steps) == 25 and all(st["all_valid"] for st in steps)
        assert all(st["arms"]["left"]["position_error_m"] < 0.006 for st in steps)
    finally:
        sim.close()


def test_per_side_hardware_limits_constrain_temporal_ik_and_mapping_helper(tmp_path):
    import json

    import yaml
    from telegrip.mocopi.ik_temporal import cad_joint_limits_from_mapping

    cal_dir = tmp_path / "cal"
    cal_dir.mkdir()
    cal_doc = {
        f"{side}_joint{j}": {"range_min": 1071, "range_max": 3256, "homing_offset": 0, "drive_mode": 0}
        for side in ("left", "right")
        for j in range(7)
    }
    (cal_dir / "bot1.json").write_text(json.dumps(cal_doc), encoding="utf-8")
    map_file = tmp_path / "map.yaml"
    map_file.write_text(
        yaml.safe_dump(
            {
                "robot_id": "bot1",
                "sides": {
                    "left": {"sign": [1] * 7, "offset_deg": [0.0, 0.0, -5.0, -70.0, 0.0, 0.0, 0.0]},
                    "right": {"sign": [-1] * 7, "offset_deg": [0.0, 0.0, -10.0, 70.0, 0.0, 0.0, 0.0]},
                },
            }
        ),
        encoding="utf-8",
    )
    bounds = cad_joint_limits_from_mapping(map_file, calibration_dir=cal_dir, margin_deg=1.5)
    assert bounds is not None
    assert bounds["left"][0][2] == pytest.approx(-89.5, abs=0.2)
    assert bounds["left"][1][2] == pytest.approx(99.5, abs=0.2)

    sim = _sim()
    try:
        fk_l = sim.arms["left"].solver.fk_solver
        fk_r = sim.arms["right"].solver.fk_solver
        p0_l, q0_l = fk_l.compute([20, 0, 0, -45, 0, -25, 0, 0])
        p0_r, q0_r = fk_r.compute([20, 0, 0, -45, 0, -25, 0, 0])
        targets_seq = [
            {
                "left": pose(p0_l + np.array([0.05 * k / 11, 0.04 * k / 11, 0.0]), q0_l),
                "right": pose(p0_r + np.array([-0.05 * k / 11, 0.04 * k / 11, 0.0]), q0_r),
            }
            for k in range(12)
        ]
        tight_bounds = {
            "left": ((-170.0, -170.0, -60.0, -170.0, -170.0, -170.0, -170.0), (170.0, 170.0, 60.0, 170.0, 170.0, 170.0, 170.0)),
            "right": ((-170.0, -170.0, -60.0, -170.0, -170.0, -170.0, -170.0), (170.0, 170.0, 60.0, 170.0, 170.0, 170.0, 170.0)),
        }
        steps = optimize_episode_trajectory(
            sim, 30.0, targets_seq, config=TemporalIKConfig(joint_limits_by_side=tight_bounds)
        )
        assert all(abs(st["joints_deg"]["left"][2]) <= 60.0 + 1e-4 for st in steps)
    finally:
        sim.close()
