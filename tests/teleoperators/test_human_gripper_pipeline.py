import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from telegrip.mocopi.config import load_config
from telegrip.mocopi.dataset import gripper_bundle as bundle, gripper_pipeline as pipeline
from telegrip.mocopi.dataset.gripper_calibration import (
    fit_orientation,
    fit_pivot,
    fit_registration,
    interpolate_pose,
    interval,
    map_gripper,
    nominal_gripper_inverted,
)
from telegrip.mocopi.dataset.session import Session
from telegrip.mocopi.full_mujoco import FullMujocoSimulation
from telegrip.mocopi.geometry import inverse, pose

ROOT = Path(__file__).resolve().parents[2]
OFFSET = np.array([0.03, -0.04, 0.08])
CENTER = np.array([0.2, 0.3, 1.1])


def sweep(seed, noise=0, count=50):
    rng = np.random.default_rng(seed)
    q = Rotation.from_rotvec(rng.uniform(-0.7, 0.7, size=(count, 3)))
    p = CENTER - q.apply(OFFSET) + rng.normal(0, noise, (count, 3))
    return np.asarray([pose(point, rot) for point, rot in zip(p, q.as_quat(), strict=True)])


@pytest.mark.parametrize(("noise", "outliers"), [(0, False), (0.001, False), (0.001, True)])
def test_pivot(noise, outliers):
    fit, check = sweep(1, noise), sweep(2, noise)
    if outliers:
        fit[:8, :3, 3] += [0.1, -0.2, 0.05]
    result = fit_pivot(fit, check)
    assert result["offset_m"] == pytest.approx(OFFSET, abs=0.002)
    assert result["validation"]["pivot"]["fixed_point_error_m"]["rmse"] < 0.004
    assert result["rejected"] == (8 if outliers else 0)


def test_pivot_rejects_axis_and_bad_validation():
    axes = Rotation.from_euler("z", np.linspace(-1, 1, 30)[:, None])
    weak = [pose(CENTER - r.apply(OFFSET), r.as_quat()) for r in axes]
    with pytest.raises(ValueError, match="independent rotation|stationary pivot"):
        fit_pivot(weak, sweep(1))
    shifted = sweep(2)
    shifted[:, :3, 3] += [0.05, 0, 0]
    with pytest.raises(ValueError, match="independent validation"):
        fit_pivot(sweep(1), shifted)
    with pytest.raises(ValueError, match="Invalid pose"):
        fit_pivot([[0] * 7] * 20, shifted)


def test_rigid_composition_registration_and_quaternion():
    source, holdout = sweep(1)[:4], sweep(2)[:3]
    offset = pose(OFFSET, Rotation.from_euler("x", 35, degrees=True).as_quat())
    rotation, diagnostics = fit_orientation(
        source, source @ offset, holdout, holdout @ offset, max_error_deg=1.0
    )
    assert rotation == pytest.approx(offset[:3, :3])
    assert diagnostics["validation_deg"]["max"] < 1e-8
    robot = pose([0.1, 0.3, -0.2], Rotation.from_euler("z", 45, degrees=True).as_quat())
    p = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float)
    q = np.array([[0.1, 0.4, 0.5], [0.2, 0.6, 0.8]])
    mapping, report = fit_registration(
        p, p @ robot[:3, :3].T + robot[:3, 3], q, q @ robot[:3, :3].T + robot[:3, 3], max_error_m=1e-5
    )
    assert mapping == pytest.approx(robot, abs=1e-10)
    assert report["rank"] == 3
    right = pose(-OFFSET)
    calibration = {
        "robot_from_world": robot.tolist(),
        "sides": {"left": {"source_from_tcp": offset.tolist()}, "right": {"source_from_tcp": right.tolist()}},
    }
    targets = bundle.absolute_targets({"14": source[0], "18": source[1]}, calibration)
    assert targets["left"] == pytest.approx(robot @ source[0] @ offset)
    assert targets["right"] == pytest.approx(robot @ source[1] @ right)
    halfway = interpolate_pose(
        pose(), pose([2, 0, 0], -Rotation.from_euler("z", 90, degrees=True).as_quat()), 0.5
    )
    assert halfway == pytest.approx(pose([1, 0, 0], Rotation.from_euler("z", 45, degrees=True).as_quat()))
    assert interval([0.0, 0.02, 0.04], 0.03, 0.04) == pytest.approx((1, 2, 0.5))
    with pytest.raises(ValueError, match="synchronized"):
        interval([0.0, 0.9], 0.3, 0.06)


def test_gripper_counts_to_signed_joint_angle():
    mapping = {
        "human_count_to_angle_deg": [[2500, 0], [1500, 50]],
        "angle_to_robot_joint_deg": [[0, 0], [50, -45]],
        "safe_robot_joint_deg": [-45, 0],
    }
    assert map_gripper(mapping, 2000) == pytest.approx((25, -22.5))
    assert map_gripper(mapping, 2500, invert=True) == (0, -45)
    assert map_gripper(mapping, 1500, invert=True) == (50, 0)
    with pytest.raises(ValueError, match="outside"):
        map_gripper(mapping, 100, invert=True)


@pytest.mark.parametrize(
    ("closed", "opened", "observed", "invert"), [(1543, 3032, 1688, False), (2591, 1159, 2463, True)]
)
def test_gripper_working_closure_preserves_the_calibrated_open_limit(closed, opened, observed, invert):
    mapping = {
        "angle_source": "nominal_cad",
        "human_count_to_angle_deg": [[closed, 0], [opened, 45]],
        "angle_to_robot_joint_deg": [[0, -45 if invert else 0], [45, 0 if invert else -45]],
        "safe_robot_joint_deg": [-45, 0],
        "working_closed_count": observed,
    }
    assert map_gripper(mapping, observed, invert=invert) == (0, 0)
    assert map_gripper(mapping, closed, invert=invert) == (0, 0)
    assert map_gripper(mapping, (observed + opened) / 2, invert=invert) == pytest.approx((22.5, -22.5))
    assert map_gripper(mapping, opened, invert=invert) == (45, -45)
    with pytest.raises(ValueError, match="outside the measured range"):
        map_gripper(mapping, 4096, invert=invert)


def test_gripper_direction_from_device_settings_is_used_in_conversion(tmp_path, monkeypatch):
    from contextlib import ExitStack

    from telegrip.mocopi.dataset import gripper_capture

    class Encoder:
        calibration_sha256 = "fake"

        def __init__(self, *_):
            pass

        def close(self):
            pass

    monkeypatch.setattr(gripper_capture, "GripperEncoder", Encoder)
    mapping = {
        "angle_source": "nominal_cad",
        "human_calibration_sha256": "fake",
        "human_count_to_angle_deg": [[1000, 0], [2000, 45]],
        "angle_to_robot_joint_deg": [[0, -45], [45, 0]],
        "safe_robot_joint_deg": [-45, 0],
    }
    assert nominal_gripper_inverted(mapping)
    assert not nominal_gripper_inverted({**mapping, "angle_source": "measured"})
    base = pose()
    wrists = {"right": base, "left": base}
    session = _raw_session(tmp_path / "raw", [wrists] * 4, wrists, active=("right",))
    calibration = {
        "world": bundle.world_context(session),
        "evidence": "fake",
        "sides": {"right": {"sensor_id": "right", "mount_id": "fixture", "gripper": mapping}},
    }
    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    device = {"port": "/dev/fake", "sensor_id": "right", "mount_id": "fixture", "motor_calibration": "motor"}
    for override, expected_deg in ((None, -4.5), (False, -40.5)):
        with ExitStack() as resources:
            sources = gripper_capture.open_gripper_sources(
                {"right": {**device, "invert": override}},
                tmp_path / "devices.json",
                resources,
                calibration=calibration,
            )
            session.meta["accessories"]["gripper_right"].update(sources["gripper_right"][2])
        samples = list(
            pipeline.synchronize(session, calibration, config, fps=30, gap=0.06, active=("right",))
        )
        assert samples[0]["grippers"]["right"]["physical_deg"] == pytest.approx(4.5)
        assert samples[0]["grippers"]["right"]["joint_deg"] == pytest.approx(expected_deg)


def test_reset_epoch_is_rejected_even_when_frame_ids_increase():
    with pytest.raises(ValueError, match="skeleton changed"):
        bundle.check_sequence([{"frame_id": 2, "stream_epoch": 1}, {"frame_id": 3, "stream_epoch": 2}])


def _raw_session(root, target, offsets, *, active=("left", "right")):
    import cv2

    root.mkdir()
    (root / "images").mkdir()
    image = np.zeros((32, 32, 3), np.uint8)
    motion, camera = [], []
    meta = {
        "schema": "dual_scorpion.mocopi.capture.v1",
        "status": "complete",
        "source": "fake",
        "task": "Synthetic reference trajectory",
        "mocopi": {
            "reference_id": "fake-epoch",
            "mode_declared": "upper_body",
            "coordinate_axes": "x_forward_y_left_z_up",
            "position_unit": "metre",
            "bone_space": "mocopi_global",
        },
        "head_pose_source": "mocopi",
        "camera": {"height": 32, "width": 32},
        "camera_frames": len(target),
        "mocopi_frames": len(target),
        "gripper_recorded": True,
        "accessories": {},
    }
    for side in active:
        key = f"gripper_{side}"
        meta["accessories"][key] = {
            "file": f"{key}.jsonl",
            "frames": len(target),
            "calibration_sha256": "fake",
            "sensor_id": side,
            "mount_id": "fixture",
        }
        (root / f"{key}.jsonl").write_text(
            "".join(
                json.dumps({"timestamp_s": i / 30, "count": 1100 + i * (10 if side == "left" else 20)}) + "\n"
                for i in range(len(target))
            )
        )
    for i, pair in enumerate(target):
        bone = {
            "0": pose().tolist(),
            "10": pose().tolist(),
            "12": pose([0, 0.2, 1]).tolist(),
            "13": pose([0.1, 0.3, 1]).tolist(),
            "16": pose([0, -0.2, 1]).tolist(),
            "17": pose([0.2, -0.3, 1]).tolist(),
        }
        for side, index in (("left", "14"), ("right", "18")):
            bone[index] = (pair[side] @ inverse(offsets[side])).tolist()
        motion.append({"timestamp_s": i / 30, "frame_id": i, "bones": bone})
        rel = f"images/{i}.jpg"
        assert cv2.imwrite(str(root / rel), image)
        camera.append({"timestamp_s": i / 30, "frame_id": i, "file": rel})
    for name, rows in (("mocopi", motion), ("camera", camera)):
        (root / f"{name}.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
    (root / "session.json").write_text(json.dumps(meta))
    return Session(root)


def test_mocopi_gap_allowance_does_not_relax_encoder_synchronization(tmp_path):
    from telegrip.mocopi.dataset.gripper_quality import sync_failure_message, sync_report

    base = pose()
    wrists = {"right": base, "left": base}
    session = _raw_session(tmp_path / "raw", [wrists] * 10, wrists, active=("right",))
    indices = [0, 1, 2, 5, 6, 7, 8, 9]
    session.motion_times = session.motion_times[indices]
    session.motion = [session.motion[index] for index in indices]
    strict = sync_report(session, 30)
    assert not strict["pose"]["mocopi"]["passes"]
    assert "mocopi" in sync_failure_message(strict)
    assert sync_report(session, 30, mocopi_gap_s=0.15)["passes"]

    path = session.root / "gripper_right.jsonl"
    lines = path.read_text().splitlines()
    path.write_text("".join(lines[index] + "\n" for index in indices))
    session.meta["accessories"]["gripper_right"]["frames"] = len(indices)
    allowed = sync_report(session, 30, mocopi_gap_s=0.15)
    assert allowed["pose"]["mocopi"]["passes"]
    assert not allowed["encoder"]["gripper_right"]["passes"]
    assert "gripper_right" in sync_failure_message(allowed)


def _synthetic_recipe(tmp_path, config, demo, offset):
    epoch = bundle.world_context(demo)
    fixture = np.array([0.005, 0.0, 0.02])
    captures = []
    for label, shift in (("fit", 0.0), ("validation", 0.4)):
        tcp_frames = []
        for t in np.linspace(shift, 2 * np.pi + shift, 60):
            r = Rotation.from_rotvec([0.4 * np.sin(t), 0.5 * np.cos(t), 0.4 * np.sin(2 * t)])
            tcp_frames.append(
                {
                    side: pose(
                        CENTER + i * 0.05 - r.apply(matrix[:3, 3] + matrix[:3, :3] @ fixture), r.as_quat()
                    )
                    @ matrix
                    for i, (side, matrix) in enumerate(offset.items())
                }
            )
        captures.append(_raw_session(tmp_path / label, tcp_frames, offset))
    sides = {}
    for side, transform in offset.items():
        orientation = []
        bone = pipeline.BONES[side]
        for capture in captures:
            measured = []
            for i in (0, 15, 30, 45):
                source = np.asarray(capture.motion[i]["bones"][bone])
                measured.append(
                    {"source_pose": source.tolist(), "world_tcp_pose": (source @ transform).tolist()}
                )
            orientation.append(measured)
        sides[side] = {
            "sensor_id": side,
            "mount_id": "fixture",
            "fixture_tcp_evidence": "synthetic keyed fixture",
            "tcp_to_fixture_point_m": fixture.tolist(),
            "pivot": {"fit_session": "fit", "validation_session": "validation"},
            "orientation": {"fit": orientation[0], "validation": orientation[1], "max_error_deg": 1.0},
            "gripper": {
                "human_calibration_sha256": "fake",
                "measurement_basis": "synthetic",
                "human_count_to_angle_deg": [[1000, 0], [2000, 45]],
                "angle_to_robot_joint_deg": [[0, 0], [45, -10]],
                "safe_robot_joint_deg": [-10, 0],
                "validation": [[1250, 11.25, -2.5], [1750, 33.75, -7.5]],
                "validation_max_deg": 0.1,
            },
        }

    def points(values):
        return [
            {
                "side": "left",
                "source_pose": (pose(point) @ inverse(offset["left"])).tolist(),
                "robot_point_m": list(point),
            }
            for point in values
        ]

    path = tmp_path / "recipe.json"
    bundle.write_new_json(
        path,
        {
            "world": epoch,
            "evidence": "fake",
            "sides": sides,
            "registration": {
                "fit": points([(0.1, 0, 0), (0.2, 0, 0), (0.1, 0.1, 0), (0.2, 0.1, 0.05)]),
                "validation": points([(0.15, 0.04, 0), (0.12, 0.02, 0.06)]),
                "max_error_m": 0.001,
            },
        },
    )
    return bundle.build_calibration(config, path, tmp_path / "calibration.json")


def test_end_to_end_absolute_dataset_and_replay(tmp_path, monkeypatch):
    pytest.importorskip("mujoco")
    pytest.importorskip("av")
    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    sim = FullMujocoSimulation(
        {**config["robot"], "fixed_gripper_tcp": True, "start_pose": "neutral"}, gui=False
    )
    offset = {
        side: pose((i * 0.01, -0.03, 0.08), Rotation.from_euler("z", i * 25, degrees=True).as_quat())
        for i, side in enumerate(("left", "right"), 1)
    }
    targets = []
    for i in range(4):
        frame = {}
        for side, arm in sim.arms.items():
            joints = arm.last_valid_target.copy()
            joints[0] += i * 0.65
            pos, q = arm.solver.fk_solver.compute(joints)
            frame[side] = pose(pos, q)
        targets.append(frame)
    first = {s: sim.arms[s].last_valid_target.copy() for s in ("left", "right")}
    a = pipeline._preview_angles(sim, first)
    for joints in first.values():
        joints[7] = -10
    b = pipeline._preview_angles(sim, first)
    assert all(np.allclose(a[side], b[side]) for side in a)
    sim.close()

    session = _raw_session(tmp_path / "raw", targets, offset)
    calibration = _synthetic_recipe(tmp_path, config, session, offset)
    for side, transform in offset.items():
        assert np.asarray(calibration["sides"][side]["source_from_tcp"]) == pytest.approx(transform, abs=1e-8)
    calib = tmp_path / "calibration.json"
    reference = tmp_path / "check.json"
    bundle.write_new_json(
        reference,
        {
            "mocopi_sha256": bundle.digest(session.root / "mocopi.jsonl"),
            "points": [
                {"side": side, "timestamp_s": i / 30, "robot_point_m": targets[i][side][:3, 3].tolist()}
                for i, side in ((0, "left"), (0, "right"), (3, "left"))
            ],
        },
    )
    reports, output = tmp_path / "reports", tmp_path / "dataset"
    pipeline.run(
        config,
        session.root,
        calib,
        reports,
        fps=30,
        gap=0.06,
        reference=reference,
        start=None,
        end=None,
        obstacles=None,
        output=output,
        repo_id="local/hg-test",
    )
    assert pipeline.verify_dataset(output)["frames"] == 3
    plan = pipeline.load_plan(reports / "hand-6dof.plan.json", config)
    assert json.loads(json.dumps(pipeline.replay(config, plan)))["success"] is True
    _check_offline_preflight(config, plan, calibration, tmp_path, monkeypatch)
    assert plan["frames"][-1]["arms"]["left"]["target_pose"][:3] == pytest.approx(targets[-1]["left"][:3, 3])
    assert (
        plan["frames"][-1]["arms"]["left"]["joint_deg"][7]
        != plan["frames"][-1]["arms"]["right"]["joint_deg"][7]
    )
    compare_dir = tmp_path / "comparison"
    comparison = pipeline.run(
        config,
        session.root,
        calib,
        compare_dir,
        fps=30,
        gap=0.06,
        reference=reference,
        start=None,
        end=None,
        obstacles=None,
        compare=True,
    )
    assert tuple(comparison) == (*pipeline.IK_MODES, pipeline.COLLISION_IK)
    for mode in comparison:
        compared = pipeline.load_plan(compare_dir / f"{mode}.plan.json", config)
        assert (
            compared["frames"][-1]["arms"]["left"]["target_pose"]
            == plan["frames"][-1]["arms"]["left"]["target_pose"]
        )
    _check_followup(config, calibration, offset, targets, session, plan, output, tmp_path)
    calibration["status"] = "failed"
    invalid = tmp_path / "invalid.json"
    bundle.write_new_json(invalid, calibration)
    with pytest.raises(ValueError, match="Unvalidated"):
        bundle.load_calibration(invalid, config)


def _check_followup(config, calibration, offsets, targets, session, plan, dataset, tmp):
    from telegrip.mocopi.dataset.cube_trial import simulate
    from telegrip.mocopi.dataset.gripper_hardware import dataset_trajectory
    from telegrip.mocopi.dataset.gripper_quality import rigid_check, sync_report

    times, commands, evidence = dataset_trajectory(dataset, plan)
    assert evidence["first_action_time_s"] == pytest.approx(1 / 30)
    assert times[-1] == pytest.approx(3 / 30)
    assert commands[-1, 15] == pytest.approx(plan["frames"][-1]["arms"]["left"]["joint_deg"][7])
    with pytest.raises(ValueError, match="provenance"):
        dataset_trajectory(dataset, {**plan, "fps": 15})
    assert sync_report(session, 30)["passes"]
    assert not sync_report(session, 120)["passes"]
    independent = _raw_session(tmp / "independent", targets[1:] + targets[:1], offsets)
    conditions = []
    for name, raw, measured in (
        ("neutral", session, targets),
        ("changed grip", independent, targets[1:] + targets[:1]),
    ):
        conditions.append(
            {
                "name": name,
                "session": raw.root.name,
                "mocopi_sha256": bundle.digest(raw.root / "mocopi.jsonl"),
                "side": "left",
                "sensor_id": "left",
                "mount_id": "fixture",
                "measurement_basis": "synthetic independent pose",
                "poses": [
                    {
                        "timestamp_s": i / 30,
                        "world_tcp_pose": target["left"].tolist(),
                        "robot_point_m": target["left"][:3, 3].tolist(),
                    }
                    for i, target in enumerate(measured)
                ],
            }
        )
    payload = {"max_position_m": 0.006, "max_orientation_deg": 1, "conditions": conditions}
    checks = tmp / "rigidity.json"
    bundle.write_new_json(checks, payload)
    assert rigid_check(config, calibration, checks)["passes"]
    conditions[1]["poses"][0]["world_tcp_pose"][0][3] += 0.02
    moved = tmp / "rigidity-changed.json"
    bundle.write_new_json(moved, payload)
    assert not rigid_check(config, calibration, moved)["passes"]

    table = {"name": "table", "center_m": [0.65, 0.65, 0.01], "half_size_m": [0.17, 0.17, 0.01]}
    obstacles = tmp / "table.json"
    bundle.write_new_json(obstacles, {"schema": "dual_scorpion.mocopi.obstacles.v1", "obstacles": [table]})
    recipe = json.loads((tmp / "recipe.json").read_text())
    recipe["sides"].pop("right")
    single_recipe, single_calib = tmp / "single-recipe.json", tmp / "single-calibration.json"
    bundle.write_new_json(single_recipe, recipe)
    assert set(bundle.build_calibration(config, single_recipe, single_calib)["sides"]) == {"left"}
    points = [(0.17, 0.04, 0.05), (0.20, 0.03, 0.07), (0.16, 0.07, 0.06)]
    reference_frames = [{"left": pose(point), "right": targets[0]["right"]} for point in points]
    single_raw = _raw_session(tmp / "single-raw", reference_frames + targets, offsets, active=("left",))
    single_reference = tmp / "single-reference.json"
    bundle.write_new_json(
        single_reference,
        {
            "mocopi_sha256": bundle.digest(single_raw.root / "mocopi.jsonl"),
            "points": [
                {"side": "left", "timestamp_s": i / 30, "robot_point_m": point}
                for i, point in enumerate(points)
            ],
        },
    )
    pipeline.run(
        config,
        single_raw.root,
        single_calib,
        tmp / "single-report",
        fps=30,
        gap=0.06,
        reference=single_reference,
        start=len(points) / 30,
        end=(len(points) + len(targets) - 1) / 30,
        obstacles=obstacles,
        side="left",
        park=[0] * 8,
        output=tmp / "single-dataset",
        repo_id="local/single",
        mode=pipeline.COLLISION_IK,
    )
    single = pipeline.load_plan(tmp / "single-report/collision-aware.plan.json", config)
    assert single["active_sides"] == ["left"]
    assert all(row["arms"]["right"]["joint_deg"] == [0] * 8 for row in single["frames"])
    assert pipeline.verify_dataset(tmp / "single-dataset")["frames"] == 3
    profile = tmp / "cube.json"
    bundle.write_new_json(
        profile,
        {
            "table_name": "table",
            "cube_start_xy_m": [0.65, 0.65],
            "cube_goal_xy_m": [0.7, 0.65],
            "cube_size_m": 0.03,
            "cube_mass_kg": 0.02,
            "surface_friction": 0.5,
            "lift_height_m": 0.03,
            "placement_tolerance_m": 0.015,
            "settle_s": 0.2,
        },
    )
    cube = simulate(config, single, profile, tmp / "cube-result")
    assert cube["stable_release_on_table"] is True
    assert cube["grasp_success"] is False and cube["place_success"] is False
    assert cube["peak_cube_contact_normal_force_n"] > 0


def _check_offline_preflight(config, plan, calibration, tmp_path, monkeypatch):
    from telegrip.mocopi.dataset import hardware_dataset, real

    # Stub file-calibrated robot metadata only. The MuJoCo replay and interval
    # geometry checks still run against the actual model.
    monkeypatch.setattr(real, "arm_and_gripper_follower", lambda *args: object())
    monkeypatch.setattr(
        hardware_dataset,
        "load_mapping",
        lambda path: {
            "document": {
                "sides": {side: {"sign": [1] * 7, "offset_deg": [0] * 7} for side in ("left", "right")}
            }
        },
    )
    monkeypatch.setattr(
        hardware_dataset,
        "validate_mapping_for_robot",
        lambda *args, **kwargs: {
            "verification_status": hardware_dataset.PHYSICALLY_VERIFIED,
            "calibration_sha256": "mock",
        },
    )
    monkeypatch.setattr(hardware_dataset, "motor_pose_limit_violations", lambda *args, **kwargs: [])
    limits = tmp_path / "mock-limits.json"
    bundle.write_new_json(
        limits,
        {
            "calibration_sha256": "mock",
            "sides": {
                side: {
                    "measurement_basis": "synthetic test",
                    "cad_deg_to_follower_percent": [[-10, 100], [0, 0]],
                    "safe_percent": [0, 100],
                }
                for side in ("left", "right")
            },
        },
    )
    with pytest.raises(ValueError, match="validated real calibration"):
        pipeline.preflight(
            config, plan, calibration, "mock", "mock", None, limits, speed_deg_s=100, gripper_speed_s=100
        )
    accepted = {
        **plan,
        "evidence": "real",
        "obstacles": [{"name": "test-box", "center_m": [3, 3, 3], "half_size_m": [0.1, 0.1, 0.1]}],
    }
    result = pipeline.preflight(
        config,
        accepted,
        {**calibration, "evidence": "real"},
        "mock",
        "mock",
        None,
        limits,
        speed_deg_s=100,
        gripper_speed_s=100,
    )
    assert result["status"] == "offline_checks_passed"
    assert result["native_commands"][0]["left"][-1] == pytest.approx(10.0)
    assert result["hardware_execution_authorized"] is False
    rejected = pipeline.preflight(
        config,
        accepted,
        {**calibration, "evidence": "real"},
        "mock",
        "mock",
        None,
        limits,
        speed_deg_s=0.01,
        gripper_speed_s=0.01,
    )
    assert rejected["status"] == "failed" and rejected["native_commands"] is None
