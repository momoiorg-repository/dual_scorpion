"""With Camera geometry, contact observability and fixture-free conversion."""

import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from telegrip.mocopi.config import load_config
from telegrip.mocopi.dataset import (
    gripper_bundle as bundle,
    gripper_pipeline as pipeline,
    table_calibration as table,
    table_wizard,
    with_camera_cad as cad,
)
from telegrip.mocopi.dataset.gripper_quality import rigid_check
from telegrip.mocopi.full_mujoco import FullMujocoSimulation
from telegrip.mocopi.geometry import inverse, pose

from tests.teleoperators.test_human_gripper_pipeline import _raw_session

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def camera_config():
    config = load_config(ROOT / "config/mocopi/tracking.yaml")
    config["robot"]["mujoco_full_model"] = str(cad.MJCF)
    return config


@pytest.fixture
def with_camera_view_mapping(camera_config, tmp_path):
    mapping = tmp_path / "view.yaml"
    bundle.write_new_json(
        mapping,
        {
            "mujoco_model_sha256": cad.require_model(camera_config)["mjcf"]["sha256"],
            "view_gripper_deg": {"left": {"closed": 0, "open": -10}, "right": {"closed": -45, "open": 0}},
        },
    )
    return mapping


@pytest.mark.parametrize("side", ["left", "right"])
def test_cad_point_and_collision_model(camera_config, side):
    pytest.importorskip("mujoco")
    report, parts = cad.cad_contact(camera_config, side, 0.0)
    assert np.asarray(report["tcp_to_contact_m"]) * 1000 == pytest.approx(
        [33.0892 if side == "left" else -33.0892, 79.8468, -16.7662], abs=0.002
    )
    assert len(report["mujoco"]["camera_collision_geoms"]) > 6
    assert report["support"]["tested_all_direction_radius_deg"] < 10
    assert report["edge_support"]["tested_all_direction_radius_deg"] >= 16
    assert report["physical_match_verified"] is False
    cloud = cad._edge_cloud(parts, np.asarray(report["tcp_to_contact_m"]))
    up, inward = (
        np.asarray(report["edge_support"][key])
        for key in ("table_up_tcp_at_center", "table_inward_tcp_at_center")
    )
    assert cad.edge_penetration(cloud, up, inward) <= 0.0006
    assert cad.edge_penetration(cloud, -up, -inward) > 0.02


def test_wrong_model_and_mesh_transform(camera_config):
    wrong = {
        "robot": {
            **camera_config["robot"],
            "mujoco_full_model": str(cad.MODEL_DIR.parent / "default/mujoco/scorpion.xml"),
        }
    }
    with pytest.raises(ValueError, match="With Camera"):
        cad.require_model(wrong)
    transform = pose([1, 2, 3], Rotation.from_euler("z", 90, degrees=True).as_quat())
    assert cad.transform_vertices([[2, 3, 4]], [0.1, 0.2, 0.3], transform)[0] == pytest.approx(
        [0.4, 2.2, 4.2]
    )
    with pytest.raises(ValueError, match="perpendicular"):
        table.tcp_rotation(np.eye(3), ["+z", "-z"])


def _trial(camera_config, work):
    contact, _ = cad.cad_contact(camera_config, "left", 0)
    p = np.asarray(contact["tcp_to_contact_m"])
    edge = contact["edge_support"]
    tcp_align = np.asarray(contact["alignment"]["tcp_from_alignment_rotation"])
    x, z = np.asarray(edge["table_inward_tcp_at_center"]), np.asarray(edge["table_up_tcp_at_center"])
    center = np.stack((x, np.cross(z, x), z))
    base_table = Rotation.from_euler("z", 29, degrees=True).as_matrix()
    origin = np.array([-0.15, 0.25, 0.12])
    robot_world = pose([0.08, -0.02, 0.04], Rotation.from_euler("xyz", [7, -12, 23], degrees=True).as_quat())
    source_tcp = pose(
        [0.021, -0.033, 0.074], Rotation.from_euler("xyz", [18, 7, -31], degrees=True).as_quat()
    )

    def base_tcp(rotation, point):
        target = np.eye(4)
        target[:3, :3], target[:3, 3] = rotation, point - rotation @ p
        return target

    def raw(name, targets):
        return _raw_session(
            work / name,
            [{"left": inverse(robot_world) @ item, "right": pose([0.20, 0.18, 0.12])} for item in targets],
            {"left": source_tcp, "right": pose()},
            active=("left",),
        )

    def sweep(name, shift):
        rot = np.linspace(0, 2 * np.pi, 85) + shift
        rotvec = np.deg2rad(np.c_[12 * np.sin(rot), 12 * np.cos(rot), 4 * np.sin(2 * rot)])
        rotations = base_table @ Rotation.from_rotvec(rotvec).as_matrix() @ center
        return raw(name, [base_tcp(r, origin) for r in rotations])

    fit, check = sweep("fit", 0), sweep("validation", 0.35)
    # Include table axes that differ from the Mocopi World and several distinct alignment rotations.
    fit_points = [
        origin + base_table @ q for q in ([0.02, 0.1, 0], [0.09, 0, 0], [0.11, 0.13, 0], [0.04, 0.19, 0])
    ]
    check_points = [origin + base_table @ q for q in ([0.16, 0.03, 0], [0.06, 0.16, 0], [0.17, 0.13, 0])]
    fit_axes = [["+y", "-x"], ["+y", "+z"], ["-z", "+x"]]
    check_axes = [["-y", "+x"], ["+y", "-z"], ["-x", "+y"]]

    def observations(name, points, labels):
        always = table.tcp_rotation(base_table, ["+y", "+z"])
        targets = [base_tcp(always, point) for point in points]
        targets.extend(
            base_tcp(table.tcp_rotation(base_table, axes) @ tcp_align.T, points[0]) for axes in labels
        )
        capture = raw(name, targets)
        position = [
            {
                "side": "left",
                "session": capture.root.name,
                "timestamp_s": i / 30,
                "robot_point_m": point.tolist(),
            }
            for i, point in enumerate(points)
        ]
        orientations = [
            {
                "session": capture.root.name,
                "timestamp_s": (len(points) + i) / 30,
                "alignment_axes_along_table_xz": axes,
            }
            for i, axes in enumerate(labels)
        ]
        return capture, position, orientations

    ob, a, fit_pose = observations("align-fit", fit_points, fit_axes)
    _, b, check_pose = observations("align-validation", check_points, check_axes)
    recipe = {
        "method": table.METHOD,
        "world": bundle.world_context(fit),
        "evidence": "fake",
        "observation_session": ob.root.name,
        "table_marks_base_m": {
            "origin": origin.tolist(),
            "x_inward": (origin + 0.2 * base_table[:, 0]).tolist(),
            "y_along": (origin + 0.2 * base_table[:, 1]).tolist(),
        },
        "registration": {"fit": a, "validation": b},
        "sides": {
            "left": {
                "sensor_id": "left",
                "mount_id": "fixture",
                "physical_contact_evidence": "synthetic model vertex",
                "pivot_fit": fit.root.name,
                "pivot_validation": check.root.name,
                "robot_closed_cad_deg": 0.0,
                "support": "edge",
                "human_closed_count": 1000,
                "orientation": {"fit": fit_pose, "validation": check_pose},
                "gripper": {
                    "human_calibration_sha256": "fake",
                    "measurement_basis": "synthetic",
                    "human_count_to_angle_deg": [[1000, 0], [2000, 45]],
                    "angle_to_robot_joint_deg": [[0, 0], [45, -10]],
                    "safe_robot_joint_deg": [-10, 0],
                    "validation": [[1200, 9, -2], [1800, 36, -8]],
                    "validation_max_deg": 0.01,
                },
            }
        },
    }
    return raw, recipe, robot_world, source_tcp, base_tcp, base_table, check_points, check_axes


def test_table_calibration_from_saved_encoder_endpoints(camera_config, tmp_path, with_camera_view_mapping):
    from telegrip.mocopi.dataset.gripper_calibration import map_gripper

    _, recipe, *_ = _trial(camera_config, tmp_path)
    motor = tmp_path / "motor.json"
    bundle.write_new_json(
        motor,
        {
            "HumanGripper_L": {"range_min": 1000, "range_max": 2000, "drive_mode": 0},
            "HumanGripper_R": {"range_min": 1100, "range_max": 2100, "drive_mode": 1},
        },
    )
    side = recipe["sides"]["left"]
    for key in ("gripper", "human_closed_count", "robot_closed_cad_deg"):
        side.pop(key)
    side["encoder_endpoints"] = {"motor_calibration": motor.name, "view_mapping": with_camera_view_mapping.name}
    path, output = tmp_path / "recipe.json", tmp_path / "calibration.json"
    bundle.write_new_json(path, recipe)
    bundle.build_calibration(camera_config, path, output)
    profile = bundle.load_calibration(output, camera_config)["sides"]["left"]
    assert profile["angle_validation"]["physical_angle_verified"] is False
    assert map_gripper(profile["gripper"], 1500) == (5, -5)
    mapping, closed = table.encoder_gripper(camera_config, "right", motor, with_camera_view_mapping)
    assert closed == 2100 and map_gripper(mapping, closed) == (0, -45)
    assert map_gripper(mapping, 1100) == (45, 0)


def test_table_contact_calibration_through_five_modes(camera_config, tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("av")
    raw, recipe, robot_world, source_tcp, base_tcp, basis, points, axes = _trial(camera_config, tmp_path)
    settings, result = tmp_path / "recipe.json", tmp_path / "calibration.json"
    bundle.write_new_json(settings, recipe)
    calibration = bundle.build_calibration(camera_config, settings, result, report_dir=tmp_path / "plots")
    assert np.asarray(calibration["robot_from_world"]) == pytest.approx(robot_world, abs=1e-8)
    assert np.asarray(calibration["sides"]["left"]["source_from_tcp"]) == pytest.approx(source_tcp, abs=1e-8)
    assert bundle.load_calibration(result, camera_config) == calibration
    assert (tmp_path / "plots/left-pivot.png").is_file()

    sim = FullMujocoSimulation(
        {**camera_config["robot"], "start_pose": "neutral", "fixed_gripper_tcp": True}, gui=False
    )
    try:
        fk = sim.arms["left"].solver.fk_solver
        targets = [pose(*fk.compute([0.12 * i, 0, 0, 0, 0, 0, 0])) for i in range(5)]
    finally:
        sim.close()
    reference_targets = [base_tcp(table.tcp_rotation(basis, axes[i]), xyz) for i, xyz in enumerate(points)]
    demonstration = raw("demo", reference_targets + targets)
    ref = tmp_path / "reference.json"
    reference = {
        "point_kind": "contact",
        "mocopi_sha256": bundle.digest(demonstration.root / "mocopi.jsonl"),
        "points": [
            {"side": "left", "timestamp_s": i / 30, "robot_point_m": xyz.tolist()}
            for i, xyz in enumerate(points)
        ],
    }
    bundle.write_new_json(ref, reference)
    wrong = tmp_path / "wrong.json"
    bundle.write_new_json(wrong, {**reference, "point_kind": "tcp"})
    with pytest.raises(ValueError, match="point_kind"):
        pipeline._verify_reference(demonstration, calibration, wrong, camera_config)
    phases = tmp_path / "phases.json"
    bundle.write_new_json(
        phases,
        {
            name: [i / 30 - 0.0001, i / 30 + 0.0001]
            for name, i in (("pre_grasp", 4), ("grasp", 5), ("lift", 6))
        },
    )
    options = {
        "fps": 30,
        "gap": 0.06,
        "reference": ref,
        "start": 3 / 30,
        "end": 7 / 30,
        "obstacles": None,
        "side": "left",
        "park": [0] * 8,
        "phases_path": phases,
    }
    comparison = pipeline.run(
        camera_config, demonstration.root, result, tmp_path / "compare", compare=True, **options
    )
    assert set(comparison) == {*pipeline.IK_MODES, pipeline.COLLISION_IK}
    for mode in comparison:
        assert "minimum_collision_distance_m" in comparison[mode]
        assert comparison[mode]["phases"]["grasp"]["frames"] == 1
        seq = pipeline.load_plan(tmp_path / f"compare/{mode}.plan.json", camera_config)
        assert seq["model_provenance"]["mjcf"]["path"].endswith("with_camera/mujoco/scorpion.xml")
        r = seq["frames"][3]["arms"]["left"]
        assert r["target_pose"][:3] == pytest.approx(targets[3][:3, 3], abs=1e-8)
        assert all(frame["arms"]["right"]["joint_deg"] == [0] * 8 for frame in seq["frames"])
    pipeline.run(
        camera_config,
        demonstration.root,
        result,
        tmp_path / "reports",
        output=tmp_path / "dataset",
        repo_id="local/table-test",
        mode=pipeline.COLLISION_IK,
        **options,
    )
    assert pipeline.verify_dataset(tmp_path / "dataset")["frames"] == 4
    plan = pipeline.load_plan(tmp_path / "reports/collision-aware.plan.json", camera_config)
    assert pipeline.replay(camera_config, plan)["success"]
    conditions = []
    for name, xyz in (("grip", points), ("remount", [p + 0.01 for p in points])):
        targets = [base_tcp(table.tcp_rotation(basis, k), p) for k, p in zip(axes, xyz, strict=True)]
        data = raw(name, targets)
        conditions.append(
            {
                "name": name,
                "side": "left",
                "session": name,
                "measurement_basis": "independent synthetic table marks",
                "sensor_id": "left",
                "mount_id": "fixture",
                "mocopi_sha256": bundle.digest(data.root / "mocopi.jsonl"),
                "poses": [
                    {"timestamp_s": i / 30, "tcp_axes_along_table_xz": k, "robot_point_m": p.tolist()}
                    for i, (k, p) in enumerate(zip(axes, xyz, strict=True))
                ],
            }
        )
    measurements = tmp_path / "rigidity.json"
    bundle.write_new_json(
        measurements, {"max_position_m": 0.005, "max_orientation_deg": 3, "conditions": conditions}
    )
    assert rigid_check(camera_config, calibration, measurements)["passes"]


def test_table_rejects_one_axis_and_moving_point():
    offset = [0.04, -0.03, 0.08]
    t = np.linspace(0, 2 * np.pi, 66)
    r = Rotation.from_rotvec(np.c_[0.25 * np.sin(t), 0.23 * np.cos(t), 0.12 * np.sin(2 * t)])
    a = [pose(-q.apply(offset), q.as_quat()) for q in r]
    with pytest.raises(ValueError, match="stationary pivot|rotation axes|independent validation"):
        one = Rotation.from_euler("z", t[:, None])
        table.fit_contact([pose(-q.apply(offset), q.as_quat()) for q in one], a, 0.005)
    slipped = np.asarray(a).copy()
    slipped[40:, 0, 3] += 0.018
    with pytest.raises(ValueError, match="validation|slip"):
        table.fit_contact(a, slipped, 0.005)


@pytest.mark.parametrize("one_axis", [False, True])
def test_table_pivot_reports_why_stationary_consensus_failed(camera_config, tmp_path, one_axis):
    offset = np.array([0.04, -0.03, 0.08])
    t = np.linspace(0, 2 * np.pi, 66)
    multiaxis = Rotation.from_rotvec(np.c_[0.25 * np.sin(t), 0.23 * np.cos(t), 0.12 * np.sin(2 * t)])
    fit_rot = (
        Rotation.from_rotvec(np.c_[0.24 * np.sin(t), np.zeros_like(t), np.zeros_like(t)])
        if one_axis
        else multiaxis
    )

    def capture(name, rotations, move):
        wrists = np.stack([pose(-rotation.apply(offset), rotation.as_quat()) for rotation in rotations])
        if move:
            wrists[1::2, 0, 3] += 0.065
        return _raw_session(
            tmp_path / name,
            [{"left": pose(), "right": wrist} for wrist in wrists],
            {"left": pose(), "right": pose()},
            active=(),
        )

    fit = capture("fit", fit_rot, move=not one_axis)
    check = capture("validation", multiaxis, move=False)
    output = tmp_path / "report"
    with pytest.raises(ValueError, match="1本目の回転" if one_axis else "支点の周り 5 mm"):
        table_wizard.pivot_preview(camera_config, fit.root, check.root, "right", 0.005, output=output)
    failure = json.loads((output / "pivot.json").read_text())
    diagnostics = failure["diagnostics"]
    assert failure["status"] == "failed"
    assert diagnostics["well_conditioned_fit"] is not one_axis
    assert diagnostics["fit_inliers"] < diagnostics["required_fit_inliers"]
    assert diagnostics["inlier_threshold_m"] == 0.005
    assert (diagnostics["fit_second_axis_deg"] < 4) is one_axis
    assert diagnostics["validation_second_axis_deg"] > 4


def test_stationary_measured_tcp_calibration_recovers_transforms_without_pivot(
    camera_config, tmp_path, with_camera_view_mapping
):
    from telegrip.mocopi.dataset import capture

    side = "right"
    closed, _, _ = cad.view_gripper_endpoints(camera_config, side, with_camera_view_mapping)
    contact, _ = cad.cad_contact(camera_config, side, closed)
    p_tcp_contact = np.asarray(contact["tcp_to_contact_m"])
    tcp_align = np.asarray(contact["alignment"]["tcp_from_alignment_rotation"])

    base_table = table.table_axes(
        {"origin": [0.05, 0.15, 0.0], "x_inward": [0.05, 0.30, 0.0], "y_along": [-0.15, 0.15, 0.0]}
    )
    robot_world = pose([0.12, -0.05, 0.03], Rotation.from_euler("xyz", [5, -8, 17], degrees=True).as_quat())
    r_wt = Rotation.from_euler("xyz", [14, -19, 27], degrees=True).as_matrix()
    wrist_to_tcp_in_tcp = np.array([0.005, 0.072, -0.004])
    source_tcp = np.eye(4)
    source_tcp[:3, :3] = r_wt
    source_tcp[:3, 3] = r_wt @ wrist_to_tcp_in_tcp

    def wrist_for_contact(base_rot, base_point):
        base_tcp = np.eye(4)
        base_tcp[:3, :3] = base_rot
        base_tcp[:3, 3] = base_point - base_rot @ p_tcp_contact
        return inverse(robot_world) @ base_tcp @ inverse(source_tcp)

    def write_motion_only(directory, wrists, frame_start):
        directory.mkdir(parents=True, exist_ok=False)
        with (directory / "mocopi.jsonl").open("w", encoding="utf-8") as handle:
            for idx, wrist in enumerate(wrists):
                bones = {str(bone): np.eye(4).tolist() for bone in capture.REQUIRED_BONES}
                bones["18"] = wrist.tolist()
                handle.write(
                    json.dumps(
                        {"timestamp_s": idx * 0.05, "frame_id": frame_start + idx, "stream_epoch": 1, "bones": bones}
                    )
                    + "\n"
                )
        meta = {
            "schema": capture.SCHEMA,
            "status": "complete",
            "source": "fake",
            "task": directory.name,
            "head_pose_source": "mocopi",
            "head_calibration_sha256": None,
            "camera_frames": 0,
            "mocopi_frames": len(wrists),
            "mocopi": {
                "mode_declared": "upper_body",
                "timestamp": "pc_monotonic_udp_receive_plus_offset",
                "timestamp_offset_s": 0.0,
                "coordinate_axes": "x_forward_y_left_z_up",
                "position_unit": "metre",
                "quaternion_order": "xyzw",
                "bone_space": "mocopi_global",
                "reference_id": "stationary-test-ref",
            },
        }
        (directory / "session.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

    fit_points = [np.array([0.05, 0.15, 0.0]), np.array([0.05, 0.30, 0.0]), np.array([-0.15, 0.15, 0.0])]
    val_points = [np.array([-0.15, 0.30, 0.0]), np.array([-0.05, 0.225, 0.0])]
    # Deliberately vary wrist orientation across touch points to test alternating convergence!
    touch_rots = [
        table.tcp_rotation(base_table, ["+y", "+x"]) @ tcp_align.T,
        table.tcp_rotation(base_table, ["+y", "+x"]) @ Rotation.from_euler("xyz", [8, -6, 12], degrees=True).as_matrix() @ tcp_align.T,
        table.tcp_rotation(base_table, ["+y", "+x"]) @ Rotation.from_euler("xyz", [-7, 9, -10], degrees=True).as_matrix() @ tcp_align.T,
    ]
    fit_ori_axes = [["+y", "+x"], ["-z", "+x"]]
    val_ori_axes = [["+y", "+x"]]

    fit_wrists = [wrist_for_contact(r, pt) for r, pt in zip(touch_rots, fit_points, strict=True)] + [
        wrist_for_contact(table.tcp_rotation(base_table, axes) @ tcp_align.T, fit_points[0]) for axes in fit_ori_axes
    ]
    val_wrists = [wrist_for_contact(touch_rots[0], pt) for pt in val_points] + [
        wrist_for_contact(table.tcp_rotation(base_table, axes) @ tcp_align.T, val_points[0]) for axes in val_ori_axes
    ]
    write_motion_only(tmp_path / "raw-fit", fit_wrists, 10)
    write_motion_only(tmp_path / "raw-val", val_wrists, 100)

    motor = tmp_path / "HumanGripper_R.json"
    bundle.write_new_json(motor, {"HumanGripper_R": {"range_min": 1100, "range_max": 2500, "drive_mode": 1}})
    recipe = {
        "method": table.METHOD,
        "world": {
            "reference_id": "stationary-test-ref",
            "source": "mocopi",
            "head_calibration_sha256": None,
            "tracking_mode": "upper_body",
        },
        "evidence": "fake",
        "max_registration_m": 0.04,
        "max_orientation_deg": 20.0,
        "observation_session": "raw-fit",
        "table_marks_base_m": {
            "origin": [0.05, 0.15, 0.0],
            "x_inward": [0.05, 0.30, 0.0],
            "y_along": [-0.15, 0.15, 0.0],
        },
        "registration": {
            "fit": [
                {"side": side, "session": "raw-fit", "timestamp_s": i * 0.05, "robot_point_m": pt.tolist()}
                for i, pt in enumerate(fit_points)
            ],
            "validation": [
                {"side": side, "session": "raw-val", "timestamp_s": i * 0.05, "robot_point_m": pt.tolist()}
                for i, pt in enumerate(val_points)
            ],
        },
        "sides": {
            side: {
                "sensor_id": "mocopi-right-wrist",
                "mount_id": "wrist-strap",
                "physical_contact_evidence": "stationary contact marks",
                "wrist_to_tcp_in_tcp_m": wrist_to_tcp_in_tcp.tolist(),
                "orientation": {
                    "fit": [
                        {
                            "session": "raw-fit",
                            "timestamp_s": (len(fit_points) + i) * 0.05,
                            "alignment_axes_along_table_xz": axes,
                        }
                        for i, axes in enumerate(fit_ori_axes)
                    ],
                    "validation": [
                        {
                            "session": "raw-val",
                            "timestamp_s": (len(val_points) + i) * 0.05,
                            "alignment_axes_along_table_xz": axes,
                        }
                        for i, axes in enumerate(val_ori_axes)
                    ],
                },
                "encoder_endpoints": {
                    "motor_calibration": motor.name,
                    "view_mapping": with_camera_view_mapping.name,
                },
            }
        },
    }
    recipe_path = tmp_path / "recipe.json"
    cal_path = tmp_path / "calibration.json"
    bundle.write_new_json(recipe_path, recipe)
    calibration = bundle.build_calibration(camera_config, recipe_path, cal_path)
    assert np.asarray(calibration["robot_from_world"]) == pytest.approx(robot_world, abs=1e-7)
    assert np.asarray(calibration["sides"][side]["source_from_tcp"]) == pytest.approx(source_tcp, abs=1e-7)
    assert calibration["sides"][side]["pivot"]["mode"] == "measured_tcp"
    assert calibration["registration"]["threshold_m"] == 0.04
    loaded = bundle.load_calibration(cal_path, camera_config)
    assert loaded == calibration
    # Verify reference_position recovers exact validation contact point.
    ref_pos = pipeline.reference_position({"18": val_wrists[0]}, loaded, side)
    assert ref_pos == pytest.approx(val_points[0], abs=1e-7)


def test_mocopi_pivot_mode_compensates_spine_sway_and_rejects_bad_sweeps(camera_config, tmp_path):
    from telegrip.mocopi.dataset.gripper_calibration import MOCOPI_PIVOT_CONTACT_M

    rng = np.random.default_rng(7)
    offset = np.array([-0.045, 0.030, -0.075])
    t = np.linspace(0, 2 * np.pi, 120)

    def make_take(name, rotations, *, anchor_shift=np.zeros(3), slip=False):
        chest_sway = np.c_[0.040 * np.sin(t), 0.030 * np.cos(1.3 * t), 0.010 * np.sin(2 * t)]
        wrists = []
        for idx, rot in enumerate(rotations):
            noise = rng.normal(0.0, 0.008, size=3)
            drift = np.array([0.14 * (idx / len(rotations)), 0.0, 0.0]) if slip else np.zeros(3)
            pos = anchor_shift + chest_sway[idx] + drift + noise - rot.apply(offset)
            wrists.append(pose(pos, rot.as_quat()))
        session = _raw_session(
            tmp_path / name,
            [{"left": pose(), "right": w} for w in wrists],
            {"left": pose(), "right": pose()},
            active=(),
        )
        # Inject bone 7 (chest) trajectory into mocopi.jsonl like real Mocopi upper_body recordings.
        mocopi_path = session.root / "mocopi.jsonl"
        lines = []
        for idx, raw_line in enumerate(mocopi_path.read_text(encoding="utf-8").splitlines()):
            row = json.loads(raw_line)
            row["bones"]["7"] = pose(np.array([0.0, 0.0, 1.3]) + chest_sway[idx]).tolist()
            lines.append(json.dumps(row))
        mocopi_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        return session

    multiaxis_a = Rotation.from_rotvec(np.c_[0.22 * np.sin(t), 0.14 * np.cos(t), 0.05 * np.sin(2 * t)])
    multiaxis_b = Rotation.from_rotvec(np.c_[0.20 * np.sin(t + 0.5), 0.15 * np.cos(t + 0.5), 0.06 * np.sin(2 * t)])
    one_axis = Rotation.from_rotvec(np.c_[0.24 * np.sin(t), np.zeros_like(t), np.zeros_like(t)])

    fit = make_take("fit", multiaxis_a)
    val = make_take("val", multiaxis_b, anchor_shift=np.array([0.09, -0.04, 0.02]))
    flat = make_take("one-axis", one_axis)
    slipped = make_take("slipped", multiaxis_a, slip=True)

    # Strict 5 mm mode rejects the realistic Mocopi sway + noise + inter-take shift.
    with pytest.raises(ValueError):
        table_wizard.pivot_preview(camera_config, fit.root, val.root, "right", 0.005, output=tmp_path / "strict")

    # Mocopi mode compensates chest sway, regularizes, validates dispersion/repeatability, and passes.
    report = table_wizard.pivot_preview(
        camera_config,
        fit.root,
        val.root,
        "right",
        MOCOPI_PIVOT_CONTACT_M,
        output=tmp_path / "mocopi",
        pivot_mode="mocopi",
    )
    assert report["status"] == "contact_only"
    assert report["pivot_mode"] == "mocopi"
    assert report["spine_compensated"] is True
    assert (tmp_path / "mocopi/pivot.png").is_file()
    assert np.linalg.norm(np.asarray(report["offset_m"]) - offset) < 0.035
    assert report["repeatability_m"] < MOCOPI_PIVOT_CONTACT_M

    # Bad takes (1-axis or slipping contact) are still rejected in Mocopi mode.
    with pytest.raises(ValueError, match="second rotation axis"):
        table_wizard.pivot_preview(
            camera_config, flat.root, val.root, "right", MOCOPI_PIVOT_CONTACT_M, output=tmp_path / "bad-1axis", pivot_mode="mocopi"
        )
    with pytest.raises(ValueError, match="支点の周り|validation|drift|slip"):
        table_wizard.pivot_preview(
            camera_config, slipped.root, val.root, "right", MOCOPI_PIVOT_CONTACT_M, output=tmp_path / "bad-slip", pivot_mode="mocopi"
        )


def test_mocopi_pivot_mode_full_table_calibration_builds_valid_bundle(camera_config, tmp_path):
    _, recipe, robot_world, source_tcp, *_ = _trial(camera_config, tmp_path)
    recipe["pivot_mode"] = "mocopi"
    # Shift pivot validation capture by 80 mm in Mocopi world to simulate inter-take body shift.
    val_path = tmp_path / recipe["sides"]["left"]["pivot_validation"] / "mocopi.jsonl"
    shifted = []
    for raw_line in val_path.read_text(encoding="utf-8").splitlines():
        row = json.loads(raw_line)
        wrist = np.asarray(row["bones"]["14"], dtype=float)
        wrist[:3, 3] += np.array([0.07, -0.04, 0.01])
        row["bones"]["14"] = wrist.tolist()
        row["bones"]["7"] = pose([0.0, 0.0, 1.3]).tolist()
        shifted.append(json.dumps(row))
    val_path.write_text("\n".join(shifted) + "\n", encoding="utf-8")

    recipe_path, output = tmp_path / "recipe-mocopi.json", tmp_path / "calibration-mocopi.json"
    bundle.write_new_json(recipe_path, recipe)
    calibration = bundle.build_calibration(
        camera_config, recipe_path, output, report_dir=tmp_path / "plots-mocopi"
    )
    assert calibration["sides"]["left"]["pivot"]["pivot_mode"] == "mocopi"
    assert calibration["sides"]["left"]["plane_consistency"]["status"] == "skipped_mocopi_pivot_mode"
    assert (tmp_path / "plots-mocopi/left-pivot.png").is_file()
    assert np.asarray(calibration["robot_from_world"])[:3, :3] == pytest.approx(robot_world[:3, :3], abs=1e-6)
    assert np.asarray(calibration["robot_from_world"])[:3, 3] == pytest.approx(robot_world[:3, 3], abs=0.035)
    assert np.asarray(calibration["sides"]["left"]["source_from_tcp"])[:3, :3] == pytest.approx(
        source_tcp[:3, :3], abs=1e-6
    )
    assert np.asarray(calibration["sides"]["left"]["source_from_tcp"])[:3, 3] == pytest.approx(
        source_tcp[:3, 3], abs=0.035
    )
    assert bundle.load_calibration(output, camera_config) == calibration


def test_neutral_anchor_absorbs_mocopi_yaw_and_wrist_drift():
    from telegrip.mocopi.dataset.table_calibration import NEUTRAL_POSE_ROTATIONS, NEUTRAL_TCP_BASE_M

    cal = {
        "registration": {"mode": "neutral_pose", "pose_preset": "forward_cam_up"},
        "robot_from_world": np.eye(4).tolist(),
        "sides": {
            "left": {
                "pivot": {"mode": "pivot", "offset_m": [-0.04, -0.14, -0.03]},
                "tcp_to_contact_m": [0.033, 0.080, -0.017],
                "source_from_tcp": np.eye(4).tolist(),
            },
            "right": {
                "pivot": {"mode": "pivot", "offset_m": [-0.01, 0.11, -0.03]},
                "tcp_to_contact_m": [-0.033, 0.080, -0.017],
                "source_from_tcp": np.eye(4).tolist(),
            },
        },
    }
    # Simulate a +120 deg drifted body yaw and independent drifted wrist orientations at episode start.
    body_rot = Rotation.from_euler("z", 120, degrees=True)
    bones0 = {
        "12": pose(body_rot.apply([0.0, 0.16, 1.35])),
        "16": pose(body_rot.apply([0.0, -0.16, 1.35])),
        "14": pose(body_rot.apply([0.15, 0.18, 0.88]), Rotation.from_euler("xyz", [25, -40, 15], degrees=True).as_quat()),
        "18": pose(body_rot.apply([0.12, -0.14, 0.86]), Rotation.from_euler("xyz", [-30, 50, -75], degrees=True).as_quat()),
    }
    anchor = bundle.neutral_anchor(cal, bones0)
    assert anchor is not None
    targets0 = bundle.absolute_targets(bones0, cal, anchor=anchor)
    for side in ("left", "right"):
        assert targets0[side][:3, 3] == pytest.approx(NEUTRAL_TCP_BASE_M[side], abs=1e-9)
        assert targets0[side][:3, :3] == pytest.approx(NEUTRAL_POSE_ROTATIONS["forward_cam_up"], abs=1e-9)

    # Moving the left hand +50 mm forward in the drifted body frame moves robot TCP +50 mm along robot +Y.
    bones1 = {**bones0, "14": bones0["14"].copy()}
    bones1["14"][:3, 3] += body_rot.apply([0.05, 0.0, 0.0])
    targets1 = bundle.absolute_targets(bones1, cal, anchor=anchor)
    assert targets1["left"][:3, 3] - targets0["left"][:3, 3] == pytest.approx([0.0, 0.05, 0.0], abs=1e-9)

    # Non-neutral (desk_5pt) calibrations must return None so fixed registration is untouched.
    assert bundle.neutral_anchor({**cal, "registration": {"mode": "desk_5pt"}}, bones0) is None


def test_neutral_anchor_rotates_manual_wrist_offset_into_the_current_wrist_frame():
    offset = [0.0, 0.07, 0.0]
    cal = {
        "registration": {"mode": "neutral_pose"},
        "sides": {
            "left": {
                "pivot": {"mode": "measured_tcp", "wrist_to_tcp_in_tcp_m": offset, "offset_m": [0, 0, 0.2]},
                "tcp_to_contact_m": [0.03, 0.08, 0],
            }
        },
    }
    bones = {
        "12": pose([0, 0.2, 1.3]),
        "16": pose([0, -0.2, 1.3]),
        "14": pose([0.15, 0.2, 0.9], Rotation.from_euler("x", 60, degrees=True).as_quat()),
    }
    _, wrist_from_tcp = bundle.neutral_anchor(cal, bones)["left"]
    assert wrist_from_tcp[:3, :3].T @ wrist_from_tcp[:3, 3] == pytest.approx(offset)
