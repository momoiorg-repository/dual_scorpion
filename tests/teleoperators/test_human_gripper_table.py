"""With Camera geometry, contact observability and fixture-free conversion."""

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from telegrip.mocopi.config import load_config
from telegrip.mocopi.dataset import (
    gripper_bundle as bundle,
    gripper_pipeline as pipeline,
    table_calibration as table,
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


def test_table_calibration_from_saved_encoder_endpoints(camera_config, tmp_path):
    from telegrip.mocopi.dataset.gripper_calibration import map_gripper

    _, recipe, *_ = _trial(camera_config, tmp_path)
    view = tmp_path / "view.yaml"
    bundle.write_new_json(
        view,
        {
            "mujoco_model_sha256": cad.require_model(camera_config)["mjcf"]["sha256"],
            "view_gripper_deg": {"left": {"closed": 0, "open": -10}, "right": {"closed": -45, "open": 0}},
        },
    )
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
    side["encoder_endpoints"] = {"motor_calibration": motor.name, "view_mapping": view.name}
    path, output = tmp_path / "recipe.json", tmp_path / "calibration.json"
    bundle.write_new_json(path, recipe)
    bundle.build_calibration(camera_config, path, output)
    profile = bundle.load_calibration(output, camera_config)["sides"]["left"]
    assert profile["angle_validation"]["physical_angle_verified"] is False
    assert map_gripper(profile["gripper"], 1500) == (5, -5)
    mapping, closed = table.encoder_gripper(camera_config, "right", motor, view)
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
