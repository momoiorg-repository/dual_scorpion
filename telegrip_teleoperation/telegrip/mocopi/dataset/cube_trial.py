"""Dynamic MuJoCo cube trial using the native arm and gripper actuators."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from ..full_mujoco import SUFFIX, _add_obstacles, full_model_path
from . import gripper_bundle as bundle
from .contact_ik import contact_details
from .gripper_calibration import errors


def load_scene(active_sides, obstacles, profile):
    """Validate Cube geometry and settings before recording or simulation."""
    if len(active_sides) != 1 or active_sides[0] not in SUFFIX:
        raise ValueError("Cube evaluation requires a single-arm demonstration")
    if isinstance(profile, (str, Path)):
        try:
            profile = yaml.safe_load(Path(profile).read_text(encoding="utf-8"))
        except yaml.YAMLError as exc:
            raise ValueError(f"Invalid Cube scene YAML: {exc}") from exc
    if not isinstance(profile, dict) or not isinstance(profile.get("table_name"), str):
        raise ValueError("Cube scene must specify the workcell obstacle in table_name")
    p = dict(profile)
    table = next((box for box in obstacles if box["name"] == p["table_name"]), None)
    if table is None or not np.allclose(table["rotation_deg"], 0):
        raise ValueError(f"The workcell must include an axis-aligned table named {p['table_name']!r}")
    for name in (
        "cube_size_m",
        "cube_mass_kg",
        "surface_friction",
        "lift_height_m",
        "placement_tolerance_m",
        "settle_s",
    ):
        value = p.get(name)
        if type(value) not in (int, float) or not np.isfinite(value) or value <= 0:
            raise ValueError(f"Cube scene {name} must be a positive number")
    if not 0.1 <= p["settle_s"] <= 10:
        raise ValueError("Cube scene settle_s must be between 0.1 and 10 seconds")
    yaw = p.setdefault("cube_start_yaw_deg", 0)
    if type(yaw) not in (int, float) or not np.isfinite(yaw):
        raise ValueError("Cube scene cube_start_yaw_deg must be a finite number")
    p["side"] = active_sides[0]
    p["table_top_m"] = table["center_m"][2] + table["half_size_m"][2]
    yaw_rad = np.deg2rad(yaw)
    start_half_width = p["cube_size_m"] / 2 * (abs(np.sin(yaw_rad)) + abs(np.cos(yaw_rad)))
    for name in ("cube_start_xy_m", "cube_goal_xy_m"):
        half_width = start_half_width if name == "cube_start_xy_m" else p["cube_size_m"] / 2
        footprint = np.asarray(table["half_size_m"][:2]) - half_width
        try:
            xy = np.asarray(p.get(name), dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"Cube scene {name} must be a Base XY point in metres") from exc
        if (
            xy.shape != (2,)
            or not np.isfinite(xy).all()
            or np.any(np.abs(xy - table["center_m"][:2]) > footprint)
        ):
            raise ValueError(f"{name} must fit within the table footprint, including the size of the cube")
        p[name] = xy.tolist()
    if np.linalg.norm(np.asarray(p["cube_goal_xy_m"]) - p["cube_start_xy_m"]) <= p["placement_tolerance_m"]:
        raise ValueError("The starting cube must be outside the placement tolerance")
    if type(p.setdefault("robot_gravity_compensation", True)) is not bool:
        raise ValueError("robot_gravity_compensation must be a boolean")
    return p


def assess_trace(trace, profile):
    """Detect sustained opposing pad contact during lift, then an unsupported release at the goal."""
    minimum_grasp_s = 0.10
    initial_z = profile["table_top_m"] + profile["cube_size_m"] / 2
    lifted, grasped = False, False
    grip_since = None
    for row in trace:
        if row["opposing_fingers"]:
            grip_since = row["time_s"] if grip_since is None else grip_since
            if row["time_s"] - grip_since >= minimum_grasp_s:
                grasped = True
                if row["cube_xyz_m"][2] - initial_z >= profile["lift_height_m"]:
                    lifted = True
        else:
            grip_since = None
    settled = [r for r in trace if r["time_s"] >= trace[-1]["time_s"] - 0.10]
    goal = profile["cube_goal_xy_m"]
    placement_error = float(np.linalg.norm(np.asarray(trace[-1]["cube_xyz_m"][:2]) - goal))
    released_on_table = all(
        r["on_table"]
        and not r["finger_contact"]
        and r["cube_speed_m_s"] < 0.02
        and abs(r["cube_xyz_m"][2] - initial_z) <= profile["cube_size_m"] * 0.15
        for r in settled
    )
    unwanted = sum(bool(r["unexpected_contacts"]) for r in trace)
    return {
        "grasp_success": grasped,
        "lift_success": lifted,
        "place_success": lifted
        and released_on_table
        and placement_error <= profile["placement_tolerance_m"]
        and not unwanted,
        "placement_error_m": placement_error,
        "max_cube_rise_m": max(r["cube_xyz_m"][2] - initial_z for r in trace),
        "unexpected_contact_samples": unwanted,
        "stable_release_on_table": released_on_table,
    }


def simulate(config, plan, profile, output):
    import mujoco

    from .gripper_pipeline import _blocking_reasons

    if _blocking_reasons(plan, config):
        raise ValueError("Cube simulation requires a plan that passed kinematic checks")
    p = load_scene(plan.get("active_sides", list(SUFFIX)), plan["obstacles"], profile)
    spec = mujoco.MjSpec.from_file(str(full_model_path(config["robot"])))
    # The native example has only a proportional position servo. Cancel the CAD
    # robot's static weight to avoid sag at rest while keeping actuator/contact dynamics.
    if p["robot_gravity_compensation"]:
        for body in spec.bodies:
            if body.name.startswith(("l_", "r_")):
                body.gravcomp = 1.0
    pad_meshes = {mesh.name for mesh in spec.meshes if "tpu_hex_gripp" in Path(mesh.file).name}
    pad_geoms = {geom.name for geom in spec.geoms if geom.meshname in pad_meshes and geom.contype}
    _add_obstacles(spec, mujoco, plan["obstacles"])
    half = p["cube_size_m"] / 2
    cube = spec.worldbody.add_body(
        name="trial_cube", pos=[*p["cube_start_xy_m"], p["table_top_m"] + half + 0.0002]
    )
    cube.add_freejoint(name="trial_cube_free")
    # Full CAD uses inertiafromgeom=false. Supply the analytic solid cube inertia.
    cube.mass = p["cube_mass_kg"]
    cube.ipos = [0.0, 0.0, 0.0]
    cube.inertia = [cube.mass * p["cube_size_m"] ** 2 / 6] * 3
    cube.explicitinertial = True
    cube.add_geom(
        name="trial_cube_geom",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[half] * 3,
        mass=p["cube_mass_kg"],
        contype=1,
        conaffinity=1,
        friction=[p["surface_friction"], 0.01, 0.0002],
        rgba=[0.15, 0.6, 0.85, 1.0],
    )
    model = spec.compile()
    data = mujoco.MjData(model)
    detail_sim = SimpleNamespace(model=model, data=data)
    dims = [(side, j) for side in SUFFIX for j in range(8)]
    native = [f"joint{j}_{SUFFIX[side]}" for side, j in dims]
    qpos = [model.joint(name).qposadr[0] for name in native]
    control = [model.actuator(f"{name}_position").id for name in native]
    goals = np.deg2rad(
        np.asarray([[r["arms"][side]["joint_deg"][j] for side, j in dims] for r in plan["frames"]])
    )
    yaw = p["cube_start_yaw_deg"]
    freeq = model.joint("trial_cube_free").qposadr[0]
    freev = model.joint("trial_cube_free").dofadr[0]
    data.qpos[freeq + 3 : freeq + 7] = [np.cos(np.deg2rad(yaw) / 2), 0, 0, np.sin(np.deg2rad(yaw) / 2)]
    data.qpos[qpos] = goals[0]
    object_geom = model.geom("trial_cube_geom").id
    table_geom = model.geom(f"obstacle/{p['table_name']}/box").id
    finger_bodies = [model.body(f"{p['side'][0]}_link_{j}").id for j in (7, 8)]
    pad_ids = {model.geom(name).id for name in pad_geoms}
    if not all(any(model.geom_bodyid[index] == body for index in pad_ids) for body in finger_bodies):
        raise ValueError("The selected model needs both active TPU pad collision meshes")
    gripper_channel = dims.index((p["side"], 7))
    fps = plan["fps"]
    duration = (len(goals) - 1) / fps
    trace = []
    force = np.zeros(6)
    peak_force = 0.0
    dt = model.opt.timestep
    for _ in range(int(np.ceil((duration + p["settle_s"]) / dt))):
        index = min(data.time * fps, len(goals) - 1)
        first = int(index)
        last = min(first + 1, len(goals) - 1)
        targets = (1 - (index - first)) * goals[first] + (index - first) * goals[last]
        data.ctrl[control] = targets
        mujoco.mj_step(model, data)
        if not np.isfinite(data.qpos).all() or data.time <= (trace[-1]["time_s"] if trace else 0):
            raise RuntimeError("MuJoCo physics became unstable")
        normals = [[], []]
        normal_force = [0.0, 0.0]
        on_table = False
        unexpected = []
        for i, contact in enumerate(data.contact[: data.ncon]):
            if object_geom not in contact.geom:
                continue
            mujoco.mj_contactForce(model, data, i, force)
            if force[0] <= 0.001:
                continue
            index = int(contact.geom[0] == object_geom)
            other = contact.geom[index]
            body = model.geom_bodyid[other]
            peak_force = max(peak_force, float(force[0]))
            if other == table_geom:
                on_table = True
            elif body in finger_bodies and other in pad_ids:
                normal = contact.frame[:3].copy() * (-1 if index else 1)
                finger = finger_bodies.index(body)
                normals[finger].append(normal)
                normal_force[finger] += float(force[0])
            else:
                unexpected.append(model.geom(other).name)
        unexpected.extend(
            "/".join(row["geoms"]) for row in contact_details(detail_sim) if "trial_cube" not in row["links"]
        )
        trace.append(
            {
                "time_s": float(data.time),
                "cube_xyz_m": data.qpos[freeq : freeq + 3].tolist(),
                "cube_quat_wxyz": data.qpos[freeq + 3 : freeq + 7].tolist(),
                "cube_speed_m_s": float(np.linalg.norm(data.qvel[freev : freev + 3])),
                "gripper_joint_deg": float(np.rad2deg(data.qpos[qpos[gripper_channel]])),
                "gripper_target_deg": float(np.rad2deg(targets[gripper_channel])),
                "finger_normal_force_n": normal_force,
                "finger_contact": any(normals),
                "opposing_fingers": any(float(a @ b) < -0.35 for a in normals[0] for b in normals[1]),
                "on_table": on_table,
                "unexpected_contacts": sorted(set(unexpected)),
                "max_joint_tracking_error_deg": float(np.rad2deg(np.abs(data.qpos[qpos] - targets).max())),
            }
        )
    report = {
        "schema": "dual_scorpion.human_gripper.cube_sim.v1",
        "mode": "dynamic_mujoco_only",
        "plan_sha256": bundle.signature(plan),
        "profile_sha256": bundle.signature(profile)
        if isinstance(profile, dict)
        else bundle.digest(Path(profile)),
        "scene": p,
        "peak_cube_contact_normal_force_n": peak_force,
        "peak_pad_normal_force_n": [max(row["finger_normal_force_n"][i] for row in trace) for i in range(2)],
        "joint_tracking_error_deg": errors([r["max_joint_tracking_error_deg"] for r in trace]),
        **assess_trace(trace, p),
    }
    directory = Path(output)
    directory.mkdir(parents=True, exist_ok=False)
    bundle.write_new_json(directory / "summary.json", report)
    with (directory / "trace.jsonl").open("x") as file:
        for row in trace:
            file.write(json.dumps(row, allow_nan=False) + "\n")
    return report
