"""Full-CAD collision and clearance checks for follower replay."""

import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import SUFFIX, FullMujocoSimulation


def measured_scene_ready(scene):
    if scene is None or not scene.execution_allowed:
        return False
    return {("table", "box"), ("support_stick", "cylinder")} <= {
        (item.role, item.shape) for item in scene.obstacles
    }


class ReplayGeometry:
    """Evaluate both arms in the same headless MuJoCo model at every replay setpoint."""

    def __init__(self, simulation, scene=None):
        self.simulation = simulation
        self.scene = scene if measured_scene_ready(scene) else None
        grippers = self.scene.replay_gripper_poses if self.scene is not None else None
        self.gripper_model_deg = {side: grippers[side].model_deg if grippers else 0.0 for side in SUFFIX}
        model = simulation.model
        self.tcp_ids = {side: model.site(f"{side}/tcp_site").id for side in SUFFIX}
        self.joint_ids = {
            side: [model.joint(f"joint{i}_{suffix}").id for i in range(7)] for side, suffix in SUFFIX.items()
        }
        self.link_geoms = {}
        self.geom_vertices = {}
        self.arm_sides = {}
        geom_type = simulation.mujoco.mjtGeom
        for side, suffix in SUFFIX.items():
            arm_links = [model.body(f"{suffix.lower()}_link_{index}").id for index in range(1, 9)]
            # Fixed wrist cameras inherit the weld ID of their moving wrist link.
            for body_id in np.flatnonzero(np.isin(model.body_weldid, arm_links)):
                name = model.body(int(body_id)).name
                geom_ids = np.flatnonzero((model.geom_bodyid == body_id) & (model.geom_contype != 0))
                if not geom_ids.size:
                    if body_id in arm_links:
                        raise ValueError(f"No Full-CAD collision geometry for {name}")
                    continue
                for geom_id in geom_ids:
                    if model.geom_type[geom_id] == geom_type.mjGEOM_MESH:
                        mesh = model.geom_dataid[geom_id]
                        start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
                        self.geom_vertices[geom_id] = model.mesh_vert[start : start + count]
                    elif model.geom_type[geom_id] not in (geom_type.mjGEOM_BOX, geom_type.mjGEOM_CYLINDER):
                        raise ValueError(
                            f"Unsupported arm collision geometry: {model.geom(int(geom_id)).name}"
                        )
                self.link_geoms[name] = geom_ids
                self.arm_sides[name] = side
        self.arm_geom_ids = np.concatenate(list(self.link_geoms.values()))
        self.obstacles = {
            name: (item.role, model.geom(f"obstacle/{name}/box").id)
            for name, item in _measured_obstacles(self.scene).items()
        }

    @classmethod
    def build(cls, config, obstacles, scene):
        measured = scene if measured_scene_ready(scene) else None
        boxes = list(obstacles)
        for name, item in _measured_obstacles(measured).items():
            boxes.append(
                {
                    "name": name,
                    "center_m": item.center_m,
                    "half_size_m": item.half_size_m
                    if item.shape == "box"
                    else [item.radius_m, item.radius_m, item.length_m / 2],
                    "rotation_deg": Rotation.from_quat(item.rotation_xyzw).as_euler("xyz", degrees=True),
                }
            )
        simulation = FullMujocoSimulation(config, gui=False, obstacles=boxes)
        try:
            return cls(simulation, measured)
        except BaseException:
            simulation.close()
            raise

    def check_pose(self, model_joints, *, include_heights=False):
        sim = self.simulation
        for side in SUFFIX:
            sim.data.qpos[sim.qpos_indices[side][:7]] = np.deg2rad(model_joints[side])
            sim.data.qpos[sim.qpos_indices[side][7]] = np.deg2rad(self.gripper_model_deg[side])
        sim.mujoco.mj_forward(sim.model, sim.data)
        collision = sim.collision_report(ignore_fixed_obstacle_contacts=True)
        categories = {"self": 0, "inter_arm": 0, "floor": 0, "obstacle": 0}
        for pair, count in collision["body_pairs"].items():
            first, second = pair.split("|", 1)
            if first.startswith("obstacle/") or second.startswith("obstacle/"):
                category = "obstacle"
            elif first == "world" or second == "world":
                category = "floor"
            elif (
                first in self.arm_sides
                and second in self.arm_sides
                and self.arm_sides[first] != self.arm_sides[second]
            ):
                category = "inter_arm"
            else:
                category = "self"
            categories[category] += count
        collision["categories"] = categories

        range_violations = []
        for side, ids in self.joint_ids.items():
            arm = sim.arms[side]
            declared = np.rad2deg(sim.model.jnt_range[ids])
            limited = sim.model.jnt_limited[ids].astype(bool)
            lower = np.where(limited, declared[:, 0], arm.lower[:7])
            upper = np.where(limited, declared[:, 1], arm.upper[:7])
            for index in np.flatnonzero(
                (model_joints[side] < lower - 1e-6) | (model_joints[side] > upper + 1e-6)
            ):
                range_violations.append(
                    {
                        "side": side,
                        "joint": f"joint{index}",
                        "limit_source": "mjcf_joint_range" if limited[index] else "full_cad_preview_range",
                        "value_deg": float(model_joints[side][index]),
                        "min_deg": float(lower[index]),
                        "max_deg": float(upper[index]),
                    }
                )
        clearances = {name: self._clearance(geom_id) for name, (_, geom_id) in self.obstacles.items()}
        report = {
            "collision": collision,
            "model_limit_violations": range_violations,
            "obstacle_clearance_m": clearances,
            "table_clearance_m": min(
                (clearances[name] for name, (role, _) in self.obstacles.items() if role == "table"),
                default=None,
            ),
            "clearance_violations": [
                name for name, clearance in clearances.items() if clearance <= self.scene.collision_margin_m
            ],
        }
        if include_heights:
            report["tcp_world_z_m"] = {
                side: float(sim.data.site_xpos[i, 2]) for side, i in self.tcp_ids.items()
            }
            report["link_min_world_z_m"] = self._link_heights()
        return report

    def _link_heights(self):
        origin = np.zeros(3)
        z_axis = np.array([[0.0], [0.0], [1.0]])
        return {
            name: float(min(self._projection_bounds(geom_id, origin, z_axis)[0][0] for geom_id in geom_ids))
            for name, geom_ids in self.link_geoms.items()
        }

    def _projection_bounds(self, geom_id, origin, axes):
        sim = self.simulation
        center = (sim.data.geom_xpos[geom_id] - origin) @ axes
        local_axes = sim.data.geom_xmat[geom_id].reshape(3, 3).T @ axes
        if geom_id in self.geom_vertices:
            projection = self.geom_vertices[geom_id] @ local_axes
            return center + projection.min(axis=0), center + projection.max(axis=0)

        size = sim.model.geom_size[geom_id]
        if sim.model.geom_type[geom_id] == sim.mujoco.mjtGeom.mjGEOM_BOX:
            extent = np.abs(local_axes).T @ size
        else:  # Cylinder, with the local Z axis along its length.
            extent = size[0] * np.linalg.norm(local_axes[:2], axis=0) + size[1] * np.abs(local_axes[2])
        return center - extent, center + extent

    def tcp_pose(self, side):
        data = self.simulation.data
        site = self.tcp_ids[side]
        rotation = Rotation.from_matrix(data.site_xmat[site].reshape(3, 3))
        return data.site_xpos[site].copy(), rotation.as_quat()

    def _clearance(self, obstacle_id):
        sim = self.simulation
        positions, radii = sim.data.geom_xpos, sim.model.geom_rbound
        # Bounding spheres give a lower bound, so pairs farther than the best
        # distance already found can be skipped. Distances above 1 m are capped.
        bounds = (
            np.linalg.norm(positions[self.arm_geom_ids] - positions[obstacle_id], axis=1)
            - radii[self.arm_geom_ids]
            - radii[obstacle_id]
        )
        clearance = 1.0
        for index in np.argsort(bounds):
            if bounds[index] >= clearance:
                break
            geom_id = int(self.arm_geom_ids[index])
            distance = sim.mujoco.mj_geomDistance(
                sim.model, sim.data, geom_id, obstacle_id, max(clearance, 1e-6), None
            )
            if not np.isfinite(distance):
                raise ValueError("MuJoCo returned a non-finite obstacle distance")
            if distance == 0.0:
                # Distance can round to zero even for disjoint shapes.
                # A separating box axis proves at least this much clearance.
                axes = sim.data.geom_xmat[obstacle_id].reshape(3, 3)
                lower, upper = self._projection_bounds(geom_id, positions[obstacle_id], axes)
                half_size = sim.model.geom_size[obstacle_id, :3]
                gap = np.maximum(lower - half_size, -half_size - upper)
                distance = max(0.0, float(np.max(gap)))
            clearance = min(clearance, distance)
        return clearance


def _measured_obstacles(scene):
    return {f"measured-{item.name}": item for item in scene.obstacles} if scene is not None else {}
