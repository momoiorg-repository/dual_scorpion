"""Kinematic mocopi preview using the full native Scorpion MuJoCo model.

The supplied CAD export has no measured joint limits. The +/-180 degree
optimization bounds below are preview-only and do not authorize hardware use.
"""

import logging
import os
import threading
from contextlib import nullcontext
from copy import deepcopy
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .geometry import pose
from .ik import ResearchSafeIK, SafeIK
from .mujoco_sim import COLORS, add_orientation_axes
from .obstacles import normalize_obstacles, obstacles_sha256

LOG = logging.getLogger(__name__)
SUFFIX = {"left": "L", "right": "R"}


def full_model_path(config):
    """Resolve the MJCF path; configs without the key fail with a clear message."""
    path = config.get("mujoco_full_model")
    if not path:
        raise ValueError("robot.mujoco_full_model is not set; add it to the YAML or pass --mujoco-model")
    return path


# Preview poses for this CAD frame. They are not calibrated hardware positions.
FULL_START_POSES = {
    "neutral": {side: [0, 0, 0, 0, 0, 0, 0, 0] for side in SUFFIX},
    "work": {side: [80, 0, 0, -30, 0, 0, 0, 0] for side in SUFFIX},
    "backwards": {side: [0, 0, 0, -30, 0, 0, 0, 0] for side in SUFFIX},
}


def _add_obstacles(spec, mujoco, obstacles):
    for obstacle in obstacles:
        name = obstacle["name"]
        body = spec.worldbody.add_body(
            name=f"obstacle/{name}",
            pos=np.asarray(obstacle["center_m"], dtype=float),
        )
        quaternion = Rotation.from_euler(
            "xyz", np.asarray(obstacle["rotation_deg"], dtype=float), degrees=True
        ).as_quat()
        body.add_geom(
            name=f"obstacle/{name}/box",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=np.asarray(obstacle["half_size_m"], dtype=float),
            quat=quaternion[[3, 0, 1, 2]],
            contype=1,
            conaffinity=1,
            rgba=[0.9, 0.55, 0.1, 0.55],
        )


def build_full_model(path, mujoco, obstacles=(), *, fixed_gripper_tcp=False):
    path = Path(path).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Full MuJoCo model not found: {path}")
    spec = mujoco.MjSpec.from_file(str(path))
    for side, suffix in SUFFIX.items():
        moving = spec.body(f"{suffix.lower()}_link_8")
        body = spec.body(f"{suffix.lower()}_link_7") if fixed_gripper_tcp else moving
        # The fixed convention uses the CAD zero-jaw frame rigidly attached to link 7.
        relative = {"pos": moving.pos.copy(), "quat": moving.quat.copy()} if fixed_gripper_tcp else {}
        body.add_site(name=f"{side}/tcp_site", size=[0.002, 0, 0], rgba=[0, 0, 0, 0], **relative)
        axis_body = body.add_body(name=f"{side}/fixed_tcp_axes", **relative) if relative else body
        add_orientation_axes(axis_body, f"{side}/actual_axis", mujoco, 0.07, 1)
        spec.body(f"{suffix.lower()}_link_5").add_site(
            name=f"{side}/elbow_actual", size=[0.008, 0, 0], rgba=[0.9, 0.3, 0.8, 1]
        )
        target = spec.worldbody.add_body(name=f"{side}/target", mocap=True)
        add_orientation_axes(target, f"{side}/target_axis", mujoco, 0.11, 0.6)
        elbow = spec.worldbody.add_body(name=f"{side}/elbow_target", mocap=True)
        elbow.add_geom(
            name=f"{side}/elbow_target_marker",
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.012, 0, 0],
            contype=0,
            conaffinity=0,
            rgba=[*COLORS[side][:3], 0],
        )
    _add_obstacles(spec, mujoco, obstacles)
    return spec.compile()


class FullModelFK:
    """Use a private MuJoCo data instance so IK probes do not move the viewer."""

    def __init__(self, model, side, mujoco):
        self.model, self.mujoco = model, mujoco
        self.data = mujoco.MjData(model)
        suffix = SUFFIX[side]
        self.qpos = np.array([model.joint(f"joint{i}_{suffix}").qposadr[0] for i in range(8)], dtype=int)
        self.dofs = np.array([model.joint(f"joint{i}_{suffix}").dofadr[0] for i in range(7)], dtype=int)
        self.site = model.site(f"{side}/tcp_site").id
        self.shoulder = model.body(f"{suffix.lower()}_link_1").id
        self.upper = model.body(f"{suffix.lower()}_link_3").id
        self.elbow = model.body(f"{suffix.lower()}_link_5").id

    def set_joints(self, joints):
        joints = np.asarray(joints, dtype=float)
        if joints.shape not in ((7,), (8,)) or not np.isfinite(joints).all():
            raise ValueError("Expected seven finite arm angles and an optional gripper angle")
        self.data.qpos[self.qpos[:7]] = np.deg2rad(joints[:7])
        # The last joint is the gripper, which this prototype never follows.
        self.data.qpos[self.qpos[7]] = 0
        self.mujoco.mj_kinematics(self.model, self.data)
        self.mujoco.mj_comPos(self.model, self.data)

    def compute(self, joints):
        self.set_joints(joints)
        position = self.data.site_xpos[self.site].copy()
        rotation = self.data.site_xmat[self.site].reshape(3, 3).copy()
        return position, Rotation.from_matrix(rotation).as_quat()

    def arm_state(self, joints):
        self.set_joints(joints)
        return (
            self.data.xpos[self.shoulder].copy(),
            self.data.xpos[self.elbow].copy(),
            self.data.xmat[self.upper].reshape(3, 3).copy(),
        )

    def jacobian(self):
        position, rotation = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        self.mujoco.mj_jacSite(self.model, self.data, position, rotation, self.site)
        return position[:, self.dofs], rotation[:, self.dofs]


class FullModelIK:
    """Position-priority MuJoCo Jacobian IK with preview-only numeric bounds."""

    def __init__(
        self,
        model,
        side,
        mujoco,
        *,
        max_step_deg,
        tolerance_m,
        orientation_weight=0.08,
        allow_position_only_fallback=True,
    ):
        self.fk_solver = FullModelFK(model, side, mujoco)
        self.max_step = float(max_step_deg)
        self.tolerance = float(tolerance_m)
        self.orientation_weight = float(orientation_weight)
        if not np.isfinite(self.orientation_weight) or self.orientation_weight <= 0:
            raise ValueError("orientation_weight must be positive")
        self.allow_position_only_fallback = bool(allow_position_only_fallback)
        self.last_solve_info = {}

    def arm_state(self, joints):
        return self.fk_solver.arm_state(joints)

    def solve(self, target_position, target_orientation_quat, current_angles_deg):
        target_position = np.asarray(target_position, dtype=float)
        current = np.asarray(current_angles_deg, dtype=float)
        if (
            target_position.shape != (3,)
            or not np.isfinite(target_position).all()
            or current.shape != (8,)
            or not np.isfinite(current).all()
        ):
            raise ValueError("Invalid full-model IK target or state")
        initial = np.deg2rad(current[:7])
        preview_lower, preview_upper = np.full(7, -np.pi), np.full(7, np.pi)
        step = np.deg2rad(self.max_step)
        lower = np.maximum(preview_lower, initial - step)
        upper = np.minimum(preview_upper, initial + step)
        initial = np.clip(initial, lower + 1e-9, upper - 1e-9)
        desired_rotation = (
            Rotation.from_quat(target_orientation_quat).as_matrix()
            if target_orientation_quat is not None
            else None
        )

        def run(use_orientation):
            cache = {}

            def evaluate(values):
                if "q" not in cache or not np.array_equal(cache["q"], values):
                    self.fk_solver.set_joints(np.rad2deg(values))
                    data = self.fk_solver.data
                    position = data.site_xpos[self.fk_solver.site].copy()
                    rotation = data.site_xmat[self.fk_solver.site].reshape(3, 3).copy()
                    jp, jr = self.fk_solver.jacobian()
                    residual = [position - target_position]
                    jac = [jp]
                    if use_orientation:
                        rotation_error = Rotation.from_matrix(rotation @ desired_rotation.T).as_rotvec()
                        x, y, z = rotation_error
                        skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
                        angle = np.linalg.norm(rotation_error)
                        half_angle = angle / 2
                        quadratic = (
                            1.0 / 12.0 if angle < 1e-4 else (1.0 - half_angle / np.tan(half_angle)) / angle**2
                        )
                        # Differentiate the rotation logarithm in world coordinates.
                        rotation_jacobian = (np.eye(3) - 0.5 * skew + quadratic * (skew @ skew)) @ jr
                        residual.append(self.orientation_weight * rotation_error)
                        jac.append(self.orientation_weight * rotation_jacobian)
                    # Favor a nearby solution in the redundant arm.
                    residual.append(0.002 * (values - initial))
                    jac.append(0.002 * np.eye(7))
                    cache.update(q=values.copy(), residual=np.concatenate(residual), jac=np.vstack(jac))
                return cache["residual"], cache["jac"]

            result = least_squares(
                lambda values: evaluate(values)[0],
                initial,
                jac=lambda values: evaluate(values)[1],
                bounds=(lower, upper),
                max_nfev=35,
                ftol=1e-7,
                xtol=1e-7,
                gtol=1e-7,
            )
            solution = np.clip(result.x, lower, upper)
            position, quaternion = self.fk_solver.compute(np.rad2deg(solution))
            orientation_error = (
                Rotation.from_quat(quaternion).inv() * Rotation.from_quat(target_orientation_quat)
                if target_orientation_quat is not None
                else None
            )
            return (
                solution,
                float(np.linalg.norm(position - target_position)),
                float(np.rad2deg(orientation_error.magnitude())) if orientation_error is not None else None,
            )

        solution, residual, orientation_error_deg = run(desired_rotation is not None)
        position_only = False
        if desired_rotation is not None and residual > self.tolerance and self.allow_position_only_fallback:
            solution, residual, orientation_error_deg = run(False)
            position_only = True
        self.last_solve_info = {
            "residual_final_m": residual,
            "orientation_error_deg": orientation_error_deg,
            "workspace_clamped": False,
            "used_position_only": position_only,
            "model": "full_mujoco_preview_unmeasured_limits",
        }
        return np.clip(np.rad2deg(solution), np.rad2deg(lower), np.rad2deg(upper))


class FullMujocoSimulation:
    """Mocopi-compatible viewer for the supplied full native MJCF model."""

    def __init__(self, config, gui=True, obstacles=None):
        if gui and os.environ.get("DISPLAY"):
            os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")
        try:
            import mujoco
        except ImportError as exc:
            raise ImportError("MuJoCo is required for the full model preview") from exc

        self.mujoco, self.viewer, self.viewer_threads = mujoco, None, []
        self.postures, self.targets, self.initial_ee, self.arms = {}, {}, {}, {}
        self.obstacles = normalize_obstacles(
            {"schema": "dual_scorpion.mocopi.obstacles.v1", "obstacles": obstacles or []}
        )
        self.obstacles_sha256 = obstacles_sha256(self.obstacles)
        self.model = build_full_model(
            full_model_path(config),
            mujoco,
            self.obstacles,
            fixed_gripper_tcp=config.get("fixed_gripper_tcp", False),
        )
        self.data = mujoco.MjData(self.model)
        self.ik_mode = config.get("ik_mode", "default")
        self.orientation_tolerance_deg = float(config.get("ik_orientation_tolerance_deg", 15.0))
        preset = config.get("start_pose", "config")
        if preset not in ("work", "backwards", "neutral", "config"):
            raise ValueError("robot.start_pose must be work, backwards, neutral or config")
        self.start_pose = preset
        initial = config["initial_joints_deg"] if preset == "config" else FULL_START_POSES[preset]
        self.qpos_indices = {}
        for side in SUFFIX:
            joints = np.asarray(initial[side], dtype=float)
            if joints.shape != (8,) or not np.isfinite(joints).all() or joints[7] != 0:
                raise ValueError("Initial pose needs seven arm angles and a zero gripper angle")
            lower, upper = np.r_[np.full(7, -180.0), 0.0], np.r_[np.full(7, 180.0), 0.0]
            if np.any(joints < lower) or np.any(joints > upper):
                raise ValueError(f"{side} initial pose exceeds preview bounds")
            solver = FullModelIK(
                self.model,
                side,
                mujoco,
                max_step_deg=config["max_joint_step_deg"],
                tolerance_m=config["position_tolerance_m"],
                orientation_weight=config.get("ik_orientation_weight", 0.08),
                allow_position_only_fallback=self.ik_mode == "default",
            )
            safe_ik_type = SafeIK if self.ik_mode == "default" else ResearchSafeIK
            safe_kwargs = (
                {}
                if self.ik_mode == "default"
                else {
                    "ik_mode": self.ik_mode,
                    "orientation_tolerance_deg": self.orientation_tolerance_deg,
                }
            )
            arm = safe_ik_type(
                solver,
                joints,
                lower,
                upper,
                config["max_joint_step_deg"],
                config["position_tolerance_m"],
                **safe_kwargs,
            )
            self.arms[side] = arm
            self.qpos_indices[side] = solver.fk_solver.qpos
            position, quaternion = solver.fk_solver.compute(joints)
            self.initial_ee[side] = pose(position, quaternion)
            self.targets[side] = self.initial_ee[side].copy()
        LOG.warning("Full CAD model: joint limits and motor mapping are unverified; simulation only")
        try:
            self._sync_state()
            if gui and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
                LOG.warning("No display available; MuJoCo running headless")
            elif gui:
                import mujoco.viewer

                existing_threads = set(threading.enumerate())
                self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
                self.viewer_threads = [
                    thread
                    for thread in threading.enumerate()
                    if thread not in existing_threads and thread.daemon
                ]
                with self.viewer.lock():
                    self.viewer.cam.lookat[:] = [0, 0.08, 0.23]
                    self.viewer.cam.distance = 1.2
                    self.viewer.cam.azimuth = 135
                    self.viewer.cam.elevation = -20
                    self.viewer.opt.geomgroup[3] = 0
                self.viewer.sync()
        except Exception:
            self.close()
            raise

    def _sync_state(self):
        with self.viewer.lock() if self.viewer else nullcontext():
            for side, arm in self.arms.items():
                self.data.qpos[self.qpos_indices[side][:7]] = np.deg2rad(arm.last_valid_target[:7])
                self.data.qpos[self.qpos_indices[side][7]] = 0
                marker = self.model.body(f"{side}/target").mocapid[0]
                self.data.mocap_pos[marker] = self.targets[side][:3, 3]
                self.data.mocap_quat[marker] = Rotation.from_matrix(self.targets[side][:3, :3]).as_quat()[
                    [3, 0, 1, 2]
                ]
                posture = self.postures.get(side)
                elbow_marker = self.model.body(f"{side}/elbow_target").mocapid[0]
                self.model.geom(f"{side}/elbow_target_marker").rgba[3] = 0.45 if posture else 0
                if posture:
                    self.data.mocap_pos[elbow_marker] = posture.elbow
            self.data.qvel[:] = 0
            self.mujoco.mj_forward(self.model, self.data)
        if self.viewer:
            self.viewer.sync()

    @staticmethod
    def _model_name(model, prefix, index):
        address = int(getattr(model, f"name_{prefix}adr")[int(index)])
        return model.names[address:].split(b"\0", 1)[0].decode("utf-8")

    def collision_report(self, *, ignore_fixed_obstacle_contacts=False):
        """Return contacts implied by the current kinematic state, without stepping.

        MuJoCo's contact list is rebuilt by ``mj_forward`` in ``_sync_state``.
        The model excludes adjacent links, so these contacts are with the floor,
        non-adjacent robot bodies, and any operator-declared obstacle boxes.
        Unconfigured external obstacles are not inferred.
        """
        contacts = []
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            if float(contact.dist) >= -1e-9:
                continue
            first_id, second_id = int(contact.geom1), int(contact.geom2)
            first_body_id = int(self.model.geom_bodyid[first_id])
            second_body_id = int(self.model.geom_bodyid[second_id])
            first_body = self._model_name(self.model, "body", first_body_id)
            second_body = self._model_name(self.model, "body", second_body_id)
            if (
                ignore_fixed_obstacle_contacts
                and (first_body.startswith("obstacle/") or second_body.startswith("obstacle/"))
                and not (self.model.body_weldid[first_body_id] or self.model.body_weldid[second_body_id])
            ):
                continue  # The fixed base can be mounted on or through the table.
            contacts.append(
                {
                    "distance_m": float(contact.dist),
                    "penetration_m": float(-contact.dist),
                    "geom_1": self._model_name(self.model, "geom", first_id),
                    "geom_2": self._model_name(self.model, "geom", second_id),
                    "body_1": first_body,
                    "body_2": second_body,
                }
            )
        body_pairs = {}
        for contact in contacts:
            pair = tuple(sorted((contact["body_1"], contact["body_2"])))
            body_pairs["|".join(pair)] = body_pairs.get("|".join(pair), 0) + 1
        return {
            "count": len(contacts),
            "max_penetration_m": max((contact["penetration_m"] for contact in contacts), default=0.0),
            "body_pairs": body_pairs,
            "obstacle_count": len(self.obstacles),
            "obstacle_names": [obstacle["name"] for obstacle in self.obstacles],
            "scope": (
                "Native MJCF floor, non-adjacent robot bodies, and operator-declared obstacles"
                if self.obstacles
                else "Native MJCF floor and non-adjacent robot bodies; external obstacles are not modeled"
            ),
        }

    def update(self, targets, valid=True, postures=None):
        for side, arm in self.arms.items():
            if valid:
                arm.solve(targets[side], (postures or {}).get(side))
                if arm.valid:
                    self.targets[side] = targets[side].copy()
                    self.postures[side] = deepcopy((postures or {}).get(side))
            else:
                arm.valid, arm.status, arm.posture_info = False, "tracking lost: HOLD", {"mode": "HOLD"}
        self._sync_state()

    def is_running(self):
        return self.viewer is None or self.viewer.is_running()

    def close(self):
        if self.viewer:
            self.viewer.close()
            for thread in self.viewer_threads:
                thread.join(timeout=10)
            self.viewer = None
