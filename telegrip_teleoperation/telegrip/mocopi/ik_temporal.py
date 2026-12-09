"""Temporally consistent 7-DoF collision-aware IK and offline whole-episode trajectory optimization."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation
import yaml

from .dataset.contact_ik import contact_details, contacts, set_angles, swept_contact
from .full_mujoco import FullMujocoSimulation
from .geometry import validate_pose


@dataclass
class TemporalIKConfig:
    # Tolerances and hardware-grounded limits (URDF velocity=2 rad/s ~ 114.6 deg/s)
    position_tolerance_m: float = 0.025
    orientation_tolerance_deg: float = 15.0
    max_joint_vel_deg_s: float = 114.6
    max_joint_acc_deg_s2: float = 1200.0
    max_joint_jerk_deg_s3: float = 15000.0
    max_joint_step_deg: float = 15.0
    joint_limit_lower_deg: tuple[float, ...] = (-170.0, -170.0, -170.0, -170.0, -170.0, -170.0, -170.0)
    joint_limit_upper_deg: tuple[float, ...] = (170.0, 170.0, 170.0, 170.0, 170.0, 170.0, 170.0)
    joint_limits_by_side: dict[str, tuple[tuple[float, ...], tuple[float, ...]]] | None = None
    joint_limit_margin_deg: float = 12.0
    collision_clearance_m: float = 0.004
    swept_spacing_deg: float = 0.5

    # Physically normalized objective weights (1 mm TCP pos error -> 0.10 residual; 1 deg ori -> 0.087 residual)
    w_pos: float = 100.0
    w_ori: float = 9.0
    w_posture_elbow: float = 1.5
    w_vel: float = 0.025
    w_acc: float = 0.018
    w_jerk: float = 0.010
    w_limit: float = 1.5
    w_singularity: float = 0.35
    w_roll_home: float = 0.001
    w_collision: float = 1200.0

    def bounds_deg_for(self, side: str) -> tuple[np.ndarray, np.ndarray]:
        if self.joint_limits_by_side and side in self.joint_limits_by_side:
            lo, hi = self.joint_limits_by_side[side]
            return np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
        return (
            np.asarray(self.joint_limit_lower_deg, dtype=float),
            np.asarray(self.joint_limit_upper_deg, dtype=float),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def cad_joint_limits_from_mapping(
    mapping_path: str | Path,
    *,
    calibration_dir: str | Path | None = None,
    margin_deg: float = 1.5,
) -> dict[str, tuple[tuple[float, ...], tuple[float, ...]]] | None:
    """Compute per-side CAD joint limits implied by a verified hardware mapping + follower calibration."""
    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION

    doc = yaml.safe_load(Path(mapping_path).read_text(encoding="utf-8"))
    if not isinstance(doc, dict):
        return None
    robot_id = doc.get("robot_id")
    if not robot_id:
        return None
    candidates = []
    if calibration_dir is not None:
        candidates.append(Path(calibration_dir) / f"{robot_id}.json")
    candidates.extend(
        [
            HF_LEROBOT_CALIBRATION / "robots" / "dual_scorpion_follower" / f"{robot_id}.json",
            HF_LEROBOT_CALIBRATION / "robots" / "so101_dual_follower" / f"{robot_id}.json",
        ]
    )
    cal_file = next((p for p in candidates if p.is_file()), None)
    if cal_file is None:
        return None
    cal = json.loads(cal_file.read_text(encoding="utf-8"))
    out: dict[str, tuple[tuple[float, ...], tuple[float, ...]]] = {}
    for side in ("left", "right"):
        side_doc = (doc.get("sides") or {}).get(side)
        if not isinstance(side_doc, dict):
            continue
        signs = side_doc.get("sign")
        offsets = side_doc.get("offset_deg")
        if not signs or not offsets or len(signs) != 7 or len(offsets) != 7:
            continue
        lows: list[float] = []
        highs: list[float] = []
        for j in range(7):
            entry = cal.get(f"{side}_joint{j}")
            if not isinstance(entry, dict) or signs[j] not in (-1, 1):
                lows.append(-170.0)
                highs.append(170.0)
                continue
            half = 0.5 * (float(entry["range_max"]) - float(entry["range_min"])) * 360.0 / 4095.0 - float(margin_deg)
            a = (-half - float(offsets[j])) / float(signs[j])
            b = (half - float(offsets[j])) / float(signs[j])
            lo, hi = max(-175.0, min(a, b)), min(175.0, max(a, b))
            if hi <= lo:
                lo, hi = -170.0, 170.0
            lows.append(float(lo))
            highs.append(float(hi))
        out[side] = (tuple(lows), tuple(highs))
    return out or None


def _rotation_log_jacobian(r_err_mat: np.ndarray, jr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute rotvec(R_fk @ R_target^T) and its exact right/world Jacobian w.r.t. q."""
    rotvec = Rotation.from_matrix(r_err_mat).as_rotvec()
    x, y, z = float(rotvec[0]), float(rotvec[1]), float(rotvec[2])
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=float)
    angle = float(np.linalg.norm(rotvec))
    half = 0.5 * angle
    quad = 1.0 / 12.0 if angle < 1e-4 else (1.0 - half / np.tan(half)) / (angle**2)
    j_log = (np.eye(3, dtype=float) - 0.5 * skew + quad * (skew @ skew)) @ jr
    return rotvec, j_log


class Temporal7DoFIK:
    """Sequential temporally-consistent 7-DoF IK with singularity avoidance & collision penalty."""

    def __init__(
        self,
        sim: FullMujocoSimulation,
        fps: float,
        *,
        active_sides: tuple[str, ...] = ("left", "right"),
        config: TemporalIKConfig | None = None,
    ):
        self.sim = sim
        self.fps = float(fps)
        self.dt = 1.0 / max(self.fps, 1.0)
        self.active = tuple(active_sides)
        self.cfg = config or TemporalIKConfig()

        self.lower_rad_by_side = {
            s: np.deg2rad(self.cfg.bounds_deg_for(s)[0]) for s in ("left", "right")
        }
        self.upper_rad_by_side = {
            s: np.deg2rad(self.cfg.bounds_deg_for(s)[1]) for s in ("left", "right")
        }
        self.margin_rad = np.deg2rad(float(self.cfg.joint_limit_margin_deg))
        # Per-frame step cap grounded in velocity limit and explicit max_joint_step_deg
        self.max_step_deg = min(
            float(self.cfg.max_joint_step_deg),
            float(self.cfg.max_joint_vel_deg_s) * self.dt,
        )
        self.max_step_rad = np.deg2rad(self.max_step_deg)

        # History buffers (in radians, shape (7,)) per side
        self.history: dict[str, list[np.ndarray]] = {s: [] for s in self.active}
        self.last_valid_deg: dict[str, np.ndarray] = {
            s: np.asarray(sim.arms[s].last_valid_target[:7], dtype=float).copy() for s in ("left", "right")
        }
        self.previous_row = {side: np.r_[q, 0.0] for side, q in self.last_valid_deg.items()}
        self.saved_margin = sim.model.geom_margin.copy()
        collidable = (sim.model.geom_contype != 0) | (sim.model.geom_conaffinity != 0)
        sim.model.geom_margin[collidable] = np.maximum(self.saved_margin[collidable], self.cfg.collision_clearance_m)

    def seed_initial_pose(self, side: str, q_deg: np.ndarray) -> None:
        q7 = np.asarray(q_deg, dtype=float)[:7].copy()
        self.last_valid_deg[side] = q7
        self.previous_row[side][:7] = q7
        self.history[side] = [np.deg2rad(q7)]

    def _solve_single_arm(
        self,
        side: str,
        target: np.ndarray,
        elbow_target: np.ndarray | None,
        *,
        is_initial: bool = False,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        fk = self.sim.arms[side].solver.fk_solver
        hist = self.history[side]
        q_prev = np.deg2rad(self.last_valid_deg[side]) if not hist else hist[-1]
        side_lower_rad = self.lower_rad_by_side[side]
        side_upper_rad = self.upper_rad_by_side[side]

        if is_initial:
            lower = side_lower_rad.copy()
            upper = side_upper_rad.copy()
            q_init = np.clip(q_prev, lower + 1e-6, upper - 1e-6)
        else:
            lower = np.maximum(side_lower_rad, q_prev - self.max_step_rad)
            upper = np.minimum(side_upper_rad, q_prev + self.max_step_rad)
            q_pred = q_prev + 0.55 * (hist[-1] - hist[-2]) if len(hist) >= 2 else q_prev
            q_init = np.clip(q_pred, lower + 1e-7, upper - 1e-7)

        desired_p = target[:3, 3]
        desired_r = target[:3, :3]
        q_prev2 = hist[-2] if len(hist) >= 2 else q_prev
        q_prev3 = hist[-3] if len(hist) >= 3 else q_prev2
        dt = self.dt
        cfg = self.cfg

        cache: dict[str, Any] = {}

        vel_scale_rad_s = max(np.deg2rad(cfg.max_joint_vel_deg_s), 1e-3)
        acc_scale_rad_s2 = max(np.deg2rad(cfg.max_joint_acc_deg_s2), 1e-3)
        jerk_scale_rad_s3 = max(np.deg2rad(cfg.max_joint_jerk_deg_s3), 1e-3)

        def evaluate(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            if "q" in cache and np.array_equal(cache["q"], q):
                return cache["res"], cache["jac"]
            fk.set_joints(np.rad2deg(q))
            data = fk.data
            pos = data.site_xpos[fk.site].copy()
            rot = data.site_xmat[fk.site].reshape(3, 3).copy()
            jp, jr = fk.jacobian()

            res_parts = [cfg.w_pos * (pos - desired_p)]
            jac_parts = [cfg.w_pos * jp]

            r_vec, j_rot = _rotation_log_jacobian(rot @ desired_r.T, jr)
            res_parts.append(cfg.w_ori * r_vec)
            jac_parts.append(cfg.w_ori * j_rot)

            if elbow_target is not None and cfg.w_posture_elbow > 0:
                elbow_pos = data.xpos[fk.elbow].copy()
                je = np.zeros((3, fk.model.nv), dtype=float)
                fk.mujoco.mj_jacBody(fk.model, data, je, None, fk.elbow)
                res_parts.append(cfg.w_posture_elbow * (elbow_pos - elbow_target))
                jac_parts.append(cfg.w_posture_elbow * je[:, fk.dofs])

            if not is_initial:
                # Normalized velocity, acceleration, jerk penalties
                wv = cfg.w_vel / (dt * vel_scale_rad_s)
                res_parts.append(wv * (q - q_prev))
                jac_parts.append(wv * np.eye(7))
                if len(hist) >= 2 and cfg.w_acc > 0:
                    wa = cfg.w_acc / ((dt**2) * acc_scale_rad_s2)
                    res_parts.append(wa * (q - 2.0 * q_prev + q_prev2))
                    jac_parts.append(wa * np.eye(7))
                if len(hist) >= 3 and cfg.w_jerk > 0:
                    wj = cfg.w_jerk / ((dt**3) * jerk_scale_rad_s3)
                    res_parts.append(wj * (q - 3.0 * q_prev + 3.0 * q_prev2 - q_prev3))
                    jac_parts.append(wj * np.eye(7))

            # Wrist gimbal-lock & singularity damping:
            # When joint5 ~ 0 (wrist straight), joint4 & joint6 become coaxial -> heavily damp normalized roll velocity
            # while keeping joint5 free to move through 0!
            q5 = float(q[5])
            gimbal_prox = float(np.exp(-((q5 / np.deg2rad(14.0)) ** 2)))
            roll_diag = np.ones(7, dtype=float) * 1e-3
            roll_diag[4] = (cfg.w_singularity / (dt * vel_scale_rad_s)) * (0.005 + gimbal_prox)
            roll_diag[6] = (cfg.w_singularity / (dt * vel_scale_rad_s)) * (0.005 + gimbal_prox)
            res_parts.append(roll_diag * (q - q_prev))
            jac_parts.append(np.diag(roll_diag))

            if cfg.w_roll_home > 0:
                scale_rh = cfg.w_roll_home * (gimbal_prox if gimbal_prox > 0.2 else 0.0)
                home_j = np.zeros((2, 7), dtype=float)
                home_j[0, 4] = scale_rh
                home_j[1, 6] = scale_rh
                res_parts.append(np.array([scale_rh * q[4], scale_rh * q[6]], dtype=float))
                jac_parts.append(home_j)

            # Soft joint limit avoidance barrier
            if cfg.w_limit > 0:
                low_pen = np.maximum(0.0, (side_lower_rad + self.margin_rad) - q)
                high_pen = np.maximum(0.0, q - (side_upper_rad - self.margin_rad))
                lim_res = cfg.w_limit * (high_pen - low_pen)
                lim_jac = np.diag(cfg.w_limit * ((high_pen > 0).astype(float) + (low_pen > 0).astype(float)))
                res_parts.append(lim_res)
                jac_parts.append(lim_jac)

            # Proactive single-arm self-collision barrier (fixed 1-row residual for least_squares!)
            if cfg.w_collision > 0:
                prefix = f"{side[0]}_"
                worst_dist = cfg.collision_clearance_m
                worst_pt = None
                worst_norm = None
                worst_bodies = None
                for item in data.contact[: data.ncon]:
                    if item.dist >= cfg.collision_clearance_m or np.any(item.geom < 0):
                        continue
                    ba = int(fk.model.geom_bodyid[int(item.geom[0])])
                    bb = int(fk.model.geom_bodyid[int(item.geom[1])])
                    na = fk.model.body(ba).name
                    nb = fk.model.body(bb).name
                    if not (na.startswith(prefix) and nb.startswith(prefix)):
                        continue
                    d = float(item.dist)
                    if d < worst_dist:
                        worst_dist = d
                        worst_pt = item.pos.copy()
                        worst_norm = item.frame[:3].copy()
                        worst_bodies = (ba, bb)
                if worst_bodies is not None and worst_pt is not None and worst_norm is not None:
                    ja = np.empty((3, fk.model.nv), dtype=float)
                    jb = np.empty((3, fk.model.nv), dtype=float)
                    fk.mujoco.mj_jac(fk.model, data, ja, None, worst_pt, worst_bodies[0])
                    fk.mujoco.mj_jac(fk.model, data, jb, None, worst_pt, worst_bodies[1])
                    res_parts.append(np.array([cfg.w_collision * (worst_dist - cfg.collision_clearance_m)]))
                    jac_parts.append(cfg.w_collision * (worst_norm @ (jb - ja)[:, fk.dofs])[None, :])
                else:
                    res_parts.append(np.array([0.0]))
                    jac_parts.append(np.zeros((1, 7), dtype=float))

            res = np.concatenate(res_parts)
            jac = np.vstack(jac_parts)
            cache.update(q=q.copy(), res=res, jac=jac)
            return res, jac

        sol = least_squares(
            lambda q: evaluate(q)[0],
            q_init,
            jac=lambda q: evaluate(q)[1],
            bounds=(lower, upper),
            max_nfev=45,
            ftol=1e-7,
            xtol=1e-7,
            gtol=1e-7,
        )
        q_opt = np.clip(sol.x, lower, upper)
        p_fk, quat_fk = fk.compute(np.rad2deg(q_opt))
        pos_err = float(np.linalg.norm(p_fk - desired_p))
        ori_err = float(np.rad2deg((Rotation.from_quat(quat_fk).inv() * Rotation.from_matrix(desired_r)).magnitude()))

        # Compute manipulability index sqrt(det(J J^T)) for diagnostics
        jp_end, jr_end = fk.jacobian()
        j6 = np.vstack((jp_end, jr_end))
        sv = np.linalg.svd(j6, compute_uv=False)
        manip = float(np.prod(sv))

        return np.rad2deg(q_opt), {
            "position_error_m": pos_err,
            "orientation_error_deg": ori_err,
            "manipulability": manip,
            "gimbal_proximity": float(np.exp(-((q_opt[5] / np.deg2rad(14.0)) ** 2))),
        }

    def _resolve_collisions_jointly(
        self,
        nominal_deg: dict[str, np.ndarray],
        targets: dict[str, np.ndarray],
        elbows: dict[str, np.ndarray],
    ) -> tuple[dict[str, np.ndarray], bool]:
        """Coupled 14-DoF collision-aware refinement when static or swept contact occurs."""
        sim = self.sim
        model, data, mj = sim.model, sim.data, sim.mujoco
        dofs = np.concatenate([sim.arms[s].solver.fk_solver.dofs for s in self.active])
        sites = {s: model.site(f"{s}/tcp_site").id for s in self.active}

        prev_by_side = {
            s: np.deg2rad(self.last_valid_deg[s]) if not self.history[s] else self.history[s][-1]
            for s in self.active
        }
        q_seed = np.deg2rad(np.concatenate([nominal_deg[s][:7] for s in self.active]))
        q_prev_all = np.concatenate([prev_by_side[s] for s in self.active])
        lower = np.concatenate([np.maximum(self.lower_rad_by_side[s], prev_by_side[s] - self.max_step_rad) for s in self.active])
        upper = np.concatenate([np.minimum(self.upper_rad_by_side[s], prev_by_side[s] + self.max_step_rad) for s in self.active])
        q = np.clip(q_seed, lower, upper)

        def unpack(q_vec: np.ndarray) -> dict[str, np.ndarray]:
            out = {s: row.copy() for s, row in nominal_deg.items()}
            for i, s in enumerate(self.active):
                out[s][:7] = np.rad2deg(q_vec[7 * i : 7 * (i + 1)])
            return out

        for start_q in (q_seed, q_prev_all):
            q = np.clip(start_q, lower, upper)
            for _ in range(30):
                row = unpack(q)
                set_angles(sim, row)
                hits = contact_details(sim)
                sweep_hit = swept_contact(sim, self.previous_row, row, spacing_deg=self.cfg.swept_spacing_deg)

                def eval_joint(q_vec: np.ndarray) -> tuple[np.ndarray, np.ndarray | None, bool, float]:
                    r_vec = unpack(q_vec)
                    set_angles(sim, r_vec)
                    tcp_good = True
                    rp, jp_list = [], []
                    for s, site_id in sites.items():
                        p_err = targets[s][:3, 3] - data.site_xpos[site_id]
                        r_cur = data.site_xmat[site_id].reshape(3, 3)
                        r_err = (Rotation.from_matrix(targets[s][:3, :3]) * Rotation.from_matrix(r_cur).inv()).as_rotvec()
                        if (
                            np.linalg.norm(p_err) > self.cfg.position_tolerance_m
                            or np.rad2deg(np.linalg.norm(r_err)) > self.cfg.orientation_tolerance_deg
                        ):
                            tcp_good = False
                        jp, jr = np.empty((3, model.nv)), np.empty((3, model.nv))
                        mj.mj_jacSite(model, data, jp, jr, site_id)
                        rp.extend((self.cfg.w_pos * p_err, self.cfg.w_ori * r_err))
                        jp_list.extend((self.cfg.w_pos * jp[:, dofs], self.cfg.w_ori * jr[:, dofs]))
                        if s in elbows:
                            b_id = sim.arms[s].solver.fk_solver.elbow
                            mj.mj_jacBody(model, data, jp, jr, b_id)
                            rp.append(self.cfg.w_posture_elbow * (elbows[s] - data.xpos[b_id]))
                            jp_list.append(self.cfg.w_posture_elbow * jp[:, dofs])
                    rp.append(0.5 * (q_seed - q_vec))
                    jp_list.append(0.5 * np.eye(len(q_vec)))
                    strongest: dict[tuple[int, int], tuple[float, np.ndarray, np.ndarray]] = {}
                    min_dist = self.cfg.collision_clearance_m
                    for item, _, bodies, _ in contacts(sim, within_m=self.cfg.collision_clearance_m):
                        d = float(item.dist)
                        min_dist = min(min_dist, d)
                        if bodies not in strongest or d < strongest[bodies][0]:
                            strongest[bodies] = (d, item.pos.copy(), item.frame[:3].copy())
                    for bodies, (dist_m, pt, normal) in strongest.items():
                        rp.append(np.array([self.cfg.w_collision * (self.cfg.collision_clearance_m - dist_m)]))
                        ja, jb = np.empty((3, model.nv)), np.empty((3, model.nv))
                        mj.mj_jac(model, data, ja, None, pt, bodies[0])
                        mj.mj_jac(model, data, jb, None, pt, bodies[1])
                        jp_list.append(self.cfg.w_collision * (normal @ (jb - ja)[:, dofs])[None, :])
                    return np.concatenate(rp), np.vstack(jp_list), tcp_good, min_dist

                res, jac, tcp_ok, min_d = eval_joint(q)
                if tcp_ok and not hits and not sweep_hit and min_d >= 0.001:
                    return row, True
                delta = np.linalg.lstsq(jac, res, rcond=1e-4)[0]
                delta *= min(1.0, 0.12 / max(float(np.abs(delta).max()), 1e-12))
                cost = float(res @ res)
                for scale in (1.0, 0.5, 0.2):
                    trial = np.clip(q + scale * delta, lower, upper)
                    r_t, _, _, _ = eval_joint(trial)
                    if float(r_t @ r_t) < cost - 1e-10:
                        q = trial
                        break
                else:
                    break

        final_row = unpack(q)
        set_angles(sim, final_row)
        hits = contact_details(sim)
        sweep_hit = swept_contact(sim, self.previous_row, final_row, spacing_deg=self.cfg.swept_spacing_deg)
        return final_row, (not hits and not sweep_hit)

    def step(
        self,
        targets: dict[str, np.ndarray],
        *,
        elbows: dict[str, np.ndarray] | None = None,
        grippers_deg: dict[str, float] | None = None,
        parked_deg: dict[str, np.ndarray] | None = None,
        is_initial: bool = False,
    ) -> dict[str, Any]:
        """Solve one frame across active arms, enforce limits & tolerances, and avoid collisions."""
        elbows = elbows or {}
        grippers = grippers_deg or {}
        parked = parked_deg or {}

        candidate: dict[str, np.ndarray] = {}
        diag: dict[str, dict[str, Any]] = {}
        for s in ("left", "right"):
            if s not in self.active:
                q_park = np.asarray(parked.get(s, np.r_[self.last_valid_deg[s], 0.0]), dtype=float)
                candidate[s] = q_park
                diag[s] = {"valid": True, "ik_status": "parked", "failure_kind": None, "position_error_m": 0.0, "orientation_error_deg": 0.0}
                continue
            q7_deg, info = self._solve_single_arm(
                s, validate_pose(targets[s]), elbows.get(s), is_initial=is_initial
            )
            candidate[s] = np.r_[q7_deg, float(grippers.get(s, 0.0))]
            diag[s] = info

        # Evaluate modeled static + swept collision
        prev_full = self.previous_row
        set_angles(self.sim, candidate)
        hits = contact_details(self.sim)
        sweep_hit = None if is_initial else swept_contact(self.sim, prev_full, candidate, spacing_deg=self.cfg.swept_spacing_deg)
        collision_resolved = True
        if hits or sweep_hit:
            refined, collision_resolved = self._resolve_collisions_jointly(candidate, targets, elbows)
            for s in self.active:
                candidate[s][:7] = refined[s][:7]
                p_fk, q_fk = self.sim.arms[s].solver.fk_solver.compute(candidate[s][:7])
                diag[s]["position_error_m"] = float(np.linalg.norm(p_fk - targets[s][:3, 3]))
                diag[s]["orientation_error_deg"] = float(
                    np.rad2deg((Rotation.from_quat(q_fk).inv() * Rotation.from_matrix(targets[s][:3, :3])).magnitude())
                )
            set_angles(self.sim, candidate)
            hits = contact_details(self.sim)
            sweep_hit = None if is_initial else swept_contact(self.sim, prev_full, candidate, spacing_deg=self.cfg.swept_spacing_deg)

        # Verify reachability and tolerances honestly — NEVER shrink unreachable targets!
        all_valid = True
        for s in self.active:
            info = diag[s]
            pos_ok = info["position_error_m"] <= self.cfg.position_tolerance_m
            ori_ok = info["orientation_error_deg"] <= self.cfg.orientation_tolerance_deg
            col_ok = not hits and not sweep_hit
            if not pos_ok:
                info["valid"] = False
                info["failure_kind"] = "unreachable"
                info["ik_status"] = f"position error {info['position_error_m'] * 1000:.1f} mm > {self.cfg.position_tolerance_m * 1000:.1f} mm"
                all_valid = False
            elif not ori_ok:
                info["valid"] = False
                info["failure_kind"] = "orientation_error"
                info["ik_status"] = f"orientation error {info['orientation_error_deg']:.1f} deg > {self.cfg.orientation_tolerance_deg:.1f} deg"
                all_valid = False
            elif not col_ok:
                info["valid"] = False
                info["failure_kind"] = "collision"
                info["ik_status"] = "collision_detected"
                all_valid = False
            else:
                info["valid"] = True
                info["failure_kind"] = None
                info["ik_status"] = "OK"

        # Keep both arms and jaw angles together through the same collision verdict.
        final_joints = candidate if all_valid else {s: value.copy() for s, value in prev_full.items()}
        for s in self.active:
            if not all_valid and diag[s]["valid"]:
                diag[s].update(valid=False, failure_kind="paired_frame_rejected", ik_status="Held both grippers")
            self.last_valid_deg[s] = final_joints[s][:7].copy()
            self.history[s] = [*self.history[s][-2:], np.deg2rad(final_joints[s][:7])]
        self.previous_row = {s: value.copy() for s, value in final_joints.items()}

        set_angles(self.sim, final_joints)
        return {
            "joints_deg": final_joints,
            "arms": diag,
            "all_valid": all_valid,
            "collisions": hits,
            "swept_contact": sweep_hit,
            "collision_resolved": collision_resolved,
        }

    def close(self) -> None:
        self.sim.model.geom_margin[:] = self.saved_margin


def optimize_episode_trajectory(
    sim: FullMujocoSimulation,
    fps: float,
    targets_seq: list[dict[str, np.ndarray]],
    *,
    active_sides: tuple[str, ...] = ("left", "right"),
    elbows_seq: list[dict[str, np.ndarray]] | None = None,
    grippers_seq: list[dict[str, float]] | None = None,
    parked_deg: dict[str, np.ndarray] | None = None,
    config: TemporalIKConfig | None = None,
    max_tcp_deviation_m: float = 0.008,
) -> list[dict[str, Any]]:
    """Whole-episode sparse trajectory optimization seeded from Temporal7DoFIK.

    Simultaneously optimizes all ``T`` frames per active arm to minimize jerk, acceleration,
    singularity wind-up, and joint velocity while strictly preserving TCP grasp/place fidelity
    and verifying zero static/swept collisions.
    """
    cfg = config or TemporalIKConfig()
    n = len(targets_seq)
    if n < 2:
        raise ValueError("Trajectory optimization requires at least 2 frames")

    solver = Temporal7DoFIK(sim, fps, active_sides=active_sides, config=cfg)
    try:
        # 1. Sequential warm start
        warm_steps: list[dict[str, Any]] = []
        for k in range(n):
            warm_steps.append(
                solver.step(
                    targets_seq[k],
                    elbows=elbows_seq[k] if elbows_seq else None,
                    grippers_deg=grippers_seq[k] if grippers_seq else None,
                    parked_deg=parked_deg,
                    is_initial=(k == 0),
                )
            )

        # If sequential pass had unreachable/collision failures, return warm steps without hiding failure
        if not all(st["all_valid"] for st in warm_steps) or n < 5:
            return warm_steps

        # 2. Global banded sparse refinement per active arm (keeping TCP within tight error budget!)
        dt = 1.0 / max(float(fps), 1.0)
        refined_q: dict[str, np.ndarray] = {}

        for side in active_sides:
            lo_deg, hi_deg = cfg.bounds_deg_for(side)
            lower_b = np.deg2rad(lo_deg)
            upper_b = np.deg2rad(hi_deg)
            fk = sim.arms[side].solver.fk_solver
            initial_angles = np.deg2rad(np.asarray([st["joints_deg"][side][:7] for st in warm_steps], dtype=float))
            x0 = np.clip(initial_angles.ravel(), np.tile(lower_b, n) + 1e-6, np.tile(upper_b, n) - 1e-6)
            lower = np.tile(lower_b, n)
            upper = np.tile(upper_b, n)

            # Build sparsity pattern: each frame k depends only on angles[k] (TCP/elbow/singularity)
            # and smoothness blocks depend on angles[k-2..k+1]
            row_count = n * (3 + 3 + 7) + (n - 1) * 7 + (n - 2) * 7 + (n - 3) * 7
            sparsity = lil_matrix((row_count, n * 7), dtype=int)
            r_ptr = 0
            # TCP pos (3) + ori (3) + roll-reg (7) per frame
            for k in range(n):
                sparsity[r_ptr : r_ptr + 13, 7 * k : 7 * (k + 1)] = 1
                r_ptr += 13
            # Vel (n-1)*7
            for k in range(n - 1):
                for j in range(7):
                    sparsity[r_ptr + j, 7 * k + j] = 1
                    sparsity[r_ptr + j, 7 * (k + 1) + j] = 1
                r_ptr += 7
            # Acc (n-2)*7
            for k in range(n - 2):
                for j in range(7):
                    sparsity[r_ptr + j, 7 * k + j] = 1
                    sparsity[r_ptr + j, 7 * (k + 1) + j] = 1
                    sparsity[r_ptr + j, 7 * (k + 2) + j] = 1
                r_ptr += 7
            # Jerk (n-3)*7
            for k in range(n - 3):
                for j in range(7):
                    sparsity[r_ptr + j, 7 * k + j] = 1
                    sparsity[r_ptr + j, 7 * (k + 1) + j] = 1
                    sparsity[r_ptr + j, 7 * (k + 2) + j] = 1
                    sparsity[r_ptr + j, 7 * (k + 3) + j] = 1
                r_ptr += 7

            desired_p = np.asarray([targets_seq[k][side][:3, 3] for k in range(n)], dtype=float)
            desired_r = [targets_seq[k][side][:3, :3] for k in range(n)]
            vel_scale = max(np.deg2rad(cfg.max_joint_vel_deg_s), 1e-3)
            acc_scale = max(np.deg2rad(cfg.max_joint_acc_deg_s2), 1e-3)
            jerk_scale = max(np.deg2rad(cfg.max_joint_jerk_deg_s3), 1e-3)

            def traj_residuals(
                x: np.ndarray,
                fk=fk,
                desired_p=desired_p,
                desired_r=desired_r,
                initial_angles=initial_angles,
                vel_scale=vel_scale,
                acc_scale=acc_scale,
                jerk_scale=jerk_scale,
            ) -> np.ndarray:
                angles = x.reshape(n, 7)
                out = []
                # Frame-wise TCP + singularity regularization
                for k in range(n):
                    fk.set_joints(np.rad2deg(angles[k]))
                    data = fk.data
                    p = data.site_xpos[fk.site]
                    rmat = data.site_xmat[fk.site].reshape(3, 3)
                    out.append(cfg.w_pos * (p - desired_p[k]))
                    out.append(cfg.w_ori * Rotation.from_matrix(rmat @ desired_r[k].T).as_rotvec())
                    q5 = float(angles[k, 5])
                    g_prox = float(np.exp(-((q5 / np.deg2rad(14.0)) ** 2)))
                    w_reg = np.full(7, 0.005)
                    w_reg[4] = 0.02 + 0.08 * g_prox
                    w_reg[6] = 0.02 + 0.08 * g_prox
                    out.append(w_reg * (angles[k] - initial_angles[k]))

                # Temporal smoothness (normalized vel, acc, jerk)
                vel = np.diff(angles, axis=0) / (dt * vel_scale)
                out.append((cfg.w_vel * 1.5 * vel).ravel())
                acc = np.diff(angles, n=2, axis=0) / ((dt**2) * acc_scale)
                out.append((cfg.w_acc * 2.0 * acc).ravel())
                jerk = np.diff(angles, n=3, axis=0) / ((dt**3) * jerk_scale)
                out.append((cfg.w_jerk * 2.5 * jerk).ravel())
                return np.concatenate(out)

            sol = least_squares(
                traj_residuals,
                x0,
                bounds=(lower, upper),
                jac_sparsity=sparsity,
                max_nfev=25,
                ftol=1e-4,
                xtol=1e-4,
            )
            optimized_angles = sol.x.reshape(n, 7)

            # Verify every frame stays within TCP tolerances & velocity limit; fallback per-segment if needed
            max_step_rad = np.deg2rad(solver.max_step_deg)
            steps_ok = np.all(np.abs(np.diff(optimized_angles, axis=0)) <= max_step_rad + 1e-5)
            for order, limit in ((2, cfg.max_joint_acc_deg_s2), (3, cfg.max_joint_jerk_deg_s3)):
                steps_ok = steps_ok and np.all(np.abs(np.diff(optimized_angles, n=order, axis=0)) <= np.deg2rad(limit) * dt**order)
            tcp_ok = True
            for k in range(n):
                p_fk, q_fk = fk.compute(np.rad2deg(optimized_angles[k]))
                p_warm, _ = fk.compute(np.rad2deg(initial_angles[k]))
                if (
                    np.linalg.norm(p_fk - desired_p[k]) > cfg.position_tolerance_m
                    or np.linalg.norm(p_fk - p_warm) > max_tcp_deviation_m
                    or np.rad2deg((Rotation.from_quat(q_fk).inv() * Rotation.from_matrix(desired_r[k])).magnitude())
                    > cfg.orientation_tolerance_deg
                ):
                    tcp_ok = False
                    break
            refined_q[side] = np.rad2deg(optimized_angles if (steps_ok and tcp_ok) else initial_angles)

        # 3. Verify static & swept collision across all frames of refined trajectory
        final_steps: list[dict[str, Any]] = []
        prev_row: dict[str, np.ndarray] | None = None
        for k in range(n):
            row: dict[str, np.ndarray] = {}
            for s in ("left", "right"):
                grip = float(grippers_seq[k][s]) if (grippers_seq and s in grippers_seq[k]) else 0.0
                if s in active_sides:
                    row[s] = np.r_[refined_q[s][k], grip]
                else:
                    row[s] = np.asarray(parked_deg.get(s, np.zeros(8)) if parked_deg else np.zeros(8), dtype=float)
            set_angles(sim, row)
            hits = contact_details(sim)
            sweep = (
                swept_contact(sim, prev_row, row, spacing_deg=cfg.swept_spacing_deg) if prev_row is not None else None
            )
            if hits or sweep:
                # If global smoothing introduced a contact, revert cleanly to collision-free warm_steps
                return warm_steps
            prev_row = row

            arms_info = {}
            for s in ("left", "right"):
                if s not in active_sides:
                    arms_info[s] = warm_steps[k]["arms"][s]
                    continue
                p_fk, q_fk = sim.arms[s].solver.fk_solver.compute(row[s][:7])
                arms_info[s] = {
                    "valid": True,
                    "ik_status": "OK_trajectory_opt",
                    "failure_kind": None,
                    "position_error_m": float(np.linalg.norm(p_fk - targets_seq[k][s][:3, 3])),
                    "orientation_error_deg": float(
                        np.rad2deg(
                            (
                                Rotation.from_quat(q_fk).inv() * Rotation.from_matrix(targets_seq[k][s][:3, :3])
                            ).magnitude()
                        )
                    ),
                }
            final_steps.append(
                {
                    "joints_deg": row,
                    "arms": arms_info,
                    "all_valid": True,
                    "collisions": [],
                    "swept_contact": None,
                    "collision_resolved": True,
                }
            )
        return final_steps
    finally:
        solver.close()
