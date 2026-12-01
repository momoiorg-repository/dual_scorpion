"""Coupled, contact-aware refinements and diagnostics for the Full CAD model."""

from collections import Counter

import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import SUFFIX

SIDES = tuple(SUFFIX)


def contacts(sim, *, within_m=0.0):
    model, data = sim.model, sim.data
    for item in data.contact[: data.ncon]:
        if item.dist >= within_m or np.any(item.geom < 0):
            continue
        ids = tuple(map(int, item.geom))
        bodies = tuple(int(model.geom_bodyid[index]) for index in ids)
        links = [model.body(body).name for body in bodies]
        obstacle = any(link.startswith("obstacle/") for link in links)
        if obstacle and not any(model.body_weldid[body] for body in bodies):
            continue  # Static mounting base against its support.
        side_tags = {link[:2] for link in links}
        category = (
            "inter_arm"
            if side_tags == {"l_", "r_"}
            else "obstacle"
            if obstacle
            else "floor"
            if "world" in links
            else "self"
        )
        yield item, ids, bodies, category


def contact_details(sim):
    rows = []
    for item, ids, bodies, category in contacts(sim, within_m=-1e-9):
        rows.append(
            {
                "links": [sim.model.body(idx).name for idx in bodies],
                "geoms": [sim.model.geom(idx).name for idx in ids],
                "position_m": item.pos.tolist(),
                "normal": item.frame[:3].tolist(),
                "distance_m": float(item.dist),
                "penetration_m": -float(item.dist),
                "category": category,
                "adjacent": any(sim.model.body_parentid[a] == b for a, b in (bodies, bodies[::-1])),
            }
        )
    return rows


def set_angles(sim, joints):
    for side in SIDES:
        q = np.asarray(joints[side], dtype=float)
        sim.data.qpos[sim.qpos_indices[side][: len(q)]] = np.deg2rad(q)
    sim.mujoco.mj_forward(sim.model, sim.data)


def swept_contact(sim, first, last, *, spacing_deg=0.5):
    a, b = ({side: np.asarray(row[side], dtype=float) for side in SIDES} for row in (first, last))
    count = max(1, int(np.ceil(max(np.abs(b[s] - a[s]).max() for s in SIDES) / spacing_deg)))
    for i in range(count + 1):
        fraction = i / count
        set_angles(sim, {s: a[s] + (b[s] - a[s]) * fraction for s in SIDES})
        hit = contact_details(sim)
        if hit:
            return {"fraction": fraction, "contacts": hit}
    return None


class CollisionDistance:
    """Minimum signed distance in a bounded search over MuJoCo collision pairs."""

    limit_m = 0.025

    def __init__(self, sim):
        self.sim = sim
        model = sim.model
        active = np.flatnonzero((model.geom_contype != 0) | (model.geom_conaffinity != 0))
        first, second = np.triu_indices(len(active), k=1)
        a, b = active[first], active[second]
        ba, bb = model.geom_bodyid[a], model.geom_bodyid[b]
        masks = (model.geom_contype[a] & model.geom_conaffinity[b]) | (
            model.geom_contype[b] & model.geom_conaffinity[a]
        )
        pairs = (np.minimum(ba, bb).astype(np.int64) << 16) + np.maximum(ba, bb)
        valid = (masks != 0) & (model.body_weldid[ba] != model.body_weldid[bb])
        valid &= ~np.isin(pairs, model.exclude_signature)
        self.a, self.b = a[valid], b[valid]
        plane = sim.mujoco.mjtGeom.mjGEOM_PLANE
        self.plane = (model.geom_type[self.a] == plane) | (model.geom_type[self.b] == plane)
        self.radius = model.geom_rbound[self.a] + model.geom_rbound[self.b]

    def measure(self, hits):
        if hits:
            return min(hit["distance_m"] for hit in hits)
        sim = self.sim
        pos = sim.data.geom_xpos
        lower = np.linalg.norm(pos[self.a] - pos[self.b], axis=1) - self.radius
        # A plane has no enclosing sphere; use the normal direction instead.
        a, b = self.a[self.plane], self.b[self.plane]
        flip = sim.model.geom_type[a] != sim.mujoco.mjtGeom.mjGEOM_PLANE
        plane, other = np.where(flip, b, a), np.where(flip, a, b)
        normal = sim.data.geom_xmat[plane].reshape(-1, 3, 3)[:, :, 2]
        lower[self.plane] = np.sum((pos[other] - pos[plane]) * normal, axis=1) - sim.model.geom_rbound[other]
        best = self.limit_m
        for index in np.flatnonzero(lower < self.limit_m):
            if lower[index] < best:
                best = min(
                    best,
                    sim.mujoco.mj_geomDistance(
                        sim.model, sim.data, int(self.a[index]), int(self.b[index]), best, None
                    ),
                )
        return float(best)


class ContactIK:
    """Seed from existing IK, then resolve both arm chains against local contact Jacobians."""

    def __init__(self, simulation, tolerance_m, orientation_deg, max_step_deg, active=SIDES):
        self.sim = simulation
        self.active = tuple(active)
        self.position_tolerance = tolerance_m
        self.orientation_tolerance = np.deg2rad(orientation_deg)
        self.step = max_step_deg
        self.clearance = 0.002
        self.preview_gap = 0.001
        self.dofs = np.concatenate([simulation.arms[s].solver.fk_solver.dofs for s in self.active])
        self.sites = {side: simulation.model.site(f"{side}/tcp_site").id for side in self.active}
        self.previous = None
        self.previous_delta = None
        self.margin = simulation.model.geom_margin.copy()
        collidable = (simulation.model.geom_contype != 0) | (simulation.model.geom_conaffinity != 0)
        simulation.model.geom_margin[collidable] = np.maximum(self.margin[collidable], self.clearance)

    def _state(self, row, targets, elbows, seed, prediction, *, jacobian):
        sim = self.sim
        model, data, mj = sim.model, sim.data, sim.mujoco
        set_angles(sim, row)
        residuals, matrices, distances, tcp_errors = [], [], [], []
        for side, site in self.sites.items():
            p = targets[side][:3, 3] - data.site_xpos[site]
            r = (
                Rotation.from_matrix(targets[side][:3, :3])
                * Rotation.from_matrix(data.site_xmat[site].reshape(3, 3)).inv()
            ).as_rotvec()
            tcp_errors.append((np.linalg.norm(p), np.linalg.norm(r)))
            residuals.extend((p, 0.065 * r))
            if jacobian:
                jp, jr = np.empty((3, model.nv)), np.empty((3, model.nv))
                mj.mj_jacSite(model, data, jp, jr, site)
                matrices.extend((jp[:, self.dofs], 0.065 * jr[:, self.dofs]))
            if side in elbows:
                body = sim.arms[side].solver.fk_solver.elbow
                residuals.append(0.16 * (elbows[side] - data.xpos[body]))
                if jacobian:
                    mj.mj_jacBody(model, data, jp, jr, body)
                    matrices.append(0.16 * jp[:, self.dofs])
        q = np.deg2rad(np.concatenate([row[s][:7] for s in self.active]))
        for weight, preferred in ((0.004, seed), (0.01, prediction)):
            residuals.append(weight * (preferred - q))
            if jacobian:
                matrices.append(weight * np.eye(len(q)))
        strongest = {}
        for item, _, bodies, _ in contacts(sim, within_m=self.clearance):
            value = float(item.dist)
            if bodies not in strongest or value < strongest[bodies][0]:
                strongest[bodies] = (value, item.pos.copy(), item.frame[:3].copy())
        for bodies, (distance, point, normal) in strongest.items():
            distances.append(distance)
            residuals.append([12 * (self.clearance - distance)])
            if jacobian:
                a, b = np.empty((3, model.nv)), np.empty((3, model.nv))
                mj.mj_jac(model, data, a, None, point, bodies[0])
                mj.mj_jac(model, data, b, None, point, bodies[1])
                matrices.append(12 * (normal @ (b - a)[:, self.dofs])[None, :])
        v = np.concatenate(residuals)
        return (
            v,
            np.vstack(matrices) if jacobian else None,
            min(distances, default=self.clearance),
            tcp_errors,
        )

    def refine(self, nominal, targets, elbows=None):
        elbows = elbows or {}
        nominal = {s: np.array(nominal[s], dtype=float) for s in SIDES}
        seed = np.deg2rad(np.concatenate([nominal[s][:7] for s in self.active]))
        prev = (
            np.deg2rad(np.concatenate([self.previous[s][:7] for s in self.active]))
            if self.previous is not None
            else None
        )
        lower, upper = (
            np.maximum(-np.pi, prev - np.deg2rad(self.step)) if prev is not None else -np.pi,
            (np.minimum(np.pi, prev + np.deg2rad(self.step)) if prev is not None else np.pi),
        )
        prediction = prev + self.previous_delta if prev is not None else seed

        def unpack(q):
            row = {s: nominal[s].copy() for s in SIDES}
            for i, side in enumerate(self.active):
                row[side][:7] = np.rad2deg(q[7 * i : 7 * (i + 1)])
            return row

        def accepted(row, clearance, tcp_errors):
            return (
                clearance >= self.preview_gap
                and all(
                    p <= self.position_tolerance and r <= self.orientation_tolerance for p, r in tcp_errors
                )
                and (self.previous is None or not swept_contact(self.sim, self.previous, row))
            )

        for start in (seed,) if prev is None else (seed, prev):
            q = np.clip(start, lower, upper)
            for _ in range(25):
                row = unpack(q)
                residual, jacobian, clearance, tcp = self._state(
                    row, targets, elbows, seed, prediction, jacobian=True
                )
                if accepted(row, clearance, tcp):
                    self.previous_delta = q - prev if prev is not None else np.zeros(len(q))
                    self.previous = row
                    return row, {"accepted": True, "clearance_lower_bound_m": clearance}
                delta = np.linalg.lstsq(jacobian, residual, rcond=1e-4)[0]
                delta *= min(1.0, 0.12 / max(1e-12, np.abs(delta).max()))
                cost = residual @ residual
                for scale in (1.0, 0.5, 0.2):
                    trial = np.clip(q + scale * delta, lower, upper)
                    r, _, _, _ = self._state(unpack(trial), targets, elbows, seed, prediction, jacobian=False)
                    if r @ r < cost - 1e-12:
                        q = trial
                        break
                else:
                    break
        return nominal, {"accepted": False, "reason": "no swept collision-free IK within TCP tolerances"}

    def close(self):
        self.sim.model.geom_margin[:] = self.margin


def summarize_contacts(rows):
    return {
        "contact_count": len(rows),
        "contact_frames": len({row["frame"] for row in rows}),
        "categories": dict(Counter(row["category"] for row in rows)),
        "link_pairs": dict(Counter(" / ".join(row["links"]) for row in rows)),
        "worst_penetration_m": max((row["penetration_m"] for row in rows), default=0),
    }
