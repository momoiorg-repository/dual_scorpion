"""Recompute and visualize contact from archived Full CAD IK plans."""

import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from ..full_mujoco import FullMujocoSimulation, full_model_path
from ..geometry import pose
from . import gripper_bundle as bundle
from .contact_ik import SIDES, ContactIK, contact_details, set_angles, summarize_contacts, swept_contact
from .gripper_calibration import errors

MODES = ("default", "position-only", "hand-6dof", "hand-6dof-upper-arm")


def _geometry_sources(config, sampled_links, compiled):
    mjcf = Path(full_model_path(config["robot"]))
    compiled_urdf = mjcf.parent.parent / "urdf/scorpion.urdf"
    model = ET.parse(mjcf).getroot()
    assets = {mesh.attrib["name"]: mesh.get("file") for mesh in model.findall("asset/mesh")}
    excludes = [item.attrib for item in model.findall("contact/exclude")]
    urdf = ET.parse(compiled_urdf).getroot()
    meshdir = model.find("compiler").get("meshdir", "")
    joint_agreement = []
    for joint in urdf.findall("joint[@type='continuous']"):
        name = joint.attrib["name"]
        source = joint.find("origin")
        child = joint.find("child").attrib["link"]
        body = compiled.body(child)
        joint_agreement.append(
            {
                "joint": name,
                "parent_matches": compiled.body(body.parentid[0]).name == joint.find("parent").attrib["link"],
                "child_matches": bool(compiled.joint(name).bodyid[0] == body.id),
                "origin_delta_m": float(
                    np.linalg.norm(body.pos - np.fromstring(source.attrib["xyz"], sep=" "))
                ),
                "orient_delta_deg": float(
                    np.rad2deg(
                        (
                            Rotation.from_quat(body.quat, scalar_first=True).inv()
                            * Rotation.from_euler("xyz", np.fromstring(source.attrib["rpy"], sep=" "))
                        ).magnitude()
                    )
                ),
                "axis_delta": float(
                    np.linalg.norm(
                        compiled.joint(name).axis - np.fromstring(joint.find("axis").attrib["xyz"], sep=" ")
                    )
                ),
            }
        )
    mesh_sources = {}
    for body in model.iter("body"):
        name = body.get("name")
        if name not in sampled_links:
            continue
        candidates = [
            {
                "geom": g.get("name"),
                "mesh": assets.get(g.get("mesh")),
                "type": g.get("type", "mesh"),
                "group": g.get("group"),
            }
            for g in body.findall("geom")
            if g.get("contype") != "0"
        ]
        link = next((item for item in urdf.findall("link") if item.get("name") == name), None)
        collision = (
            {}
            if link is None
            else {
                node.attrib["name"]: mesh.attrib["filename"]
                for node in link.findall("collision")
                if (mesh := node.find("geometry/mesh")) is not None
            }
        )
        matches = {}
        for row in candidates:
            if row["geom"] not in collision or not row["mesh"]:
                continue
            a = mjcf.parent / meshdir / row["mesh"]
            b = compiled_urdf.parent / collision[row["geom"]]
            matches[row["geom"]] = bool(a.is_file() and b.is_file() and bundle.digest(a) == bundle.digest(b))
        mesh_sources[name] = {
            "mjcf": candidates,
            "urdf": collision,
            "same_named_mesh_content_matches": matches,
        }
    mesh_sources_missing = sorted(
        {
            src["mesh"]
            for link in mesh_sources.values()
            for src in link["mjcf"]
            if src["mesh"] and not (mjcf.parent / meshdir / src["mesh"]).is_file()
        }
    )
    return {
        "mjcf": str(mjcf),
        "mjcf_sha256": bundle.digest(mjcf),
        "urdf": str(compiled_urdf),
        "urdf_sha256": bundle.digest(compiled_urdf),
        "mesh_sources": mesh_sources,
        "missing_mjcf_meshes": mesh_sources_missing,
        "excludes": excludes,
        "joint_agreement": joint_agreement,
    }


def _snapshot(sim):
    return {
        side: np.array([sim.data.body(f"{side[0]}_link_{i}").xpos.copy() for i in range(1, 9)])
        for side in SIDES
    }


def _draw(path, frames):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if not frames:
        return
    fig, axes = plt.subplots(len(frames), 2, figsize=(10, max(4, 3.1 * len(frames))), squeeze=False)
    for (mode, index, points, hits), axes_row in zip(frames, axes, strict=True):
        contact = np.asarray([item["position_m"] for item in hits])
        for ax, y, label in ((axes_row[0], 1, "Y"), (axes_row[1], 2, "Z")):
            for side, color in (("left", "tab:blue"), ("right", "tab:orange")):
                xyz = points[side]
                ax.plot(xyz[:, 0], xyz[:, y], "o-", label=side, color=color, alpha=0.8)
            ax.scatter(contact[:, 0], contact[:, y], marker="x", color="red", label="MuJoCo contact")
            ax.set(xlabel="X (m)", ylabel=f"{label} (m)", title=f"{mode}, frame {index}")
            ax.axis("equal")
            ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _draw_timeline(path, rows, corrected):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(10, 3.5))
    for mode in MODES:
        peak = {}
        for item in rows:
            if item["mode"] == mode:
                peak[item["time_s"]] = max(peak.get(item["time_s"], 0), item["penetration_m"] * 1000)
        ax.scatter(peak.keys(), peak.values(), s=14, alpha=0.65, label=mode)
    ax.plot(
        [item["time_s"] for item in corrected],
        [max((hit["penetration_m"] * 1000 for hit in item["contacts"]), default=0) for item in corrected],
        color="black",
        linewidth=1,
        label="collision-aware",
    )
    ax.set(xlabel="Episode time (s)", ylabel="Peak penetration (mm)")
    ax.legend(loc="best", ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def audit(config, archive, output):
    archive, output = Path(archive), Path(output)
    output.mkdir(parents=True, exist_ok=False)
    metadata = json.loads((archive / "metadata.json").read_text())
    sim = FullMujocoSimulation(config["robot"], gui=False)
    all_rows, pictures, metrics, corrected = [], [], {}, []
    try:
        for mode in MODES:
            saved = json.loads((archive / mode.replace("-", "_") / "plan.json").read_text())
            if saved["mujoco_model_sha256"] != bundle.digest(Path(full_model_path(config["robot"]))):
                raise ValueError("Archive and selected Full CAD MuJoCo model differ")
            rows, worst = [], None
            for index, frame in enumerate(saved["frames"]):
                joints = {s: [*frame["arms"][s]["joint_deg"], 0] for s in SIDES}
                set_angles(sim, joints)
                hit = contact_details(sim)
                for item in hit:
                    rows.append({"mode": mode, "frame": index, "time_s": frame["time_s"], **item})
                if hit and (worst is None or max(x["penetration_m"] for x in hit) > worst[0]):
                    worst = (max(x["penetration_m"] for x in hit), (mode, index, _snapshot(sim), hit))
            if worst:
                pictures.append(worst[1])
            metrics[mode] = summarize_contacts(rows)
            all_rows.extend(rows)
        baseline = json.loads((archive / "hand_6dof_upper_arm" / "plan.json").read_text())
        refiner = ContactIK(
            sim,
            config["robot"]["position_tolerance_m"],
            metadata["orientation_tolerance_deg"],
            metadata["preview_max_joint_step_deg"],
        )
        previous = None
        for index, frame in enumerate(baseline["frames"]):
            nominal = {s: [*frame["arms"][s]["joint_deg"], 0] for s in SIDES}
            set_angles(sim, nominal)
            targets = {
                s: pose(frame["arms"][s]["target_pose"][:3], frame["arms"][s]["target_pose"][3:])
                for s in SIDES
            }
            elbows = {s: sim.data.xpos[sim.arms[s].solver.fk_solver.elbow].copy() for s in SIDES}
            joints, status = refiner.refine(nominal, targets, elbows)
            if previous is not None:
                status["swept_contact"] = swept_contact(sim, previous, joints)
            set_angles(sim, joints)
            tracked = {}
            for side in SIDES:
                site = sim.data.site(f"{side}/tcp_site")
                fk = sim.arms[side].solver.fk_solver
                shoulder = sim.data.xpos[fk.shoulder]
                actual = sim.data.xpos[fk.elbow] - shoulder
                desired = elbows[side] - shoulder
                tracked[side] = {
                    "joint_deg": joints[side].tolist(),
                    "position_error_m": float(np.linalg.norm(site.xpos - targets[side][:3, 3])),
                    "orientation_error_deg": float(
                        np.rad2deg(
                            Rotation.from_matrix(
                                site.xmat.reshape(3, 3).T @ targets[side][:3, :3]
                            ).magnitude()
                        )
                    ),
                    "upper_arm_deviation_from_seed_deg": float(
                        np.rad2deg(
                            np.arccos(
                                np.clip(
                                    actual
                                    @ desired
                                    / max(np.linalg.norm(actual) * np.linalg.norm(desired), 1e-12),
                                    -1,
                                    1,
                                )
                            )
                        )
                    ),
                }
            corrected.append(
                {
                    "frame": index,
                    "time_s": frame["time_s"],
                    "tracking": tracked,
                    "contacts": contact_details(sim),
                    **status,
                }
            )
            previous = joints
        refiner.close()
    finally:
        sim.close()
    model = _geometry_sources(config, {link for item in all_rows for link in item["links"]}, sim.model)
    collision_aware = {
        "accepted_frames": sum(x["accepted"] for x in corrected),
        "contact_frames": sum(bool(x["contacts"]) for x in corrected),
        "swept_collision_segments": sum(bool(x.get("swept_contact")) for x in corrected),
        "samples": len(corrected),
        "sides": {
            side: {
                name: errors([row["tracking"][side][name] for row in corrected])
                for name in ("position_error_m", "orientation_error_deg", "upper_arm_deviation_from_seed_deg")
            }
            for side in SIDES
        },
    }
    collision_aware["replay_candidate"] = (
        collision_aware["accepted_frames"] == len(corrected)
        and not collision_aware["contact_frames"]
        and not collision_aware["swept_collision_segments"]
    )
    joints = {s: np.asarray([row["tracking"][s]["joint_deg"] for row in corrected]) for s in SIDES}
    for side, angles in joints.items():
        for order, name in enumerate(("velocity_deg_s", "acceleration_deg_s2", "jerk_deg_s3"), 1):
            values = np.abs(np.diff(angles, n=order, axis=0) * baseline["fps"] ** order)
            collision_aware["sides"][side][name] = errors(values.ravel()) if values.size else None
    result = {"baseline": metrics, "collision_aware": collision_aware, "model": model}
    bundle.write_new_json(output / "summary.json", result)
    bundle.write_new_json(output / "contacts.json", all_rows)
    bundle.write_new_json(output / "collision-aware-frames.json", corrected)
    if all_rows:
        with (output / "contacts.csv").open("x", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(all_rows[0]))
            writer.writeheader()
            writer.writerows(all_rows)
    _draw(output / "contact-frames.png", pictures)
    _draw_timeline(output / "contact-timeline.png", all_rows, corrected)
    return result
