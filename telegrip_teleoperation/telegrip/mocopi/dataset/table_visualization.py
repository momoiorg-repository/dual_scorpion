"""Offline visual guides and diagnostic plots for the table calibration."""

from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def _pyplot():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    return plt


def cad_plot(path, report, parts, *, support="edge"):
    plt = _pyplot()
    side = report["side"]
    contact = np.asarray(report["tcp_to_contact_m"])
    if support == "vertical":
        up = np.array([0.0, -1.0, 0.0])
        inward = np.array([0.0, 0.0, 1.0])
        base = np.array([inward, np.cross(up, inward), up])
        panels = (
            ("Vertical start (full view)", 0, False),
            ("Zoom on fixed-finger tip", 0, True),
            ("Tilt +/-12 deg from vertical", 12, False),
        )
        fig = plt.figure(figsize=(15, 5.8), layout="constrained")
        for index, (title, angle, zoom) in enumerate(panels):
            ax = fig.add_subplot(1, 3, index + 1, projection="3d", computed_zorder=False)
            tilt = Rotation.from_euler("y", angle, degrees=True).as_matrix() @ base
            labels = set()
            for link, group, name, vertices in parts:
                if group != "visual":
                    continue
                points = (vertices - contact) @ tilt.T * 1000
                if zoom:
                    tris = points.reshape(-1, 3, 3)
                    keep = tris.mean(axis=1)[:, 2] < 48
                    if not np.any(keep):
                        continue
                    points = tris[keep].reshape(-1, 3)
                color, label = (
                    ("#eea638", "moving finger")
                    if link.endswith("_8")
                    else ("#606d83", "wrist camera")
                    if link.endswith("camera_link")
                    else ("#86999f", "TPU pad")
                    if "tpu" in name
                    else ("#4a986f", "fixed finger / body")
                )
                ax.plot_trisurf(
                    *points.T,
                    triangles=np.arange(len(points)).reshape(-1, 3),
                    color=color,
                    linewidth=0,
                    alpha=0.58 if zoom else 0.52,
                    shade=True,
                    zorder=2,
                )
                if label not in labels:
                    ax.plot([], [], [], color=color, linewidth=5, label=label)
                    labels.add(label)
            origin = -tilt @ contact * 1000
            if not zoom:
                ax.scatter(*origin, color="black", s=25, zorder=8)
                ax.text(*origin, "  Fixed TCP", color="black", fontsize=8)
                ax.quiver(*origin, *(-origin), color="black", linewidth=1, arrow_length_ratio=0.14, zorder=8)
            ax.scatter(
                0,
                0,
                0,
                s=150 if zoom else 110,
                c="#d62728",
                edgecolors="white",
                linewidths=1.2,
                depthshade=False,
                label="Touch this fixed-finger tip",
                zorder=10,
            )
            ax.text(2, 2, 4, "RED TIP (pivot point)", color="#b02121", fontsize=9, fontweight="bold", zorder=11)
            span = 45 if zoom else 85
            extent = np.asarray(
                [[-span, -span, 0], [span, -span, 0], [span, span, 0], [-span, span, 0]], dtype=float
            )
            ax.plot_trisurf(
                *extent.T, triangles=[[0, 1, 2], [0, 2, 3]], alpha=0.20, shade=False, color="#8a89a3", zorder=1
            )
            if zoom:
                ax.set_xlim(-35, 35)
                ax.set_ylim(-35, 35)
                ax.set_zlim(-5, 45)
                ax.view_init(elev=22, azim=-45 if side == "right" else 45)
            else:
                ax.set_xlim(-85, 85)
                ax.set_ylim(-85, 85)
                ax.set_zlim(-10, 140)
                ax.view_init(elev=22, azim=-55 if side == "right" else 55)
            ax.set(xlabel="Front/Back X (mm)", ylabel="Left/Right Y (mm)", zlabel="Up Z (mm)", title=title)
            ax.set_box_aspect([1.1, 1.1, 1.2])
        fig.axes[0].legend(loc="upper left", fontsize=8)
        offset = np.asarray(report["tcp_to_contact_m"]) * 1000
        fig.suptitle(
            f"{side.title()} With Camera · Vertical tabletop pivot guide · "
            f"TCP -> tip [{offset[0]:.1f}, {offset[1]:.1f}, {offset[2]:.1f}] mm\n"
            "Stand the gripper vertically on the desk mark with the GREEN fixed finger tip on the dot, then tilt gently"
        )
        fig.savefig(path, dpi=160)
        plt.close(fig)
        return
    center = report["edge_support"] if support == "edge" else report
    if center is None:
        raise ValueError("Selected table edge is not feasible in the CAD analysis")
    from .with_camera_cad import inward_direction

    up = np.asarray(center["table_up_tcp_at_center"])
    inward = np.asarray(center.get("table_inward_tcp_at_center", inward_direction(up)))
    base = np.array([inward, np.cross(up, inward), up])
    radius = (
        center["tested_all_direction_radius_deg"]
        if support == "edge"
        else report["support"]["tested_all_direction_radius_deg"]
    )
    fig = plt.figure(figsize=(15, 5.8), layout="constrained")
    for index, angle in enumerate((0, -min(12, radius), min(12, radius))):
        ax = fig.add_subplot(1, 3, index + 1, projection="3d", computed_zorder=False)
        tilt = Rotation.from_euler("y", angle, degrees=True).as_matrix() @ base
        labels = set()
        for link, group, _name, vertices in parts:
            if group != "visual":
                continue
            points = (vertices - contact) @ tilt.T * 1000
            color, label = (
                ("#eea638", "moving finger")
                if link.endswith("_8")
                else ("#606d83", "wrist camera")
                if link.endswith("camera_link")
                else ("#4a986f", "fixed finger / body")
            )
            ax.plot_trisurf(
                *points.T,
                triangles=np.arange(len(points)).reshape(-1, 3),
                color=color,
                linewidth=0,
                alpha=0.52,
                shade=True,
                zorder=2,
            )
            if label not in labels:
                ax.plot([], [], [], color=color, linewidth=5, label=label)
                labels.add(label)
        origin = -tilt @ contact * 1000
        ax.scatter(*origin, color="black", s=25, zorder=8)
        ax.text(*origin, "  Fixed TCP", color="black", fontsize=8)
        ax.quiver(*origin, *(-origin), color="black", linewidth=1, arrow_length_ratio=0.16, zorder=8)
        ax.scatter(0, 0, 0, s=95, c="#d62728", depthshade=False, label="Touch this rigid corner", zorder=9)
        ax.text(1, 0, 2, "Contact", color="#b02121", fontsize=9)
        for k, color in enumerate(("#ab2530", "#2a7c54", "#2356a0")):
            end = tilt[:, k] * 20
            ax.quiver(*origin, *end, color=color, arrow_length_ratio=0.2, zorder=8)
            ax.text(*(origin + end), f"+{'XYZ'[k]}", color=color)
        extent = np.asarray([[0, -63, 0], [55, -63, 0], [55, 63, 0], [0, 63, 0]], dtype=float)
        if support == "plane":
            extent[[0, 3], 0] = -135
        ax.plot_trisurf(
            *extent.T, triangles=[[0, 1, 2], [0, 2, 3]], alpha=0.22, shade=False, color="#8a89a3", zorder=1
        )
        ax.plot([0, 0], [-63, 63], [0, 0], color="#626177", linewidth=1)
        ax.set(
            xlabel="Table inward X (mm)",
            ylabel="Along edge Y (mm)",
            zlabel="Up Z (mm)",
            title="Starting pose" if angle == 0 else f"Example tilt {angle:+d}°",
        )
        ax.set_box_aspect([1.3, 1.5, 1.1])
        ax.view_init(elev=29, azim=-60)
    fig.axes[0].legend(loc="upper left", fontsize=8)
    offset = np.asarray(report["tcp_to_contact_m"]) * 1000
    fig.suptitle(
        f"{side.title()} With Camera · CAD jaw {report['robot_closed_cad_deg']:.2f}° · "
        f"TCP → contact [{offset[0]:.1f}, {offset[1]:.1f}, {offset[2]:.1f}] mm\n"
        "Geometric guide · match the fixed corner on the HumanGripper before collecting"
    )
    fig.savefig(path, dpi=160)
    plt.close(fig)


def alignment_plot(path, report, parts):
    plt = _pyplot()
    fig = plt.figure(figsize=(8, 6), layout="constrained")
    ax = fig.add_subplot(projection="3d", computed_zorder=False)
    for link, group, name, vertices in parts:
        if group != "visual" or link.endswith(("camera_link", "_8")):
            continue
        points = vertices * 1000
        distal = points.reshape(-1, 3, 3)
        distal = distal[distal.mean(axis=1)[:, 1] > 42].reshape(-1, 3)
        if not len(distal):
            continue
        color = "#86999f" if "tpu" in name else "#4f8b70"
        ax.plot_trisurf(
            *distal.T, triangles=np.arange(len(distal)).reshape(-1, 3), color=color, alpha=0.48, zorder=2
        )
    for key, color in (("x", "#a62053"), ("y", "#383c9a")):
        face = report["alignment"]["faces"][key]
        origin = np.asarray(face["patch_center_tcp_m"]) * 1000
        arrow = np.asarray(face["outward_normal_tcp"]) * 15
        ax.scatter(*origin, s=85, color=color, zorder=8)
        ax.quiver(*origin, *arrow, color=color, arrow_length_ratio=0.24, zorder=8)
        ax.text(*(origin + arrow), "  " + face["signed_axis"], color=color)
    ax.scatter(
        *(np.asarray(report["tcp_to_contact_m"]) * 1000),
        s=85,
        color="#d62728",
        label="Rigid tip contact",
        zorder=9,
    )
    ax.view_init(elev=40, azim=95 if report["side"] == "left" else 20)
    ax.set(
        xlabel="TCP X (mm)",
        ylabel="TCP Y (mm)",
        zlabel="TCP Z (mm)",
        title=f"{report['side'].title()} · align these rigid flats against a known table orientation",
    )
    ax.legend()
    fig.savefig(path, dpi=155)
    plt.close(fig)


def _draw_pivot(path, side, offset, anchor, takes, tcp_offset=None, take_anchors=None):
    from .table_calibration import _point_track

    plt = _pyplot()
    fig = plt.figure(figsize=(13, 8), layout="constrained")
    axes = [fig.add_subplot(2, 2, k, projection="3d" if k in (1, 3) else None) for k in range(1, 5)]
    anchors = take_anchors if take_anchors is not None else (anchor, anchor)
    for index, (pose, info) in enumerate(takes):
        a, b = axes[2 * index : 2 * index + 2]
        take_anchor = anchors[index]
        stamp = np.asarray(info["timestamps_s"])
        stamp -= stamp[0]
        raw = (pose[:, :3, 3] - take_anchor) * 1000
        corrected = (_point_track(pose, offset) - take_anchor) * 1000
        a.plot(*raw.T, label="Raw wrist", color="#6a7790")
        a.plot(*corrected.T, label="Corrected contact", color="#ce493e")
        if tcp_offset is not None:
            tcp = (_point_track(pose, tcp_offset) - take_anchor) * 1000
            a.plot(*tcp.T, label="Fixed TCP", color="#2e7a56")
        a.scatter(0, 0, 0, c="black", s=18, label="Fitted stationary point")
        a.set(
            title=("Fit take", "Independent validation take")[index],
            xlabel="X (mm)",
            ylabel="Y (mm)",
            zlabel="Z (mm)",
        )
        a.legend(loc="upper left", fontsize=7)
        for i, label in enumerate("XYZ"):
            b.plot(stamp, corrected[:, i], label=label)
        b.set(xlabel="Time within take (s)", ylabel="Corrected contact error (mm)")
        angles = Rotation.from_matrix(pose[:, :3, :3])
        turn = np.rad2deg((angles[0].inv() * angles).magnitude())
        rotation_axis = b.twinx()
        rotation_axis.plot(stamp, turn, "--", color="#777777", alpha=0.45)
        rotation_axis.set_ylabel("Rotation from start (deg)")
        b.legend(loc="upper left")
    fig.suptitle(f"{side.title()} contact pivot · TCP may move while the marked corner stays fixed")
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _take_anchors(pivot):
    anchor = np.asarray(pivot["fixed_point_m"])
    if pivot.get("pivot_mode") == "mocopi":
        val_center = pivot.get("validation", {}).get("pivot", {}).get("center_m")
        if val_center is not None:
            return (anchor, np.asarray(val_center))
    return None


def preview_plot(path, side, pivot, fit, check, fit_info, check_info):
    _draw_pivot(
        path,
        side,
        pivot["offset_m"],
        np.asarray(pivot["fixed_point_m"]),
        ((fit, fit_info), (check, check_info)),
        take_anchors=_take_anchors(pivot),
    )


def calibration_plots(directory, side, profile, trajectory):
    fit, check, fit_info, check_info, parts = trajectory
    directory = Path(directory)
    _draw_pivot(
        directory / f"{side}-pivot.png",
        side,
        profile["pivot"]["offset_m"],
        np.asarray(profile["pivot"]["fixed_point_m"]),
        ((fit, fit_info), (check, check_info)),
        np.asarray(profile["source_from_tcp"])[:3, 3],
        take_anchors=_take_anchors(profile["pivot"]),
    )
    _save_rerun(directory / f"{side}-pivot.rrd", profile, ((fit, fit_info), (check, check_info)), parts)


def _save_rerun(path, profile, takes, parts):
    try:
        import rerun as rr
    except ImportError:
        return  # PNG diagnostics remain available without the optional Rerun SDK.

    import inspect

    if "duration" not in inspect.signature(rr.RecordingStream.set_time).parameters:
        return  # Older SDKs can still use the PNG diagnostics.
    rr_stream = rr.RecordingStream("HumanGripper table contact calibration")
    rr_stream.save(path)
    tf = np.asarray(profile["source_from_tcp"])
    contact = np.asarray(profile["tcp_to_contact_m"])
    anchor = np.asarray(profile["pivot"]["fixed_point_m"])
    try:
        for kind, (wrist, info) in zip(("fit", "validation"), takes, strict=True):
            for link, group, name, vertices in parts:
                if group == "visual":
                    color = [228, 145, 57, 220] if link.endswith("_8") else [72, 145, 120, 220]
                    rr_stream.log(
                        f"{kind}/tcp/{name}",
                        rr.Mesh3D(
                            vertex_positions=vertices,
                            triangle_indices=ConvexHull(vertices).simplices,
                            albedo_factor=color,
                        ),
                        static=True,
                    )
            rr_stream.log(f"{kind}/fixed_point", rr.Points3D([anchor], radii=0.003), static=True)
            rr_stream.log(
                f"{kind}/tcp/point", rr.Points3D([contact], radii=0.002, colors=[220, 20, 30]), static=True
            )
            rr_stream.log(f"{kind}/tcp/offset", rr.LineStrips3D([[np.zeros(3), contact]]), static=True)
            for stamp, raw, tcp in zip(info["timestamps_s"], wrist, wrist @ tf, strict=True):
                rr_stream.set_time(kind, duration=stamp)
                rr_stream.log(
                    f"{kind}/tcp",
                    rr.Transform3D(
                        translation=tcp[:3, 3],
                        quaternion=rr.Quaternion(xyzw=Rotation.from_matrix(tcp[:3, :3]).as_quat()),
                        axis_length=0.03,
                    ),
                )
                rr_stream.log(f"{kind}/raw_wrist", rr.Points3D([raw[:3, 3]], radii=0.002))
                error = (tcp[:3, :3] @ contact + tcp[:3, 3] - anchor) * 1000
                for i, axis in enumerate("xyz"):
                    rr_stream.log(f"{kind}/contact_error_mm/{axis}", rr.Scalars(float(error[i])))
    finally:
        rr_stream.disconnect()
