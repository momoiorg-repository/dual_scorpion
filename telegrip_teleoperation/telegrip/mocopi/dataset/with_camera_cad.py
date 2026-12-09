"""Fixed-finger contact geometry from the native With Camera assembly."""

import hashlib
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from ..full_mujoco import SUFFIX, build_full_model, full_model_path
from ..geometry import inverse, pose

ROOT = Path(__file__).resolve().parents[4]
MODEL_DIR = ROOT / "dual_scorpion_Full_urdf/with_camera"
MJCF = MODEL_DIR / "mujoco/scorpion.xml"
URDF = MODEL_DIR / "urdf/scorpion.urdf"
ROS_URDF = MODEL_DIR / "urdf/scorpion_ros.urdf"
CONTACT_ID = "rigid_fixed_finger_tip_v1"


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require_model(config):
    if Path(full_model_path(config["robot"])).resolve() != MJCF.resolve():
        raise ValueError(f"Table calibration requires the With Camera MJCF at {MJCF}")
    result = {}
    for name, path in (("urdf", URDF), ("ros_urdf", ROS_URDF), ("mjcf", MJCF)):
        if not path.is_file():
            raise ValueError(f"Missing With Camera {name}: {path}")
        result[name] = {"path": path.relative_to(ROOT).as_posix(), "sha256": _sha(path)}
    xml = ET.parse(MJCF).getroot()
    if xml.get("model") != "scorpion_wrist_cameras":
        raise ValueError("Unexpected Model ID in the With Camera MJCF")
    meshdir = MJCF.parent / xml.find("compiler").get("meshdir", "")
    assets = sorted({(meshdir / mesh.attrib["file"]).resolve() for mesh in xml.findall("asset/mesh")})
    checksum = hashlib.sha256()
    for path in assets:
        if not path.is_relative_to(ROOT) or not path.is_file():
            raise ValueError(f"Missing With Camera MJCF mesh asset: {path}")
        payload = path.read_bytes()
        if payload.startswith(b"version https://git-lfs"):
            raise ValueError(f"Fetch the Git LFS asset used by With Camera: {path}")
        checksum.update(path.relative_to(ROOT).as_posix().encode() + b"\0" + hashlib.sha256(payload).digest())
    result["mjcf_assets"] = {"count": len(assets), "sha256": checksum.hexdigest()}
    return result


# G-Fun/C270 base inertia update (c9f12383) preserves the 16 joint definitions and visual gripper endpoints.
_COMPATIBLE_VIEW_MJCF_SHAS = frozenset(
    {
        "fbca506c9be338ebd431af3a8b05a98909b47e5038a1b106f81562b02e1b8772",
        "52fb9de4d9e684c567441e1ccba8cb26b68878d5b16ab805e296ed430cdec460",
    }
)


def view_gripper_endpoints(config, side, mapping=None):
    """Read the existing visualization endpoints for compatible With Camera models."""
    model_sha = require_model(config)["mjcf"]["sha256"]
    allowed_shas = _COMPATIBLE_VIEW_MJCF_SHAS if model_sha in _COMPATIBLE_VIEW_MJCF_SHAS else {model_sha}
    paths = [Path(mapping)] if mapping else sorted((ROOT / "config/mocopi/hardware").glob("*.yaml"))
    matches = []
    for path in paths:
        payload = path.read_bytes()
        doc = yaml.safe_load(payload)
        if not isinstance(doc, dict) or doc.get("mujoco_model_sha256") not in allowed_shas:
            continue
        values = doc.get("view_gripper_deg", {}).get(side)
        if values:
            endpoints = np.asarray([values["closed"], values["open"]], dtype=float)
            if (
                endpoints.shape != (2,)
                or not np.isfinite(endpoints).all()
                or np.max(abs(endpoints)) > 180
                or endpoints[0] == endpoints[1]
            ):
                raise ValueError(f"Invalid {side} gripper endpoints in {path.name}")
            exact_match = doc.get("mujoco_model_sha256") == model_sha
            matches.append((*endpoints.tolist(), exact_match, path.name, hashlib.sha256(payload).hexdigest()))
    if not matches or len({item[:2] for item in matches}) != 1:
        raise ValueError(f"Select a With Camera mapping with unambiguous {side} gripper endpoints")
    exact_matches = [item for item in matches if item[2]]
    closed, opened, _, name, digest = (exact_matches or matches)[0]
    return closed, opened, {"mapping": name, "sha256": digest}


def _origin(node):
    origin = node.find("origin")
    if origin is None:
        return np.eye(4)
    return pose(
        np.fromstring(origin.get("xyz", "0 0 0"), sep=" "),
        Rotation.from_euler("xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")).as_quat(),
    )


def transform_vertices(vertices, scale, transform):
    """Apply URDF mesh-local scale before the origin and link transform."""
    scale = np.asarray(scale, dtype=float)
    points = np.asarray(vertices, dtype=float)
    if scale.shape != (3,) or not np.isfinite(scale).all() or np.any(scale == 0):
        raise ValueError("URDF mesh must have three finite nonzero scale components")
    return (points * scale) @ transform[:3, :3].T + transform[:3, 3]


def _mesh(path):
    if path.suffix.lower() == ".obj":
        points = [line.split()[1:4] for line in path.read_text().splitlines() if line.startswith("v ")]
        return np.asarray(points, dtype=float)
    if path.suffix.lower() != ".stl":
        raise ValueError(f"Unsupported With Camera mesh: {path}")
    raw = path.read_bytes()
    size = int.from_bytes(raw[80:84], "little")
    if len(raw) == 84 + 50 * size:
        faces = np.frombuffer(raw, dtype=[("coordinates", "<f4", (12,)), ("flags", "<u2")], offset=84)
        return faces["coordinates"][:, 3:].reshape(-1, 3).astype(float)
    return np.asarray(
        [line.split()[1:] for line in raw.decode().splitlines() if line.lstrip().startswith("vertex ")],
        dtype=float,
    )


def _geometry(node):
    geom = node.find("geometry")
    asset = geom.find("mesh")
    if asset is not None:
        path = (URDF.parent / asset.attrib["filename"]).resolve()
        if not path.is_file() or not path.is_relative_to(ROOT):
            raise ValueError(f"Missing With Camera geometry asset: {path}")
        return _mesh(path), np.fromstring(asset.get("scale", "1 1 1"), sep=" "), path
    if (box := geom.find("box")) is not None:
        signs = np.indices((2, 2, 2)).reshape(3, -1).T * 2 - 1
        return signs * np.fromstring(box.attrib["size"], sep=" ") / 2, np.ones(3), None
    if (cylinder := geom.find("cylinder")) is not None:
        angle = np.linspace(0, 2 * np.pi, 48, endpoint=False)
        # Circumscribed prism gives conservative plane support for the round lens.
        radius = float(cylinder.attrib["radius"]) / np.cos(np.pi / len(angle))
        xy = np.c_[radius * np.cos(angle), radius * np.sin(angle)]
        z = float(cylinder.attrib["length"]) / 2
        return np.c_[np.tile(xy, (2, 1)), np.repeat([-z, z], len(xy))], np.ones(3), None
    raise ValueError("Unsupported With Camera geometry type")


def _hull(points):
    return points[ConvexHull(points).vertices]


def _alignment_faces(fixed_vertices, side):
    """Find the two rigid distal flats used for signed table alignment."""
    tri = fixed_vertices.reshape(-1, 3, 3)
    centers = tri.mean(axis=1)
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    double_area = np.linalg.norm(cross, axis=1)
    normals = cross / np.maximum(double_area[:, None], 1e-20)
    distal = centers[:, 1] > 0.05
    result, directions = {}, []
    for index, axis, sign in ((0, "x", -1 if side == "left" else 1), (1, "y", -1)):
        selected = distal & (normals[:, index] * sign > np.cos(np.deg2rad(3)))
        if double_area[selected].sum() < 2e-5:
            raise ValueError("No sufficiently large rigid face for independent CAD pose alignment")
        selected_normals, area = normals[selected], double_area[selected]
        normal = np.average(selected_normals, axis=0, weights=area)
        normal /= np.linalg.norm(normal)
        directions.append(sign * normal)
        result[axis] = {
            "outward_normal_tcp": normal.tolist(),
            "signed_axis": ("+" if sign > 0 else "-") + axis,
            "patch_center_tcp_m": np.average(centers[selected], axis=0, weights=area).tolist(),
            "area_m2": float(area.sum() / 2),
        }
    x, y = directions
    if abs(x @ y) > np.sin(np.deg2rad(2)):
        raise ValueError("With Camera alignment faces are not perpendicular")
    z = np.cross(x, y)
    z /= np.linalg.norm(z)
    return {"tcp_from_alignment_rotation": np.column_stack((x, np.cross(z, x), z)).tolist(), "faces": result}


def assembly(config, side, closed_deg, *, detailed_visual=False):
    """Return gripper and wrist-camera support vertices expressed in the fixed TCP."""
    identity = require_model(config)
    if side not in SUFFIX or not np.isfinite(closed_deg) or abs(closed_deg) > 180:
        raise ValueError("Specify a side and its measured closed CAD angle")
    prefix = side[0]
    robot, ros = (ET.parse(path).getroot() for path in (URDF, ROS_URDF))
    if robot.get("name") != "scorpion_wrist_cameras" or ros.get("name") != robot.get("name"):
        raise ValueError("Wrong With Camera URDF assemblies")
    jaw_name = f"joint7_{SUFFIX[side]}"
    jaw, ros_jaw = (tree.find(f"joint[@name='{jaw_name}']") for tree in (robot, ros))
    tcp = _origin(jaw)
    axis = np.fromstring(jaw.find("axis").attrib["xyz"], sep=" ")
    if not np.allclose(tcp, _origin(ros_jaw), atol=1e-10) or not np.allclose(
        axis, np.fromstring(ros_jaw.find("axis").attrib["xyz"], sep=" "), atol=1e-10
    ):
        raise ValueError("With Camera URDF and ROS URDF disagree on the fixed TCP or jaw axis")
    fixed_link, moving_link = f"{prefix}_link_7", f"{prefix}_link_8"
    if any(
        joint.find("parent").get("link") != fixed_link or joint.find("child").get("link") != moving_link
        for joint in (jaw, ros_jaw)
    ):
        raise ValueError("With Camera jaw must attach link_8 to link_7")
    camera_link = f"{prefix}_wrist_camera_link"
    camera_joint = robot.find(f"joint[@name='{prefix}_wrist_camera_mount']")
    camera = _origin(camera_joint)
    if camera_joint.find("parent").get("link") != fixed_link:
        raise ValueError("Expected the wrist camera to be rigidly mounted on link_7")
    relative = {
        fixed_link: inverse(tcp),
        moving_link: pose([0, 0, 0], Rotation.from_rotvec(axis * np.deg2rad(closed_deg)).as_quat()),
        camera_link: inverse(tcp) @ camera,
    }
    parts, visuals, assets, alignment = [], [], {}, None
    for name, matrix in relative.items():
        link = robot.find(f"link[@name='{name}']")
        for group in ("visual", "collision"):
            for node in link.findall(group):
                points, scale, path = _geometry(node)
                points = transform_vertices(points, scale, matrix @ _origin(node))
                if path is not None:
                    assets[path.relative_to(ROOT).as_posix()] = _sha(path)
                if node.attrib["name"] == f"{prefix}_integrated_camera_mount" and group == "visual":
                    alignment = _alignment_faces(points, side)
                if detailed_visual and group == "visual":
                    if path is None or path.suffix.lower() != ".stl":
                        raise ValueError("Detailed With Camera guide expects STL visual geometry")
                    visuals.append((name, group, node.attrib["name"], points))
                parts.append((name, group, node.attrib["name"], _hull(points)))
    if alignment is None:
        raise ValueError("No rigid fixed-finger alignment geometry in With Camera")
    return {
        "model": identity,
        "tcp_from_link7": inverse(tcp),
        "link7_from_tcp": tcp,
        "axis_link7": axis,
        "closed_deg": float(closed_deg),
        "parts": parts,
        "visuals": visuals,
        "assets": assets,
        "alignment": alignment,
    }


def _directions():
    # Normals point from the plane into the gripper. Sample the distal (+Y) end.
    tilt = np.deg2rad(np.arange(0, 63, 3))
    az = np.deg2rad(np.arange(0, 360, 15))
    return np.asarray([[np.sin(t) * np.cos(a), -np.cos(t), np.sin(t) * np.sin(a)] for t in tilt for a in az])


def plane_penetration(parts, point, normals):
    """Maximum plane penetration, positive when another part crosses the surface."""
    points = np.concatenate([part[-1] for part in parts])
    return np.maximum(0, -np.min((points - point) @ normals.T, axis=0))


def _cad_contact(parts, side):
    name = f"{side[0]}_integrated_camera_mount"
    candidates = next(points for _, group, key, points in parts if group == "visual" and key == name)
    # Use distal convex vertices of the rigid fixed finger itself. The support
    # calculation checks the actual triangle vertices of every part.
    candidates = candidates[candidates[:, 1] >= np.quantile(candidates[:, 1], 0.82)]
    normals = _directions()
    all_points = np.concatenate([part[-1] for part in parts])
    minimum = np.min(all_points @ normals.T, axis=0)
    reachable = candidates @ normals.T - minimum <= 0.0006
    scores = reachable.sum(axis=1)
    if not scores.max(initial=0):
        raise ValueError("No exposed fixed-finger corner supports a table pivot at that measured closure")
    best = int(np.argmax(scores))
    accepted = normals[reachable[best]]
    center = accepted.mean(axis=0)
    center /= np.linalg.norm(center)
    return candidates[best], center, accepted


def cad_contact(config, side, closed_deg, *, verify_mjcf=True, detailed_visual=False):
    cad = assembly(config, side, closed_deg, detailed_visual=detailed_visual)
    point, normal, feasible = _cad_contact(cad["parts"], side)
    angles = np.rad2deg(np.arccos(np.clip(feasible @ normal, -1, 1)))
    # Test all directions around the center for several radial ring sizes.
    tangent = np.cross(normal, np.eye(3)[np.argmin(np.abs(normal))])
    tangent /= np.linalg.norm(tangent)
    other = np.cross(normal, tangent)
    directions = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    radial = np.cos(directions)[:, None] * tangent + np.sin(directions)[:, None] * other
    cone = 0
    for tilt in range(31):
        vectors = np.cos(np.deg2rad(tilt)) * normal + np.sin(np.deg2rad(tilt)) * radial
        if plane_penetration(cad["parts"], point, vectors).max() > 0.0006:
            break
        cone = tilt
    mjcf = _verify_compiled(side, cad) if verify_mjcf else None
    return {
        "contact_id": CONTACT_ID,
        "side": side,
        "model": cad["model"],
        "asset_sha256": cad["assets"],
        "fixed_link": f"{side[0]}_link_7",
        "visual": f"{side[0]}_integrated_camera_mount",
        "robot_closed_cad_deg": cad["closed_deg"],
        "link7_from_tcp": cad["link7_from_tcp"].tolist(),
        "axis_link7": cad["axis_link7"].tolist(),
        "tcp_to_contact_m": point.tolist(),
        "link7_contact_m": transform_vertices([point], [1] * 3, cad["link7_from_tcp"])[0].tolist(),
        "table_up_tcp_at_center": normal.tolist(),
        "support": {
            "tolerance_m": 0.0006,
            "tested_tilts_from_distal_deg": "0..60, steps 3; azimuth steps 15",
            "sampled_normals": len(feasible),
            "max_sample_angle_from_center_deg": float(np.max(angles)),
            "tested_all_direction_radius_deg": cone,
            "feasible_table_up_tcp": feasible.tolist(),
            "limitation": "Finite CAD normal sampling; excludes human handle, anatomy, tape compression and slip.",
        },
        "mujoco": mjcf,
        "physical_match_verified": False,
        "edge_support": edge_support(cad["parts"], point, normal),
        "alignment": cad["alignment"],
    }, cad["visuals"] if detailed_visual else cad["parts"]


def _verify_compiled(side, cad):
    import mujoco

    model = build_full_model(MJCF, mujoco, fixed_gripper_tcp=True)
    p = side[0]
    body = model.body(f"{p}_link_8")
    site = model.site(f"{side}/tcp_site")
    joint = model.joint(f"joint7_{SUFFIX[side]}")
    rotation = Rotation.from_quat(site.quat, scalar_first=True).as_matrix()
    tcp = cad["link7_from_tcp"]
    if (
        site.bodyid[0] != model.body(f"{p}_link_7").id
        or not np.allclose(site.pos, tcp[:3, 3], atol=1e-9)
        or not np.allclose(body.pos, tcp[:3, 3], atol=1e-9)
        or not np.allclose(rotation, tcp[:3, :3], atol=1e-9)
        or not np.allclose(joint.axis, cad["axis_link7"], atol=1e-9)
    ):
        raise ValueError("With Camera URDF fixed TCP/jaw disagree with compiled MuJoCo")
    names = []
    for target in (f"{p}_link_7", f"{p}_wrist_camera_link"):
        body_id = model.body(target).id
        for i in np.flatnonzero((model.geom_bodyid == body_id) & (model.geom_contype != 0)):
            name = model.geom(int(i)).name
            if "wrist_mount" in name or target.endswith("camera_link"):
                names.append(name)
    if not any("wrist_camera" in name for name in names) or not any("wrist_mount" in name for name in names):
        raise ValueError("With Camera MJCF must include active camera and mount collision geometry")
    return {"fixed_site": site.name, "camera_collision_geoms": names}


def _edge_cloud(parts, point):
    points, starts, ends = [], [], []
    for *_, vertices in parts:
        v = vertices - point
        points.extend(v)
        triangles = ConvexHull(v).simplices
        edges = np.unique(
            np.sort(np.vstack((triangles[:, :2], triangles[:, 1:], triangles[:, [0, 2]])), axis=1), axis=0
        )
        starts.extend(v[edges[:, 0]])
        ends.extend(v[edges[:, 1]])
    return np.asarray(points), np.asarray(starts), np.asarray(ends)


def edge_penetration(cloud, up, inward):
    """Clip each convex mesh to the inside of a straight table edge before measuring height."""
    points, starts, ends = cloud
    included = points @ inward >= -1e-9
    a, b = starts @ inward, ends @ inward
    cross = (a < 0) != (b < 0)
    t = a[cross] / (a[cross] - b[cross])
    height = np.r_[points[included] @ up, (starts[cross] + t[:, None] * (ends[cross] - starts[cross])) @ up]
    return max(0.0, -float(height.min(initial=0)))


def inward_direction(up):
    forward = np.array([0.0, 1.0, 0.0])
    direction = forward - up * (up @ forward)
    return direction / np.linalg.norm(direction)


def edge_support(parts, point, plane_up):
    cloud = _edge_cloud(parts, point)
    candidates = Rotation.from_rotvec(
        np.deg2rad(np.arange(-55, 56, 5))[:, None] * np.cross(plane_up, inward_direction(plane_up))
    ).apply(plane_up)
    candidates = [up for up in candidates if abs(up[1]) < 0.97]
    best = None
    azimuth = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    for up in candidates:
        inward = inward_direction(up)
        along = np.cross(up, inward)
        if edge_penetration(cloud, up, inward) > 0.0006:
            continue
        radius = 0
        for tilt in range(2, 31, 2):
            axes = np.cos(azimuth)[:, None] * inward + np.sin(azimuth)[:, None] * along
            sweep = Rotation.from_rotvec(np.deg2rad(tilt) * axes)
            if any(
                edge_penetration(cloud, n, x) > 0.0006
                for n, x in zip(sweep.apply(up), sweep.apply(inward), strict=True)
            ):
                break
            radius = tilt
        if best is None or radius > best["tested_all_direction_radius_deg"]:
            best = {
                "table_up_tcp_at_center": up.tolist(),
                "table_inward_tcp_at_center": inward.tolist(),
                "tested_all_direction_radius_deg": radius,
                "tolerance_m": 0.0006,
            }
    return best
