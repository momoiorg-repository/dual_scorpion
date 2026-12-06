"""Rebuild the fixed-link assets from Fusion's millimetre STL exports. Run before the two camera generators."""

import json
import math
import shutil
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import trimesh
from pxr import Usd, UsdGeom, Vt
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PACKAGE = ROOT / "urdf"
VARIANT = PACKAGE / "variants/wrist_cameras"
sys.path.insert(0, str(ROOT.parent / "with_camera"))
from build_models import set_usd_mass


def read(path):
    return json.loads(path.read_text())


def save(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")


def fmt(values):
    return " ".join(f"{v:.12g}" for v in values)


def parallel_axis(c):
    return np.eye(3) * (c @ c) - np.outer(c, c)


def restore_props(record):
    _, xx, yy, zz, xy, yz, xz = record["inertia_native_kg_cm2"]
    m = record["simulation_mass_kg"]
    origin_tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) * 0.0001 * m / record["mass_kg"]
    return m, np.array(record["com_native_m"]), origin_tensor


def aggregate(parts):
    mass = sum(p[0] for p in parts)
    center = sum(m * c for m, c, _ in parts) / mass
    return mass, center, sum(t for _, _, t in parts) - mass * parallel_axis(center)


def inertia(link, props):
    mass, center, tensor = props
    it = link.find("inertial")
    if it is None:
        it = ET.SubElement(link, "inertial")
    it.clear()
    ET.SubElement(it, "origin", xyz=fmt(center), rpy="0 0 0")
    ET.SubElement(it, "mass", value=fmt([mass]))
    ET.SubElement(
        it,
        "inertia",
        **{
            k: fmt([tensor[i, j]])
            for k, i, j in [
                ("ixx", 0, 0),
                ("iyy", 1, 1),
                ("izz", 2, 2),
                ("ixy", 0, 1),
                ("ixz", 0, 2),
                ("iyz", 1, 2),
            ]
        },
    )
    return it


def xml(root, path):
    ET.indent(root, space="  ")
    path.write_bytes(ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n")


def parse(path):
    return ET.parse(path, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))).getroot()


def usd_mesh(stage, name, mesh):
    prim = UsdGeom.Mesh.Get(stage, "/Scorpion/base_link/" + name)
    prim.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(mesh.vertices.astype(np.float32)))
    prim.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(mesh.faces), 3, dtype=np.int32)))
    prim.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(mesh.faces.ravel().astype(np.int32)))


def main():
    cad = {p.stem: trimesh.load_mesh(p) for p in sorted(HERE.glob("*.stl"))}
    assert all(m.is_watertight for m in cad.values())
    for m in cad.values():
        m.apply_scale(0.001)
    frame = {n: m for n, m in cad.items() if n.startswith("SGF")}
    manifest_path = HERE.parent / "fusion_manifest.json"
    manifest = read(manifest_path)
    base_bodies = manifest["links"][0]["bodies"]
    fixed = [r for r in base_bodies if r["name"] != "body" and not r["name"].startswith("SGF")]
    components = list(map(restore_props, fixed))
    records = []
    materials = read(HERE / "material_readback.json")
    for n, m in frame.items():
        mass = materials[n]["mass_kg"]
        c = m.center_mass
        t = m.moment_inertia * (mass / m.volume) + mass * parallel_axis(c)
        components.append((mass, c, t))
        vals = t[[0, 1, 2, 0, 1, 0], [0, 1, 2, 1, 2, 2]] * 1e4
        records.append(
            dict(
                name=n,
                mesh="gfun_cad/" + n + ".stl",
                mesh_export_unit="mm",
                volume_m3=m.volume,
                material="steel" if "M5" in n else "aluminium",
                simulation_mass_kg=mass,
                mass_kg=mass,
                com_native_m=c.tolist(),
                inertia_native_kg_cm2=[True, *vals],
                simulation_density_kg_m3=mass / m.volume,
                mass_basis="0.20 kg/m S-series frame (SGF-0044/SGF-0045, GFF-400) or fraction of 19 g SGF-0265 connector assembly; internal mass distribution estimated",
            )
        )
    props = aggregate(components)
    report_path = HERE.parent / "mesh_report.json"
    report = read(report_path)
    counts = {r["body"]: r["triangles"] for r in report["visuals"]}
    start = counts["base"]
    length = sum(r["triangles"] for r in report["visuals"] if r["body"] == "body" or r["body"].startswith("SGF"))
    original = trimesh.load_mesh(PACKAGE / "meshes/visual/base_link.stl", process=False)
    before = original.triangles[:start]
    after = original.triangles[start + length :]
    assert len(after) == sum(counts[r["name"]] for r in fixed if r["name"] != "base")
    tri = np.vstack([before, *[m.triangles for m in frame.values()], after])
    visual = trimesh.Trimesh(tri.reshape(-1, 3), np.arange(len(tri) * 3).reshape(-1, 3), process=False)
    visual.merge_vertices(digits_vertex=10)
    hulls = [frame["SGF_0044_vertical"].convex_hull, frame["SGF_0045_crossbar"].convex_hull]
    for jaw, bolt in [("L", "M5x12"), ("R", "M5_nut")]:
        hulls.append(
            trimesh.util.concatenate([frame["SGF_0265_Jaw_" + jaw], frame["SGF_0265_" + bolt]]).convex_hull
        )
    for target in [PACKAGE, ROOT / "genesis", ROOT / "gazebo_jetty/models/scorpion", ROOT / "mujoco"]:
        visual.export(
            target
            / ("meshes/visual/base_link.obj" if target.name == "mujoco" else "meshes/visual/base_link.stl")
        )
        for i, h in enumerate(hulls):
            h.export(target / f"meshes/collision/body_{i}.obj")
    report["visuals"] = [
        r for r in report["visuals"] if r["body"] != "body" and not r["body"].startswith("SGF")
    ]
    report["visuals"][1:1] = [
        dict(body=n, source_triangles=len(m.faces), triangles=len(m.faces), source="Fusion v31 geometry, STL High")
        for n, m in frame.items()
    ]
    save(report_path, report)
    manifest["links"][0]["bodies"] = fixed[:1] + records + fixed[1:]
    manifest["frame_revision"] = (
        "scorpion v31, 19 mm S-series G-Fun (SGF-0044/SGF-0045, GFF-400) and SGF-0265 readback in gfun_cad; articulated geometry retains its previous source"
    )
    manifest["crossbar"] = dict(
        body="SGF_0045_crossbar", length_mm=300, axis="X", outer_diameter_mm=19.0, inner_diameter_mm=16.0, series="S"
    )
    save(manifest_path, manifest)
    model_path = HERE.parent / "model.json"
    model = read(model_path)
    base = model["links"][0]
    base.update(
        bodies=[r["name"] for r in manifest["links"][0]["bodies"]],
        mass_kg=props[0],
        com_m=props[1].tolist(),
        inertia=props[2].tolist(),
    )
    save(model_path, model)
    for p in [
        PACKAGE / "scorpion.urdf",
        PACKAGE / "scorpion_ros.urdf",
        ROOT / "genesis/scorpion.urdf",
        VARIANT / "scorpion_wrist_cameras.urdf",
    ]:
        robot = parse(p)
        it = inertia(robot.find("link[@name='base_link']"), props)
        xml(robot, p)
    p = ROOT / "mujoco/scorpion.xml"
    mj = parse(p)
    item = mj.find(".//body[@name='base_link']/inertial")
    item.attrib.update(
        pos=fmt(props[1]),
        mass=fmt([props[0]]),
        fullinertia=fmt(props[2][[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]),
    )
    xml(mj, p)
    p = ROOT / "gazebo_jetty/models/scorpion/model.sdf"
    sdf = parse(p)
    g = sdf.find(".//link[@name='base_link']/inertial")
    g.find("pose").text = fmt(props[1]) + " 0 0 0"
    g.find("mass").text = fmt([props[0]])
    for k, v in it.find("inertia").attrib.items():
        g.find("inertia/" + k).text = v
    xml(sdf, p)
    for ext in ("usda", "usd"):
        stage = Usd.Stage.Open(str(ROOT / f"isaac_sim/scorpion.{ext}"))
        set_usd_mass(stage.GetPrimAtPath("/Scorpion/base_link"), it)
        usd_mesh(stage, "visual", visual)
        for i, h in enumerate(hulls):
            index = base["collision"].index(f"meshes/collision/body_{i}.obj")
            usd_mesh(stage, f"collision_{index}", h)
        stage.GetRootLayer().Save()
    camera_assets(cad, materials)


def camera_assets(cad, materials):
    path = VARIANT / "scorpion_wrist_cameras.urdf"
    robot = parse(path)
    for child in list(robot):
        if child.get("name", "").startswith("c270") or child.get("reference") == "c270_link":
            robot.remove(child)
    link = ET.SubElement(robot, "link", name="c270_link")
    lens = np.array([0.017, 0.017, 0.584])
    pitch = math.atan2(0.584 - 0.065, 0.225 - 0.017)
    rot = Rotation.from_euler("xyz", [0, pitch, math.pi / 2])
    assets = PACKAGE / "meshes/c270"
    assets.mkdir(exist_ok=True)
    parts = []
    for n, m in cad.items():
        if not n.startswith("C270"):
            continue
        m = m.copy()
        m.vertices = rot.inv().apply(m.vertices - lens)
        mass = materials[n]["mass_kg"]
        c = m.center_mass
        parts.append((mass, c, m.moment_inertia * (mass / m.volume) + mass * parallel_axis(c)))
        for tag, mesh in [("visual", m), ("collision", m.convex_hull)]:
            filename = n + "_" + tag + ".obj"
            mesh.export(assets / filename)
            shape = ET.SubElement(link, tag, name=n + "_" + tag)
            ET.SubElement(ET.SubElement(shape, "geometry"), "mesh", filename="../../meshes/c270/" + filename)
            if tag == "visual":
                ET.SubElement(ET.SubElement(shape, "material", name=n), "color", rgba="0.16 0.18 0.20 1")
    inertia(link, aggregate(parts))
    ET.SubElement(robot, "link", name="c270_optical_frame")
    for name, parent, child, xyz, rpy in [
        ("c270_mount", "base_link", "c270_link", fmt(lens), fmt([0, pitch, math.pi / 2])),
        (
            "c270_optical_joint",
            "c270_link",
            "c270_optical_frame",
            "0 0 0",
            fmt([-math.pi / 2, 0, -math.pi / 2]),
        ),
    ]:
        j = ET.SubElement(robot, "joint", name=name, type="fixed")
        ET.SubElement(j, "parent", link=parent)
        ET.SubElement(j, "child", link=child)
        ET.SubElement(j, "origin", xyz=xyz, rpy=rpy)
    sensor = ET.SubElement(
        ET.SubElement(robot, "gazebo", reference="c270_link"), "sensor", type="camera", name="c270"
    )
    for k, v in [
        ("pose", "0 0 0 0 0 0"),
        ("always_on", "true"),
        ("update_rate", "30"),
        ("topic", "/scorpion/c270/image"),
    ]:
        ET.SubElement(sensor, k).text = v
    cam = ET.SubElement(sensor, "camera")
    ET.SubElement(cam, "optical_frame_id").text = "c270_optical_frame"
    ET.SubElement(cam, "horizontal_fov").text = fmt(
        [2 * math.atan(math.tan(math.radians(55) / 2) * 16 / math.hypot(16, 9))]
    )
    img = ET.SubElement(cam, "image")
    for k, v in [("width", "1280"), ("height", "720"), ("format", "R8G8B8")]:
        ET.SubElement(img, k).text = v
    clip = ET.SubElement(cam, "clip")
    ET.SubElement(clip, "near").text = "0.01"
    ET.SubElement(clip, "far").text = "10"
    xml(robot, path)


if __name__ == "__main__":
    main()
