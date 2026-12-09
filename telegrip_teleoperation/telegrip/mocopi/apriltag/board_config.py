"""Marker board YAML/JSON configuration and CAD-derived default HumanGripper/Table layouts."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from ..geometry import inverse, pose, validate_pose

BOARD_SCHEMA = "dual_scorpion.apriltag_board.v1"
SUPPORTED_FAMILIES = ("tag36h11", "tag25h9", "tag16h5")
DICTIONARY_SIZE = {"tag36h11": 587, "tag25h9": 35, "tag16h5": 30}
RIGIDITY_KINDS = ("fixed_body", "fixed_finger", "moving_finger", "table_world")
SIDES_AND_WORLD = ("left", "right", "world")

# Exact With Camera CAD fixed TCP in link_7 (see with_camera_cad.py & URDF joint7_L/R)
CAD_REVISION = "dual_scorpion_Full_urdf/with_camera_v1"
LINK7_FROM_TCP_M = {
    "left": np.array([-0.0200040965265, 0.0246920967323, 0.0177558949056], dtype=float),
    "right": np.array([0.0200040965265, 0.0246920967323, 0.0177558949056], dtype=float),
}
JAW_AXIS_IN_LINK7 = {
    side: vec / np.linalg.norm(vec)
    for side, vec in (
        ("left", np.array([0.00872653549838, 0.0, -0.999961923064], dtype=float)),
        ("right", np.array([0.00872653549838, 0.0, 0.999961923064], dtype=float)),
    )
}


def marker_frame_from_normal(
    center_m: list[float] | np.ndarray,
    normal_out: list[float] | np.ndarray,
    up_hint: list[float] | np.ndarray,
) -> np.ndarray:
    """Build SE(3) T_parent_marker where marker +Z=outward normal, +Y=tag top, +X=tag right."""
    n = np.asarray(normal_out, dtype=float)
    n = n / np.linalg.norm(n)
    up = np.asarray(up_hint, dtype=float)
    up = up - np.dot(up, n) * n
    if np.linalg.norm(up) < 1e-6:
        fallback = np.array([0.0, 1.0, 0.0]) if abs(n[1]) < 0.8 else np.array([1.0, 0.0, 0.0])
        up = fallback - np.dot(fallback, n) * n
    y = up / np.linalg.norm(up)
    x = np.cross(y, n)
    x = x / np.linalg.norm(x)
    y = np.cross(n, x)
    mat = np.eye(4, dtype=float)
    mat[:3, 0] = x
    mat[:3, 1] = y
    mat[:3, 2] = n
    mat[:3, 3] = np.asarray(center_m, dtype=float)
    return validate_pose(mat)


def marker_corners_local(size_m: float) -> np.ndarray:
    """Return 4x3 marker corners in marker frame matching OpenCV ArucoDetector winding.

    Order: top-left, top-right, bottom-right, bottom-left (+X right, +Y up, +Z out).
    """
    if not np.isfinite(size_m) or size_m <= 0:
        raise ValueError("Marker size_m must be positive")
    h = 0.5 * float(size_m)
    return np.array(
        [
            [-h, h, 0.0],
            [h, h, 0.0],
            [h, -h, 0.0],
            [-h, -h, 0.0],
        ],
        dtype=float,
    )


@dataclass
class MarkerSpec:
    marker_id: int
    family: str
    size_m: float
    target: str  # "left", "right", "world"
    rigidity: str  # "fixed_body", "fixed_finger", "moving_finger", "table_world"
    body_from_marker: np.ndarray  # 4x4 (in parent rigid body frame, or link_8 for moving_finger)
    marker_from_tcp: np.ndarray | None  # 4x4 (for fixed markers; nominal zero-jaw for moving)
    joint_origin_in_body: np.ndarray | None = None
    joint_axis_in_body: np.ndarray | None = None
    placement_label: str = ""
    enabled: bool = True

    def body_from_marker_at(self, jaw_cad_deg: float | None = None) -> np.ndarray:
        """Transform from parent body (link_7 or world) to marker frame."""
        if self.rigidity != "moving_finger":
            return self.body_from_marker
        if jaw_cad_deg is None or self.joint_origin_in_body is None or self.joint_axis_in_body is None:
            raise ValueError(f"Moving finger marker {self.marker_id} requires synchronized jaw angle")
        # link_8 origin in link_7 IS joint_origin_in_body; rotation around joint_axis_in_body
        rot = Rotation.from_rotvec(
            np.asarray(self.joint_axis_in_body, dtype=float) * np.deg2rad(float(jaw_cad_deg))
        ).as_matrix()
        t_body_link8 = np.eye(4, dtype=float)
        t_body_link8[:3, :3] = rot
        t_body_link8[:3, 3] = np.asarray(self.joint_origin_in_body, dtype=float)
        return validate_pose(t_body_link8 @ self.body_from_marker)

    def corners_in_body(self, jaw_cad_deg: float | None = None) -> np.ndarray:
        tf = self.body_from_marker_at(jaw_cad_deg)
        local = marker_corners_local(self.size_m)
        return (tf[:3, :3] @ local.T).T + tf[:3, 3]

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "marker_id": int(self.marker_id),
            "family": self.family,
            "size_m": float(self.size_m),
            "target": self.target,
            "rigidity": self.rigidity,
            "placement_label": self.placement_label,
            "enabled": bool(self.enabled),
            "body_from_marker": self.body_from_marker.tolist(),
            "marker_from_tcp": self.marker_from_tcp.tolist() if self.marker_from_tcp is not None else None,
        }
        if self.rigidity == "moving_finger":
            payload["joint_origin_in_body"] = (
                self.joint_origin_in_body.tolist() if self.joint_origin_in_body is not None else None
            )
            payload["joint_axis_in_body"] = (
                self.joint_axis_in_body.tolist() if self.joint_axis_in_body is not None else None
            )
        return payload

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> MarkerSpec:
        family = str(raw.get("family", "tag36h11"))
        if family not in SUPPORTED_FAMILIES:
            raise ValueError(f"Unsupported marker family: {family}")
        target = str(raw["target"])
        if target not in SIDES_AND_WORLD:
            raise ValueError(f"Marker target must be one of {SIDES_AND_WORLD}, got {target!r}")
        rigidity = str(raw["rigidity"])
        if rigidity not in RIGIDITY_KINDS:
            raise ValueError(f"Marker rigidity must be one of {RIGIDITY_KINDS}, got {rigidity!r}")
        size_m = float(raw["size_m"])
        if not np.isfinite(size_m) or not 0.005 <= size_m <= 0.5:
            raise ValueError(f"Marker size_m out of range [0.005, 0.5]: {size_m}")
        b_m = validate_pose(raw["body_from_marker"])
        m_tcp = validate_pose(raw["marker_from_tcp"]) if raw.get("marker_from_tcp") is not None else None
        j_orig = np.asarray(raw["joint_origin_in_body"], dtype=float) if raw.get("joint_origin_in_body") is not None else None
        j_axis = np.asarray(raw["joint_axis_in_body"], dtype=float) if raw.get("joint_axis_in_body") is not None else None
        if j_axis is not None:
            norm = float(np.linalg.norm(j_axis))
            if norm < 1e-8:
                raise ValueError("joint_axis_in_body must be nonzero")
            j_axis = j_axis / norm
        return cls(
            marker_id=int(raw["marker_id"]),
            family=family,
            size_m=size_m,
            target=target,
            rigidity=rigidity,
            body_from_marker=b_m,
            marker_from_tcp=m_tcp,
            joint_origin_in_body=j_orig,
            joint_axis_in_body=j_axis,
            placement_label=str(raw.get("placement_label", "")),
            enabled=bool(raw.get("enabled", True)),
        )


@dataclass
class MarkerBoardConfig:
    schema: str = BOARD_SCHEMA
    calibration_id: str = "cad-default-v1"
    cad_revision: str = CAD_REVISION
    family: str = "tag36h11"
    body_from_tcp: dict[str, np.ndarray] = field(default_factory=dict)
    markers: list[MarkerSpec] = field(default_factory=list)
    world_axes_definition: dict[str, str] = field(
        default_factory=lambda: {
            "origin": "tabletop workspace center between markers 100..103",
            "x": "operator right (+X)",
            "y": "operator forward into table (+Y)",
            "z": "table normal upward (+Z)",
        }
    )

    def validate(self) -> None:
        if self.schema != BOARD_SCHEMA:
            raise ValueError(f"Unsupported board schema: {self.schema}")
        if self.family not in SUPPORTED_FAMILIES:
            raise ValueError(f"Unsupported family: {self.family}")
        seen_ids: set[int] = set()
        for m in self.markers:
            if m.family != self.family or not 0 <= m.marker_id < DICTIONARY_SIZE[self.family]:
                raise ValueError(f"Marker ID {m.marker_id} is outside the {self.family} dictionary or uses a different family")
            if m.marker_id in seen_ids:
                raise ValueError(f"Duplicate marker_id {m.marker_id} in board config")
            seen_ids.add(m.marker_id)
            if m.target in ("left", "right") and m.target not in self.body_from_tcp:
                raise ValueError(f"Missing body_from_tcp for side {m.target}")

    def markers_for(self, target: str, *, include_moving: bool = False, only_enabled: bool = True) -> list[MarkerSpec]:
        return [
            m
            for m in self.markers
            if m.target == target
            and (not only_enabled or m.enabled)
            and (include_moving or m.rigidity != "moving_finger")
        ]

    def by_id(self, *, only_enabled: bool = True) -> dict[int, MarkerSpec]:
        return {m.marker_id: m for m in self.markers if (not only_enabled or m.enabled)}

    def content_sha256(self) -> str:
        payload = json.dumps(self.to_dict(), sort_keys=True, allow_nan=False).encode("utf-8")
        return hashlib.sha256(payload).hexdigest()

    def table_sha256(self) -> str:
        payload = {"markers": [m.to_dict() for m in self.markers_for("world")], "axes": self.world_axes_definition}
        return hashlib.sha256(json.dumps(payload, sort_keys=True, allow_nan=False).encode()).hexdigest()

    def gripper_sha256(self, side: str) -> str:
        markers = [m.to_dict() for m in self.markers_for(side) if m.rigidity == "fixed_body"]
        return hashlib.sha256(json.dumps(markers, sort_keys=True, allow_nan=False).encode()).hexdigest()

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": self.schema,
            "calibration_id": self.calibration_id,
            "cad_revision": self.cad_revision,
            "family": self.family,
            "world_axes_definition": dict(self.world_axes_definition),
            "body_from_tcp": {k: validate_pose(v).tolist() for k, v in self.body_from_tcp.items()},
            "markers": [m.to_dict() for m in self.markers],
        }

    def save(self, path: str | Path) -> Path:
        self.validate()
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        if p.suffix.lower() == ".json":
            p.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        else:
            p.write_text(yaml.safe_dump(self.to_dict(), sort_keys=False, allow_unicode=True), encoding="utf-8")
        return p

    @classmethod
    def load(cls, path: str | Path) -> MarkerBoardConfig:
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(raw)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> MarkerBoardConfig:
        cfg = cls(
            schema=str(raw.get("schema", BOARD_SCHEMA)),
            calibration_id=str(raw.get("calibration_id", "custom")),
            cad_revision=str(raw.get("cad_revision", CAD_REVISION)),
            family=str(raw.get("family", "tag36h11")),
            world_axes_definition=dict(raw.get("world_axes_definition", {})),
            body_from_tcp={k: validate_pose(v) for k, v in raw.get("body_from_tcp", {}).items()},
            markers=[MarkerSpec.from_dict(item) for item in raw.get("markers", [])],
        )
        cfg.validate()
        return cfg


def build_default_cad_marker_config(
    *,
    finger_size_m: float = 0.008,
    fixed_top_size_m: float = 0.020,
    fixed_side_size_m: float = 0.028,
    table_size_m: float = 0.065,
    table_width_x_m: float = 0.44,
    table_depth_y_m: float = 0.30,
    table_center_xy_m: tuple[float, float] = (0.0, 0.22),
) -> MarkerBoardConfig:
    """Build the default CAD-aligned MarkerBoardConfig using With Camera link_7/link_8 geometry.

    Each HumanGripper body frame is ``l_link_7`` (left) and ``r_link_7`` (right), so
    ``body_from_tcp`` equals the exact URDF ``joint7_L`` / ``joint7_R`` transform.
    Sizes are black-border dimensions. The white quiet zone adds 25% to the printed width.
    - IDs 0, 4: Fixed finger, 8 mm black border (10 mm printed), optional calibration observation
    - IDs 1, 5: Moving finger, 8 mm black border (10 mm printed), encoder-coupled
    - IDs 2, 6: Fixed housing top, 20 mm black border (25 mm printed)
    - IDs 3, 7: Fixed housing side, nominal 28 mm. Measure the available face and adjust before printing.
    - IDs 100..103: Table corners (LB, RB, LF, RF), 65 mm
    """
    body_from_tcp = {}
    markers: list[MarkerSpec] = []

    for side, base_id in (("left", 0), ("right", 4)):
        sign_x = 1.0 if side == "left" else -1.0  # outward +X on left, -X on right in TCP frame!
        # Wait: verify! In with_camera_cad output earlier:
        # For RIGHT: r_integrated_camera_mount outer side is x=-55.2 mm (-X), link7_from_tcp = [+20.0, +24.69, +17.76]
        # For LEFT:  l_integrated_camera_mount outer side is x=+55.2 mm (+X), link7_from_tcp = [-20.0, +24.69, +17.76]
        t_body_tcp = pose(LINK7_FROM_TCP_M[side], [0.0, 0.0, 0.0, 1.0])
        body_from_tcp[side] = t_body_tcp

        # ID 0 / 4: Fixed finger distal outer slope (in TCP frame: [sign_x * 0.0468, 0.0429, -0.0171])
        tcp_from_m0 = marker_frame_from_normal(
            center_m=[sign_x * 0.047, 0.045, -0.017],
            normal_out=[sign_x * 0.94, 0.34, 0.016],
            up_hint=[0.0, 0.0, 1.0],
        )
        b_m0 = validate_pose(t_body_tcp @ tcp_from_m0)
        markers.append(
            MarkerSpec(
                marker_id=base_id + 0,
                family="tag36h11",
                size_m=finger_size_m,
                target=side,
                rigidity="fixed_finger",
                body_from_marker=b_m0,
                marker_from_tcp=inverse(tcp_from_m0),
                placement_label=f"{side} fixed finger outer face (integrated_camera_mount distal)",
                enabled=False,
            )
        )

        # ID 1 / 5: Moving finger outer face (in link_8 frame!)
        # In TCP (= zero-jaw link_8) frame: for RIGHT r_link_8 outer face has c=[+22.4, +34.3, -19.3] mm, normal=[-0.707, +0.707, 0]?
        # Wait: on right, r_link_8 is on the +X side of r_link_7's fixed finger; outer side of r_link_8 faces +X/+Y (c=[26.0, 16.5, -20.1], n=[+0.778, -0.629, 0] or [+0.946, -0.325, 0] or top [0, 0, +1]).
        # Specifically for moving jaw: outer side (away from grasp pad) is -sign_x side!
        # Let's place ID 1 / 5 on the outer side of link_8 (opposite the TPU pad, y=28 mm, z=-18 mm, normal pointing outward (-sign_x, 0.35, 0) tilted slightly up).
        link8_from_m1 = marker_frame_from_normal(
            center_m=[-sign_x * 0.016, 0.028, -0.015],
            normal_out=[-sign_x * 0.85, -0.30, 0.42],
            up_hint=[0.0, 0.0, 1.0],
        )
        markers.append(
            MarkerSpec(
                marker_id=base_id + 1,
                family="tag36h11",
                size_m=finger_size_m,
                target=side,
                rigidity="moving_finger",
                body_from_marker=link8_from_m1,
                marker_from_tcp=inverse(link8_from_m1),
                joint_origin_in_body=LINK7_FROM_TCP_M[side].copy(),
                joint_axis_in_body=JAW_AXIS_IN_LINK7[side].copy(),
                placement_label=f"{side} moving finger outer face (link_8, encoder-coupled)",
                enabled=False,
            )
        )

        # ID 2 / 6: Fixed housing top tag plate above camera bracket (TCP z=+0.072 m, y=-0.025 m, facing +Z/+Y upward)
        # Clear of wrist camera lens (lens points +Y/+Z from y=-0.017, z=0.053 downward 25 deg)!
        tcp_from_m2 = marker_frame_from_normal(
            center_m=[sign_x * 0.0165, -0.032, 0.073],
            normal_out=[0.0, 0.15, 0.9887],
            up_hint=[0.0, 1.0, 0.0],
        )
        b_m2 = validate_pose(t_body_tcp @ tcp_from_m2)
        markers.append(
            MarkerSpec(
                marker_id=base_id + 2,
                family="tag36h11",
                size_m=fixed_top_size_m,
                target=side,
                rigidity="fixed_body",
                body_from_marker=b_m2,
                marker_from_tcp=inverse(tcp_from_m2),
                placement_label=f"{side} fixed housing top tag plate (camera mount crown)",
            )
        )

        # ID 3 / 7: Fixed housing outer side face ("L" / "R" face at x = sign_x * 55.2 mm, y = +1.9 mm, z = -16.9 mm)
        tcp_from_m3 = marker_frame_from_normal(
            center_m=[sign_x * 0.0552, 0.002, -0.017],
            normal_out=[sign_x * 1.0, 0.0, 0.017],
            up_hint=[0.0, 0.0, 1.0],
        )
        b_m3 = validate_pose(t_body_tcp @ tcp_from_m3)
        markers.append(
            MarkerSpec(
                marker_id=base_id + 3,
                family="tag36h11",
                size_m=fixed_side_size_m,
                target=side,
                rigidity="fixed_body",
                body_from_marker=b_m3,
                marker_from_tcp=inverse(tcp_from_m3),
                placement_label=f"{side} fixed housing outer side face (L/R label face)",
            )
        )

    # Table markers IDs 100..103 in shared Table World (+X right, +Y forward, +Z up)
    cx, cy = table_center_xy_m
    hx, hy = 0.5 * table_width_x_m, 0.5 * table_depth_y_m
    table_positions = (
        (100, "table left-back", [cx - hx, cy + hy, 0.0]),
        (101, "table right-back", [cx + hx, cy + hy, 0.0]),
        (102, "table left-front", [cx - hx, cy - hy, 0.0]),
        (103, "table right-front", [cx + hx, cy - hy, 0.0]),
    )
    for mid, label, pos in table_positions:
        w_m = marker_frame_from_normal(pos, [0.0, 0.0, 1.0], [0.0, 1.0, 0.0])
        markers.append(
            MarkerSpec(
                marker_id=mid,
                family="tag36h11",
                size_m=table_size_m,
                target="world",
                rigidity="table_world",
                body_from_marker=w_m,
                marker_from_tcp=None,
                placement_label=label,
            )
        )

    return MarkerBoardConfig(body_from_tcp=body_from_tcp, markers=markers)


def marker_pixel_budget(
    size_m: float,
    fx_px: float,
    distance_m: float,
    *,
    tilt_deg: float = 35.0,
) -> dict[str, float | bool]:
    """Compute projected marker pixel width and per-bit cell width for tag36h11 (8x8 cells)."""
    px_front = float(fx_px * size_m / max(distance_m, 0.05))
    px_tilted = float(px_front * np.cos(np.deg2rad(tilt_deg)))
    cells = 8.0  # 6x6 data + 1-cell border on each side
    return {
        "size_mm": float(size_m * 1000.0),
        "distance_m": float(distance_m),
        "projected_px_front": px_front,
        "projected_px_tilted": px_tilted,
        "cell_px_front": px_front / cells,
        "cell_px_tilted": px_tilted / cells,
        "adequate_for_detection": bool(px_tilted >= 20.0 and (px_tilted / cells) >= 2.5),
    }
