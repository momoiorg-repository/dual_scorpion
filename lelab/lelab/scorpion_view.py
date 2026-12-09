"""Translate measured motor coordinates for the bundled Scorpion URDF."""

import hashlib
import json
import math
from pathlib import Path

WORKSPACE_ROOT = Path(__file__).resolve().parents[2]
SCORPION_MODEL_DIR = WORKSPACE_ROOT / "dual_scorpion_Full_urdf" / "with_camera"
SCORPION_MAPPING_DIR = WORKSPACE_ROOT / "config" / "mocopi" / "hardware"

# Browser joint visualization across the G-Fun/C270 base update. Sixteen joint
# definitions are identical and saved Cube joints reproduce the same TCP FK.
# Hardware mapping and contact validation keep their exact model checks.
_KINEMATIC_VISUAL_REVISIONS = {
    ("a3f50041c63d5eb95592320f9d81b8dafcee80f2e05d4bd3d99af157c38d5a82",
     "fbca506c9be338ebd431af3a8b05a98909b47e5038a1b106f81562b02e1b8772"),
    ("12cf653f94e47d53307354becf8b5d962e89b7fd5c49570f0e718831b55fee5f",
     "52fb9de4d9e684c567441e1ccba8cb26b68878d5b16ab805e296ed430cdec460"),
}


def supports_verified_view_mapping() -> bool:
    mocopi = WORKSPACE_ROOT / "telegrip_teleoperation/telegrip/mocopi"
    return (mocopi / "dataset/hardware_dataset.py").is_file()


def list_view_mappings() -> list[str]:
    """Return available Scorpion hardware mapping YAML filenames."""
    if not SCORPION_MAPPING_DIR.is_dir():
        return []
    return sorted(
        path.name
        for path in SCORPION_MAPPING_DIR.iterdir()
        if path.is_file() and path.suffix in {".yaml", ".yml"}
    )


def read_view_mapping(filename, robot):
    """Load a verified or partial Full CAD mapping and optional measured gripper endpoints."""
    if not filename or not supports_verified_view_mapping():
        return {}
    if Path(filename).name != filename or Path(filename).suffix not in {".yaml", ".yml"}:
        raise ValueError("Use the name of a mapping YAML in config/mocopi/hardware.")

    import yaml
    from telegrip.mocopi.dataset.fingerprint import file_sha256
    from telegrip.mocopi.dataset.hardware_dataset import (
        calibration_sha256,
        validate_mapping_document,
        validate_mapping_for_robot,
    )

    path = SCORPION_MAPPING_DIR / filename
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    current_mjcf = file_sha256(SCORPION_MODEL_DIR / "mujoco/scorpion.xml")
    compatible_mjcf = {mjcf for _, mjcf in _KINEMATIC_VISUAL_REVISIONS}
    allowed_mjcf = compatible_mjcf if current_mjcf in compatible_mjcf else {current_mjcf}
    if not isinstance(document, dict) or document.get("mujoco_model_sha256") not in allowed_mjcf:
        raise ValueError("Mapping MuJoCo model hash differs from the selected model or is missing")
    if document.get("verified") is True:
        validate_mapping_for_robot(document, robot)
    else:
        validate_mapping_document(document, require_verified=False, allow_calibration_assumed=True)
        if document.get("robot_id") != robot.id:
            raise ValueError(
                f"Mapping robot_id {document.get('robot_id')!r} does not match robot {robot.id!r}"
            )
        if document.get("calibration_sha256") != calibration_sha256(robot):
            raise ValueError("Mapping calibration hash differs from the current robot calibration")
    return document


def scorpion_joint_frame(positions, mapping):
    """Expose motor readings plus URDF radians wherever model calibration exists."""
    angles = {}
    for side, suffix in (("right", "R"), ("left", "L")):
        if side not in mapping.get("sides", {}):
            continue
        arm = mapping["sides"][side]
        for i, (sign, offset) in enumerate(zip(arm["sign"], arm["offset_deg"], strict=True)):
            if sign not in (-1, 1) or type(offset) not in (int, float) or not math.isfinite(offset):
                continue
            value = positions.get(f"{side}_joint{i}.pos")
            if value is not None and math.isfinite(value):
                angles[f"joint{i}_{suffix}"] = math.radians((value - offset) / sign)

        limits = mapping.get("view_gripper_deg", {}).get(side, {})
        closed, opened = limits.get("closed"), limits.get("open")
        gripper = positions.get(f"{side}_gripper.pos")
        if (
            all(type(value) in (int, float) and math.isfinite(value) for value in (closed, opened, gripper))
            and 0 <= gripper <= 100
        ):
            angles[f"joint{len(arm['sign'])}_{suffix}"] = math.radians(
                closed + (opened - closed) * gripper / 100
            )
    return {"robot_model": "dual_scorpion", "joints": angles, "motor_positions": positions}


def recorded_joint_frames(repo_id: str, episode_index: int, robot_name: str | None):
    from . import episode_media
    from .hardware import scorpion_follower
    from .utils.config import get_robot_record, is_valid_robot_name

    dataset_dir = episode_media.resolve_dataset_dir(repo_id)
    info = episode_media.read_info(dataset_dir)
    robot_type = info.get("robot_type")
    if robot_type not in ("dual_scorpion_follower", "so101_dual_follower", "dual_scorpion_kinematic"):
        raise ValueError("This episode uses a different robot.")
    names = info["features"].get("observation.state", {}).get("names")
    if not isinstance(names, list) or not names or not all(isinstance(name, str) for name in names):
        raise ValueError("The episode has no named observation.state joints.")

    mapping = {}
    manifest = dataset_dir / "meta" / "human_gripper_dataset.json"
    gripper_in_cad_degrees = manifest.is_file()
    display_revision = None
    if gripper_in_cad_degrees:
        document = json.loads(manifest.read_text())
        provenance = document.get("model_provenance")
        model = document.get("robot")
        recorded_revision = None
        if provenance is not None:
            recorded_revision = tuple(provenance[name]["sha256"] for name in ("urdf", "mjcf"))
        elif model and "urdf_sha256" in model and "mjcf_sha256" in model:
            recorded_revision = tuple(model[f"{name}_sha256"] for name in ("urdf", "mjcf"))
        if recorded_revision is not None:
            paths = [SCORPION_MODEL_DIR / name for name in ("urdf/scorpion.urdf", "mujoco/scorpion.xml")]
            if not all(path.is_file() for path in paths):
                raise ValueError("The With Camera model files are missing.")
            viewer_revision = tuple(hashlib.sha256(path.read_bytes()).hexdigest() for path in paths)
            if viewer_revision != recorded_revision:
                if not {viewer_revision, recorded_revision} <= _KINEMATIC_VISUAL_REVISIONS:
                    raise ValueError("The With Camera model in the viewer does not match this recording.")
                display_revision = {"recorded_mjcf_sha256": recorded_revision[1], "viewer_mjcf_sha256": viewer_revision[1],
                                    "scope": "kinematic_visualization"}
    if robot_type == "dual_scorpion_kinematic":
        # Converted joint datasets store Full CAD angles directly in degrees.
        mapping = {"sides": {side: {"sign": [1] * 7, "offset_deg": [0] * 7} for side in ("left", "right")}}
    elif robot_name is not None and is_valid_robot_name(robot_name):
        record = get_robot_record(robot_name)
        if record and record.get("robot_model") == "dual_scorpion" and record.get("view_mapping"):
            from lerobot.robots import make_robot_from_config

            robot = make_robot_from_config(
                scorpion_follower(
                    record["follower_left_port"], record["follower_right_port"], record["follower_config"]
                )
            )
            mapping = read_view_mapping(record["view_mapping"], robot)
    else:
        for manifest_name in ("dual_scorpion_follower_export.json", "mocopi_ft_dataset.json"):
            export_manifest = dataset_dir / "meta" / manifest_name
            if not export_manifest.is_file():
                continue
            try:
                import yaml

                exp_doc = json.loads(export_manifest.read_text(encoding="utf-8"))
                map_path = Path(str(exp_doc.get("mapping_path") or "")).resolve()
                if map_path.is_file():
                    loaded = yaml.safe_load(map_path.read_text(encoding="utf-8"))
                    if isinstance(loaded, dict):
                        mapping = loaded
                        break
            except Exception:
                mapping = {}

    frames = []
    for values in episode_media.load_episode_vectors(dataset_dir, episode_index, "observation.state"):
        positions = {key: value for key, value in zip(names, values, strict=True) if math.isfinite(value)}
        frame = scorpion_joint_frame(positions, mapping)
        if display_revision is not None:
            frame["model_compatibility"] = display_revision
        if gripper_in_cad_degrees and robot_type == "dual_scorpion_kinematic":
            for side, suffix in (("right", "R"), ("left", "L")):
                key = f"{side}_gripper.pos"
                if key in positions:
                    frame["joints"][f"joint7_{suffix}"] = math.radians(positions[key])
        frames.append(frame)
    return frames
