"""Camera provenance checks for managed demonstration datasets."""

import json
from pathlib import Path

CAMERA_CAPTURE = Path("meta/camera_capture.json")
CAMERA_MANIFESTS = {
    "mocopi_dataset.json": "mocopi",
    "mocopi_joint_dataset.json": "mocopi-joints",
    "human_gripper_dataset.json": "human-gripper",
}


def _capture_modes(profiles):
    return {
        name: (
            profile["width"],
            profile["height"],
            profile.get("rotation", 0),
            profile.get("nominal_fps", profile.get("fps")),
            profile.get("fourcc"),
            profile.get("actual_fourcc", profile.get("fourcc")),
            profile.get("physical_id") or profile.get("device"),
        )
        for name, profile in profiles.items()
    }


def merge_camera_profiles(current, incoming):
    """Keep the strongest identity recorded for each compatible camera."""
    error = "Cannot combine datasets without matching camera profiles (roles, mode, rotation and identity)"
    if current is None or incoming is None or _capture_modes(current) != _capture_modes(incoming):
        raise ValueError(error)
    profiles = current.copy()
    for name, new in incoming.items():
        old = current[name]
        first_id, next_id = old.get("hardware_id"), new.get("hardware_id")
        first_name, next_name = old.get("device_name"), new.get("device_name")
        if first_name and next_name and first_name != next_name:
            raise ValueError(error)
        if bool(first_id) != bool(next_id):
            # Earlier recordings kept the device name and USB port but had no serial fingerprint.
            if not first_name or first_name != next_name:
                raise ValueError(error)
        elif first_id != next_id:
            raise ValueError(error)
        if next_id and not first_id:
            profiles[name] = new
    return profiles


def dataset_camera_capture(root):
    root = Path(root)
    if (root / CAMERA_CAPTURE).is_file():
        return json.loads((root / CAMERA_CAPTURE).read_text())
    for filename, mode in CAMERA_MANIFESTS.items():
        file = root / "meta" / filename
        if file.is_file():
            return {"mode": mode, "cameras": json.loads(file.read_text()).get("cameras")}
    return None


def compatible_camera_capture(roots):
    profiles = [dataset_camera_capture(root) for root in roots]
    if not any(profiles):
        return None
    first = profiles[0]
    if not first or first.get("cameras") is None:
        raise ValueError("Cannot merge with missing managed camera provenance")
    cameras = first["cameras"]
    for profile in profiles[1:]:
        if not profile or profile.get("cameras") is None or profile["mode"] != first["mode"]:
            raise ValueError("Cannot merge with missing or incompatible managed camera provenance")
        cameras = merge_camera_profiles(cameras, profile["cameras"])
    return {**first, "cameras": cameras}


def save_camera_capture(root, profile):
    if profile is not None:
        (Path(root) / CAMERA_CAPTURE).write_text(json.dumps(profile, indent=2, allow_nan=False) + "\n")
