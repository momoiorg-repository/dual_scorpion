"""Camera provenance checks for managed demonstration datasets."""

import json
from pathlib import Path

CAMERA_CAPTURE = Path("meta/camera_capture.json")


def camera_compatibility(profiles):
    return {
        name: (
            profile["width"],
            profile["height"],
            profile.get("rotation", 0),
            profile.get("nominal_fps", profile.get("fps")),
            profile.get("actual_fourcc", profile.get("fourcc")),
            profile.get("physical_id") or profile.get("device"),
        )
        for name, profile in profiles.items()
    }


def dataset_camera_capture(root):
    root = Path(root)
    if (root / CAMERA_CAPTURE).is_file():
        return json.loads((root / CAMERA_CAPTURE).read_text())
    for filename, mode in (
        ("mocopi_dataset.json", "mocopi"),
        ("human_gripper_dataset.json", "human-gripper"),
    ):
        file = root / "meta" / filename
        if file.is_file():
            return {"mode": mode, "cameras": json.loads(file.read_text()).get("cameras")}
    return None


def compatible_camera_capture(roots):
    profiles = [dataset_camera_capture(root) for root in roots]
    if not any(profiles):
        return None
    first = profiles[0]
    if not first or not first.get("cameras"):
        raise ValueError("Cannot merge with missing managed camera provenance")
    signature = camera_compatibility(first["cameras"])
    if any(
        not profile
        or not profile.get("cameras")
        or profile["mode"] != first["mode"]
        or camera_compatibility(profile["cameras"]) != signature
        for profile in profiles[1:]
    ):
        raise ValueError(
            "Cannot merge datasets with different camera modes, rotation, identity or provenance"
        )
    return first


def save_camera_capture(root, profile):
    if profile is not None:
        (Path(root) / CAMERA_CAPTURE).write_text(json.dumps(profile, indent=2, allow_nan=False) + "\n")
