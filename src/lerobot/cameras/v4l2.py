"""Discover Linux video capture endpoints without starting a stream."""

import os
import re
import struct
import subprocess
from pathlib import Path

DEV = Path("/dev")
SYS = Path("/sys/class/video4linux")


def _read(path: Path) -> str | None:
    try:
        return path.read_text().strip() or None
    except OSError:
        return None


def _query(node: Path) -> tuple[bool, str]:
    import fcntl

    # Linux struct v4l2_capability (104 bytes), VIDIOC_QUERYCAP.
    data = bytearray(104)
    fd = os.open(node, os.O_RDONLY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, 0x80685600, data, True)
    finally:
        os.close(fd)
    _, capabilities, device_caps = struct.unpack_from("=III", data, 80)
    caps = device_caps if capabilities & 0x80000000 else capabilities
    # VIDEO_CAPTURE or VIDEO_CAPTURE_MPLANE. Metadata and output nodes have their own bits.
    return bool(caps & (0x1 | 0x1000)), bytes(data[48:80]).split(b"\0", 1)[0].decode(errors="replace")


def _aliases(node: Path) -> list[str]:
    return [
        str(path)
        for directory in ("by-id", "by-path")
        for path in sorted((DEV / "v4l" / directory).glob("*"))
        if path.resolve() == node
    ]


def describe_camera(device: str | int) -> dict:
    """Identify the capture endpoint and its parent physical camera."""
    if isinstance(device, int) or (isinstance(device, str) and device.isdecimal()):
        device = str(DEV / f"video{device}")
    node = Path(device).resolve()
    if node.parent != DEV or not re.fullmatch(r"video\d+", node.name) or not node.is_char_device():
        raise ValueError(f"Camera is unavailable: {device}")
    capture, bus = _query(node)
    aliases = _aliases(node)
    root = (SYS / node.name / "device").resolve()
    physical = next((parent for parent in (root, *root.parents) if (parent / "idVendor").is_file()), None)
    identity = str(physical) if physical else (bus or str(root))
    name = _read(SYS / node.name / "name") or node.name
    hardware_id = (
        "/".join(_read(physical / key) or "" for key in ("idVendor", "idProduct", "serial"))
        if physical
        else name
    )
    return {
        "node": str(node),
        "device": aliases[0] if aliases else str(node),
        "aliases": aliases,
        "index": int(node.name.removeprefix("video")),
        "name": name,
        "physical_id": identity,
        "hardware_id": hardware_id,
        "capture": capture,
        "available": capture,
    }


def resolve_camera_set(cameras: dict[str, dict], *, fake: bool = False) -> dict[str, dict]:
    """Validate enabled cameras as a set, preserving explicit stable paths."""
    selected = {}
    roles_by_device = {}
    for role, camera in cameras.items():
        if not camera.get("enabled", True):
            continue
        device = camera.get("device")
        if fake:
            selected[role] = {
                **camera,
                "device": device or f"fake:{role}",
                "physical_id": f"fake:{role}",
                "hardware_id": None,
                "device_name": None,
            }
            continue
        if device is None or str(device).strip() == "":
            raise ValueError(f"{role}: select a camera device")
        try:
            info = describe_camera(device)
        except (OSError, ValueError) as exc:
            raise ValueError(f"{role}: {exc}") from exc
        if not info["capture"]:
            raise ValueError(f"{role}: {device} is not a video capture endpoint")
        physical = info["physical_id"]
        if any(
            camera.get(key) and camera[key] != value
            for key, value in (
                ("physical_id", physical),
                ("hardware_id", info.get("hardware_id")),
                ("device_name", info["name"]),
            )
        ):
            raise ValueError(
                f"{role}: the configured path now points to a different camera; select and test it again"
            )
        if physical in roles_by_device:
            raise ValueError(f"{roles_by_device[physical]} and {role} select the same physical camera")
        roles_by_device[physical] = role
        selected[role] = {
            **camera,
            "device": str(device) if str(device).startswith("/dev/v4l/") else info["device"],
            "physical_id": physical,
            "hardware_id": info.get("hardware_id"),
            "device_name": info["name"],
        }
    if not selected:
        raise ValueError("Enable at least one camera")
    return selected


def parse_camera_modes(text: str) -> list[dict]:
    modes = {}
    mode = None
    fourcc = None
    for line in text.splitlines():
        if match := re.search(r"\[\d+\]:\s*'(.{4})'", line):
            fourcc = match[1]
            mode = None
        elif fourcc and (match := re.search(r"Size: Discrete (\d+)x(\d+)", line)):
            key = (fourcc, int(match[1]), int(match[2]))
            mode = modes.setdefault(key, {"fourcc": fourcc, "width": key[1], "height": key[2], "fps": []})
        elif (
            mode is not None
            and "Interval: Discrete" in line
            and (match := re.search(r"\(([0-9.]+) fps\)", line))
        ):
            fps = float(match[1])
            if fps not in mode["fps"]:
                mode["fps"].append(fps)
    return list(modes.values())


def list_cameras(*, with_modes: bool = True, include_unavailable: bool = False) -> list[dict]:
    cameras = []
    for node in sorted(DEV.glob("video*")):
        try:
            info = describe_camera(str(node))
        except (ValueError, OSError):
            continue
        if not info["capture"] and not include_unavailable:
            continue
        if with_modes and info["capture"]:
            try:
                listing = subprocess.run(
                    ["v4l2-ctl", "-d", str(node), "--list-formats-ext"],
                    capture_output=True,
                    check=True,
                    timeout=2,
                    text=True,
                )
                info["modes"] = parse_camera_modes(listing.stdout)
            except (OSError, subprocess.SubprocessError):
                info["modes"] = []
        cameras.append(info)
    return cameras
