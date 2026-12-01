# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Translate native capture settings into LeRobot camera settings."""

from typing import Any

from pydantic import BaseModel, ConfigDict, Field, field_validator

from lerobot.cameras.utils import clockwise_camera_rotation, rotated_camera_dimensions


def validate_camera_rotations(cameras: dict[str, dict[str, Any]]) -> dict[str, dict[str, Any]]:
    """Reject invalid OpenCV rotations without changing the API payload."""
    for name, config in cameras.items():
        if config.get("type", "opencv") != "opencv":
            continue
        rotation = config.get("rotation", 0)
        try:
            clockwise_camera_rotation(rotation)
        except ValueError as exc:
            raise ValueError(f"Camera '{name}' {exc}.") from exc
    return cameras


def lerobot_camera_settings(config: dict[str, Any]) -> dict[str, Any]:
    """Return LeRobot output dimensions and its signed rotation value.

    The API dimensions describe the native capture mode. LeRobot camera config
    dimensions describe the rotated output, so quarter-turns swap them.
    """
    validate_camera_rotations({"camera": config})
    settings = config.copy()
    if config.get("type", "opencv") != "opencv":
        return settings

    rotation = clockwise_camera_rotation(config.get("rotation", 0))
    if rotation.value in (90, -90):
        settings["width"], settings["height"] = rotated_camera_dimensions(
            config.get("width"), config.get("height"), rotation
        )
    # Preserve omission for legacy CLI payloads. LeRobot defaults to no rotation.
    if "rotation" in config:
        settings["rotation"] = rotation.value
    return settings


class PhysicalCameraSettings(BaseModel):
    """Native capture mode shared by timed camera tests and Mocopi recordings."""

    model_config = ConfigDict(extra="forbid")
    device: str | int = ""
    physical_id: str | None = None
    hardware_id: str | None = None
    name: str = ""
    enabled: bool = True
    width: int = Field(640, ge=16, le=4096, multiple_of=2)
    height: int = Field(480, ge=16, le=2160, multiple_of=2)
    fps: int = Field(30, ge=1, le=60)
    fourcc: str = Field("MJPG", min_length=4, max_length=4)
    rotation: int = 0

    @field_validator("rotation", mode="before")
    @classmethod
    def valid_rotation(cls, value):
        clockwise_camera_rotation(value)
        return value
