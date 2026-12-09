# Copyright 2024 The HuggingFace Inc. team. All rights reserved.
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

from __future__ import annotations

########################################################################################
# Utilities
########################################################################################
import time
from contextlib import nullcontext
from copy import copy
from typing import TYPE_CHECKING, Any, Protocol, TypeGuard

import numpy as np
import torch

from lerobot.policies import PreTrainedPolicy, prepare_observation_for_inference
from lerobot.utils.import_utils import _deepdiff_available, require_package

if TYPE_CHECKING or _deepdiff_available:
    from deepdiff import DeepDiff
else:
    DeepDiff = None

if TYPE_CHECKING:
    from lerobot.datasets import LeRobotDataset
    from lerobot.teleoperators import Teleoperator
from lerobot.lerobot_types import PolicyAction, RobotAction
from lerobot.processor import (
    PolicyProcessorPipeline,
    policy_output_to_transition,
    transition_to_policy_action,
)
from lerobot.robots import Robot


def predict_action(
    observation: dict[str, np.ndarray],
    policy: PreTrainedPolicy,
    device: torch.device,
    preprocessor: PolicyProcessorPipeline[dict[str, Any], dict[str, Any]],
    postprocessor: PolicyProcessorPipeline[PolicyAction, PolicyAction],
    use_amp: bool,
    task: str | None = None,
    robot_type: str | None = None,
):
    """
    Performs a single-step inference to predict a robot action from an observation.

    This function encapsulates the full inference pipeline:
    1. Prepares the observation by converting it to PyTorch tensors and adding a batch dimension.
    2. Runs the preprocessor pipeline on the observation.
    3. Feeds the processed observation to the policy to get a raw action.
    4. Runs the postprocessor pipeline on the raw action.
    5. Formats the final action by removing the batch dimension and moving it to the CPU.

    Args:
        observation: A dictionary of NumPy arrays representing the robot's current observation.
        policy: The `PreTrainedPolicy` model to use for action prediction.
        device: The `torch.device` (e.g., 'cuda' or 'cpu') to run inference on.
        preprocessor: The `PolicyProcessorPipeline` for preprocessing observations.
        postprocessor: The `PolicyProcessorPipeline` for postprocessing actions.
        use_amp: A boolean to enable/disable Automatic Mixed Precision for CUDA inference.
        task: An optional string identifier for the task.
        robot_type: An optional string identifier for the robot type.

    Returns:
        A `torch.Tensor` containing the predicted action, ready for the robot.
    """
    observation = copy(observation)
    with (
        torch.inference_mode(),
        torch.autocast(device_type=device.type) if device.type == "cuda" and use_amp else nullcontext(),
    ):
        # Convert to pytorch format: channel first and float32 in [0,1] with batch dimension
        observation = prepare_observation_for_inference(observation, device, task, robot_type)
        observation = preprocessor(observation)

        # Compute the next action with the policy
        # based on the current observation
        action = transition_to_policy_action(policy_output_to_transition(policy.select_action(observation)))

        action = postprocessor(action)

    return action


def sanity_check_dataset_name(repo_id, policy_cfg):
    """
    Validates the dataset repository name against the presence of a policy configuration.

    This function enforces a naming convention: a dataset repository ID should start with "eval_"
    if and only if a policy configuration is provided for evaluation purposes.

    Args:
        repo_id: The Hugging Face Hub repository ID of the dataset, or a local
            dataset name with no namespace.
        policy_cfg: The configuration object for the policy, or `None`.

    Raises:
        ValueError: If the naming convention is violated.
    """
    # Hub IDs are "namespace/name"; local recordings may pass a name with no slash.
    dataset_name = repo_id.split("/")[-1]
    # either repo_id doesnt start with "eval_" and there is no policy
    # or repo_id starts with "eval_" and there is a policy

    # Check if dataset_name starts with "eval_" but policy is missing
    if dataset_name.startswith("eval_") and policy_cfg is None:
        raise ValueError(
            f"Your dataset name begins with 'eval_' ({dataset_name}), but no policy is provided."
        )

    # Check if dataset_name does not start with "eval_" but policy is provided
    if not dataset_name.startswith("eval_") and policy_cfg is not None:
        raise ValueError(
            f"Your dataset name does not begin with 'eval_' ({dataset_name}), but a policy is provided ({policy_cfg.type})."
        )


def sanity_check_dataset_robot_compatibility(
    dataset: LeRobotDataset, robot: Robot, fps: int, features: dict
) -> None:
    """
    Checks if a dataset's metadata is compatible with the current robot and recording setup.

    This function compares key metadata fields (`robot_type`, `fps`, and `features`) from the
    dataset against the current configuration to ensure that appended data will be consistent.

    Args:
        dataset: The `LeRobotDataset` instance to check.
        robot: The `Robot` instance representing the current hardware setup.
        fps: The current recording frequency (frames per second).
        features: The dictionary of features for the current recording session.

    Raises:
        ValueError: If any of the checked metadata fields do not match.
    """
    require_package("deepdiff", extra="deepdiff-dep")

    from lerobot.utils.constants import DEFAULT_FEATURES

    fields = [
        ("robot_type", dataset.meta.robot_type, robot.robot_type),
        ("fps", dataset.fps, fps),
        ("features", dataset.features, {**features, **DEFAULT_FEATURES}),
    ]

    mismatches = []
    for field, dataset_value, present_value in fields:
        diff = DeepDiff(dataset_value, present_value, exclude_regex_paths=[r".*\['info'\]$"])
        if diff:
            mismatches.append(f"{field}: expected {present_value}, got {dataset_value}")

    if mismatches:
        raise ValueError(
            "Dataset metadata compatibility check failed with mismatches:\n" + "\n".join(mismatches)
        )


########################################################################################
# Teleoperator smooth handover helpers
# NOTE(Maxime): These functions use minimal type hints to maintain compatibility with utils
# being a root module.
########################################################################################


class ActuatedTeleoperator(Protocol):
    """A teleoperator whose arm can be driven: position feedback plus torque control."""

    def get_action(self) -> RobotAction: ...

    def send_feedback(self, feedback: dict[str, Any]) -> None: ...

    def enable_torque(self) -> None: ...

    def disable_torque(self) -> None: ...


def teleop_supports_feedback(teleop: Teleoperator) -> TypeGuard[ActuatedTeleoperator]:
    """Return True when the teleop can receive position feedback (is actuated).

    Actuated teleops (e.g. SO-101, OpenArmMini) have non-empty ``feedback_features``
    and expose ``enable_torque`` / ``disable_torque`` motor-control methods.

    TODO(Maxime): See if it is possible to unify this interface across teleops instead of duck-typing.
    """
    return (
        bool(teleop.feedback_features)
        and hasattr(teleop, "disable_torque")
        and hasattr(teleop, "enable_torque")
    )


def teleop_smooth_move_to(
    teleop: ActuatedTeleoperator, target_pos: RobotAction, duration_s: float = 2.0, fps: int = 30
) -> None:
    """Smoothly move an actuated teleop to ``target_pos`` via linear interpolation.

    Requires the teleoperator to support feedback (i.e. have non-empty
    ``feedback_features`` and implement ``disable_torque`` / ``enable_torque``).

    ``target_pos`` is expected to be in the teleop's action/feedback key space.
    For homogeneous setups (e.g. SO-101 leader + SO-101 follower) this matches
    the robot action key space directly.

    TODO(Maxime): This blocks up to ``duration_s`` seconds; during this time the
    follower robot does not receive new actions, which could be an issue on LeKiwi.
    """
    teleop.enable_torque()
    current = teleop.get_action()
    steps = max(int(duration_s * fps), 1)

    for step in range(steps + 1):
        t = step / steps
        interp = {
            k: current[k] * (1 - t) + target_pos[k] * t if k in target_pos else current[k] for k in current
        }
        teleop.send_feedback(interp)
        time.sleep(1 / fps)


def follower_smooth_move_to(
    robot, current: dict, target: dict, duration_s: float = 1.0, fps: int = 30
) -> None:
    """Smoothly move the follower robot from ``current`` to ``target`` action.

    Used when the teleop is non-actuated: instead of driving the leader arm to
    the follower, the follower is brought to the teleop's current pose so the
    robot meets the operator's hand rather than jumping to it on the first frame.

    Both ``current`` and ``target`` must be in the robot action key space
    (i.e. the output of ``robot_action_processor``).
    """
    steps = max(int(duration_s * fps), 1)

    for step in range(steps + 1):
        t = step / steps
        interp = {k: current[k] * (1 - t) + target[k] * t if k in target else current[k] for k in current}
        robot.send_action(interp)
        time.sleep(1 / fps)


def move_robot_to_pose(
    robot,
    target_pose: dict[str, float],
    *,
    max_arm_deg_s: float = 12.0,
    max_gripper_pct_s: float = 25.0,
    fps: int = 30,
    stop_event: Any = None,
) -> bool:
    """Smoothly move a follower robot to ``target_pose`` with bounded per-second speed.

    Reads the current encoder pose (preferring joint-only ``get_joint_positions()``
    when available), computes a duration ensuring step deltas fit within per-tick
    safety limits, and interpolates linearly until reaching ``target_pose``.
    Returns ``True`` if the move completed, ``False`` if interrupted via ``stop_event``.
    """
    if hasattr(robot, "get_joint_positions"):
        raw_obs = robot.get_joint_positions()
    else:
        raw_obs = robot.get_observation()
    current = {
        key: float(val)
        for key, val in raw_obs.items()
        if key.endswith(".pos") and np.isfinite(float(val))
    }
    target = {key: float(val) for key, val in target_pose.items() if key in current}
    if not target:
        return True

    arm_deltas = [abs(target[k] - current[k]) for k in target if not k.endswith("gripper.pos")]
    grip_deltas = [abs(target[k] - current[k]) for k in target if k.endswith("gripper.pos")]
    max_arm_delta = max(arm_deltas, default=0.0)
    max_grip_delta = max(grip_deltas, default=0.0)
    if max_arm_delta <= 0.5 and max_grip_delta <= 1.0:
        robot.send_action({k: target.get(k, current[k]) for k in current})
        return True

    arm_dur = max_arm_delta / max(float(max_arm_deg_s), 1.0)
    grip_dur = max_grip_delta / max(float(max_gripper_pct_s), 1.0)
    duration_s = max(0.5, arm_dur, grip_dur)
    eff_fps = max(int(fps), 10)
    steps = max(int(np.ceil(duration_s * eff_fps)), 1)
    dt = 1.0 / eff_fps

    for step in range(1, steps + 1):
        if stop_event is not None and stop_event.is_set():
            return False
        t = step / steps
        interp = {k: current[k] * (1.0 - t) + target.get(k, current[k]) * t for k in current}
        robot.send_action(interp)
        time.sleep(dt)

    # Confirm the arm actually reached the initial pose (allow short catch-up settle if servo lagged).
    settle_deadline = time.monotonic() + 3.0
    final_goal = {k: target.get(k, current[k]) for k in current}
    while True:
        obs_after = robot.get_joint_positions() if hasattr(robot, "get_joint_positions") else robot.get_observation()
        rem = {
            k: abs(final_goal[k] - float(obs_after[k]))
            for k in target
            if k in obs_after and not k.endswith("gripper.pos") and np.isfinite(float(obs_after[k]))
        }
        if not rem or max(rem.values()) <= 4.0:
            return True
        if time.monotonic() >= settle_deadline:
            worst_k = max(rem, key=rem.get)
            raise RuntimeError(
                f"初期姿勢へ到達できませんでした ({worst_k}: 残り {rem[worst_k]:.1f}°)。"
                "ロボットの 12V 電源・トルク・物理干渉を確認してください。"
            )
        if stop_event is not None and stop_event.is_set():
            return False
        robot.send_action(final_goal)
        time.sleep(dt)
    return True
