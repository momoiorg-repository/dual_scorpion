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

"""
Helper to recalibrate your device (robot or teleoperator).

Requires: pip install 'lerobot[hardware]'

Example:

```shell
lerobot-calibrate \
    --teleop.type=so100_leader \
    --teleop.port=/dev/tty.usbmodem58760431551 \
    --teleop.id=blue
```
"""

import logging
from dataclasses import asdict, dataclass
from pprint import pformat

import draccus

from lerobot.cameras.opencv import OpenCVCameraConfig  # noqa: F401
from lerobot.cameras.realsense import RealSenseCameraConfig  # noqa: F401
from lerobot.motors.human_gripper import HumanGripperSetupConfig, calibrate_human_gripper
from lerobot.robots import (  # noqa: F401
    Robot,
    RobotConfig,
    bi_openarm_follower,
    bi_rebot_b601_follower,
    bi_so_follower,
    bi_yam_follower,
    dual_scorpion_follower,
    hope_jr,
    koch_follower,
    lekiwi,
    make_robot_from_config,
    omx_follower,
    openarm_follower,
    rebot_b601_follower,
    so_follower,
    yam_follower,
)
from lerobot.teleoperators import (  # noqa: F401
    Teleoperator,
    TeleoperatorConfig,
    bi_openarm_leader,
    bi_openarm_mini,
    bi_rebot_102_leader,
    bi_so_leader,
    dual_scorpion_leader,
    homunculus,
    koch_leader,
    make_teleoperator_from_config,
    omx_leader,
    openarm_leader,
    openarm_mini,
    rebot_102_leader,
    so_leader,
    unitree_g1,
)
from lerobot.utils.import_utils import register_third_party_plugins
from lerobot.utils.utils import init_logging


@dataclass
class CalibrateConfig:
    teleop: TeleoperatorConfig | None = None
    robot: RobotConfig | None = None
    joints: str | None = None
    human_gripper: HumanGripperSetupConfig | None = None

    def __post_init__(self) -> None:
        if sum(device is not None for device in (self.teleop, self.robot, self.human_gripper)) != 1:
            raise ValueError("Choose exactly one of teleop, robot, or human_gripper.")
        if self.joints is not None and not self.joints.strip():
            raise ValueError("--joints must be a comma-separated list of joints.")
        if self.joints is not None and self.human_gripper is not None:
            raise ValueError("The HumanGripper has one motor. Select it with `human_gripper.name`.")

    @property
    def device(self) -> RobotConfig | TeleoperatorConfig | HumanGripperSetupConfig:
        """The device config given on the CLI."""
        if self.robot is not None:
            return self.robot
        if self.teleop is not None:
            return self.teleop
        if self.human_gripper is not None:
            return self.human_gripper
        raise ValueError("Choose exactly one of teleop, robot, or human_gripper.")


@draccus.wrap()
def calibrate(cfg: CalibrateConfig) -> None:
    init_logging()
    logging.info(pformat(asdict(cfg)))

    config = cfg.device
    if isinstance(config, HumanGripperSetupConfig):
        input(f"Connect only the {config.name} motor to the controller on {config.port} and press Enter.")
        path = calibrate_human_gripper(config, lambda prompt: input(f"{prompt} Press Enter."))
        print(f"Calibration saved to {path}")
        return

    device: Robot | Teleoperator
    if isinstance(config, RobotConfig):
        device = make_robot_from_config(config)
    else:
        device = make_teleoperator_from_config(config)

    device.connect(calibrate=False)

    try:
        if cfg.joints is None:
            device.calibrate()
        elif not hasattr(device, "calibrate_joints"):
            raise ValueError(f"{type(device).__name__} does not support partial joint calibration.")
        else:
            joints = [joint.strip() for joint in cfg.joints.split(",") if joint.strip()]
            device.calibrate_joints(joints)
    finally:
        device.disconnect()


def main():
    register_third_party_plugins()
    calibrate()


if __name__ == "__main__":
    main()
