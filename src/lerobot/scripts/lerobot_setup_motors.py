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
Helper to set motor ids and baudrate.

Example:

```shell
lerobot-setup-motors \
    --teleop.type=so100_leader \
    --teleop.port=/dev/tty.usbmodem575E0031751
```
"""

from dataclasses import dataclass

import draccus

from lerobot.motors.human_gripper import HumanGripperSetupConfig, setup_human_gripper
from lerobot.robots import (  # noqa: F401
    Robot,
    RobotConfig,
    bi_rebot_b601_follower,
    bi_so_follower,
    dual_scorpion_follower,
    koch_follower,
    lekiwi,
    make_robot_from_config,
    omx_follower,
    rebot_b601_follower,
    so_follower,
)
from lerobot.teleoperators import (  # noqa: F401
    Teleoperator,
    TeleoperatorConfig,
    bi_openarm_mini,
    bi_rebot_102_leader,
    bi_so_leader,
    dual_scorpion_leader,
    koch_leader,
    make_teleoperator_from_config,
    omx_leader,
    openarm_mini,
    rebot_102_leader,
    so_leader,
)
from lerobot.utils.import_utils import register_third_party_plugins


@dataclass
class SetupConfig:
    teleop: TeleoperatorConfig | None = None
    robot: RobotConfig | None = None
    arm: str | None = None
    human_gripper: HumanGripperSetupConfig | None = None

    def __post_init__(self) -> None:
        if sum(device is not None for device in (self.teleop, self.robot, self.human_gripper)) != 1:
            raise ValueError("Choose exactly one of teleop, robot, or human_gripper.")
        if self.arm is not None and self.arm not in ("left", "right", "both"):
            raise ValueError("`arm` must be one of: left, right, both.")
        if self.arm is not None and self.human_gripper is not None:
            raise ValueError("Select the side with `human_gripper.name`.")

    @property
    def device(self) -> RobotConfig | TeleoperatorConfig | HumanGripperSetupConfig:
        """The device config selected on the CLI."""
        if self.robot is not None:
            return self.robot
        if self.teleop is not None:
            return self.teleop
        if self.human_gripper is not None:
            return self.human_gripper
        raise ValueError("Choose exactly one of teleop, robot, or human_gripper.")


@draccus.wrap()
def setup_motors(cfg: SetupConfig) -> None:
    config = cfg.device
    if isinstance(config, HumanGripperSetupConfig):
        input(f"Connect only the {config.name} motor to the controller on {config.port} and press Enter.")
        baudrate = setup_human_gripper(config)
        print(f"{config.name} set to motor ID {config.motor_id} at {baudrate:,} baud.")
        return

    device: Robot | Teleoperator
    if isinstance(config, RobotConfig):
        device = make_robot_from_config(config)
    else:
        device = make_teleoperator_from_config(config)

    setup = getattr(device, "setup_motors", None)
    if not callable(setup):
        raise NotImplementedError(f"Device type '{config.type}' does not support motor setup.")
    if cfg.arm is None:
        setup()
    elif config.type in ("dual_scorpion_follower", "dual_scorpion_leader"):
        setup(arm=cfg.arm)
    else:
        raise ValueError(f"`arm` option is not supported for device type '{config.type}'.")


def main():
    register_third_party_plugins()
    setup_motors()


if __name__ == "__main__":
    main()
