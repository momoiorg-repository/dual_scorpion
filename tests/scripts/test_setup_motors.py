# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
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

import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, call

import pytest

import lerobot.scripts.lerobot_setup_motors as motors_module
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.human_gripper import HumanGripperSetupConfig, setup_human_gripper


def test_main_registers_plugins_before_parsing(monkeypatch):
    calls = []
    monkeypatch.setattr(motors_module, "register_third_party_plugins", lambda: calls.append("register"))
    monkeypatch.setattr(motors_module, "setup_motors", lambda: calls.append("setup"))

    motors_module.main()

    assert calls == ["register", "setup"]


def test_setup_motors_accepts_third_party_device(monkeypatch):
    device = MagicMock()
    monkeypatch.setattr(motors_module, "make_teleoperator_from_config", lambda _: device)
    cfg = SimpleNamespace(device=SimpleNamespace(type="third_party"), arm=None)

    motors_module.setup_motors.__wrapped__(cfg)

    device.setup_motors.assert_called_once_with()


def test_setup_motors_reports_unsupported_device(monkeypatch):
    device = object()
    monkeypatch.setattr(motors_module, "make_teleoperator_from_config", lambda _: device)
    cfg = SimpleNamespace(device=SimpleNamespace(type="third_party"))

    with pytest.raises(NotImplementedError, match="third_party"):
        motors_module.setup_motors.__wrapped__(cfg)


@pytest.mark.parametrize("name", ["HumanGripper_L", "HumanGripper_R"])
def test_setup_motors_sets_up_one_human_gripper(monkeypatch, capsys, name):
    port = "/dev/test-gripper"
    bus = MagicMock(default_baudrate=1_000_000)
    factory = MagicMock(return_value=bus)
    prompt = MagicMock()
    monkeypatch.setattr("lerobot.motors.human_gripper.SerialMotorsBus", factory)
    monkeypatch.setattr("builtins.input", prompt)
    monkeypatch.setattr(
        sys,
        "argv",
        ["lerobot-setup-motors", f"--human_gripper.name={name}", f"--human_gripper.port={port}"],
    )

    motors_module.setup_motors()

    prompt.assert_called_once_with(
        f"Connect only the {name} motor to the controller on {port} and press Enter."
    )
    factory.assert_called_once_with(port=port, motors={name: Motor(1, "sts3215", MotorNormMode.RANGE_0_100)})
    assert bus.method_calls == [
        call.setup_motor(name),
        call.disconnect(disable_torque=False),
    ]
    assert f"{name} set to motor ID 1 at 1,000,000 baud." in capsys.readouterr().out


def test_human_gripper_releases_the_port_on_setup_failure(monkeypatch):
    bus = MagicMock()
    bus.setup_motor.side_effect = ConnectionError("Motor did not answer")
    monkeypatch.setattr("lerobot.motors.human_gripper.SerialMotorsBus", lambda **_: bus)

    with pytest.raises(ConnectionError, match="Motor did not answer"):
        setup_human_gripper(HumanGripperSetupConfig(name="HumanGripper_L", port="/dev/test-gripper"))

    bus.disconnect.assert_called_once_with(disable_torque=False)
