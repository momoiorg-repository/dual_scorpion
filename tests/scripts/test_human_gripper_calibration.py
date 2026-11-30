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

import json
import sys

import pytest

from lerobot.motors import Motor, MotorNormMode, human_gripper as gripper
from lerobot.scripts import lerobot_calibrate
from tests.mocks.mock_motors_bus import make_bus


def _mock_gripper(monkeypatch, name, model, motor_id):
    pytest.importorskip("rustypot")
    bus = make_bus({name: Motor(motor_id, model, MotorNormMode.RANGE_0_100)})
    wire = bus._bus
    wire.seed(motor_id, "model_number", bus._model_number(model))
    wire.seed(motor_id, "min_position_limit", 80)
    wire.seed(motor_id, "max_position_limit", bus.resolution(model) - 1)
    wire.seed(motor_id, "operating_mode", 1)
    wire.seed(motor_id, "homing_offset", 100)
    bus._bus = None
    monkeypatch.setattr(bus, "_open_bus", lambda: wire)

    def make_gripper_bus(config):
        assert (config.name, config.model, config.motor_id) == (name, model, motor_id)
        return bus

    monkeypatch.setattr(gripper, "_make_bus", make_gripper_bus)
    return wire


@pytest.mark.parametrize(
    ("name", "model", "motor_id", "positions", "drive_mode"),
    [
        ("HumanGripper_L", "sts3215", 1, (2047, 2300, 1800), 1),
        ("HumanGripper_R", "sts3215", 2, (2047, 1800, 2300), 0),
        ("HumanGripper_R", "scs0009", 1, (500, 400, 700), 0),
    ],
)
def test_calibrate_cli_saves_one_gripper(
    monkeypatch, tmp_path, capsys, name, model, motor_id, positions, drive_mode
):
    wire = _mock_gripper(monkeypatch, name, model, motor_id)
    monkeypatch.setattr(gripper, "HF_LEROBOT_CALIBRATION", tmp_path)
    steps = iter(zip(("halfway open", "Fully close", "Fully open"), positions, strict=True))

    def confirm(instruction):
        if instruction.startswith("Connect only"):
            return
        expected, position = next(steps)
        assert expected in instruction
        wire.seed(motor_id, "present_position", position)

    monkeypatch.setattr("builtins.input", confirm)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "lerobot-calibrate",
            f"--human_gripper.name={name}",
            "--human_gripper.port=/dev/test-gripper",
            f"--human_gripper.model={model}",
            f"--human_gripper.motor_id={motor_id}",
        ],
    )

    lerobot_calibrate.calibrate()

    assert next(steps, None) is None
    calibration_file = tmp_path / "teleoperators" / "human_gripper" / f"{name}.json"
    saved = json.loads(calibration_file.read_text())
    assert saved == {
        name: {
            "id": motor_id,
            "drive_mode": drive_mode,
            "homing_offset": 0,
            "range_min": min(positions[1:]),
            "range_max": max(positions[1:]),
        }
    }
    assert wire.stored(motor_id, "min_position_limit") == saved[name]["range_min"]
    assert wire.stored(motor_id, "max_position_limit") == saved[name]["range_max"]
    assert wire.torques == [([motor_id], False, 2)]
    assert wire.closed
    assert str(calibration_file) in capsys.readouterr().out


@pytest.mark.parametrize("cancel", [False, True])
def test_calibration_restores_previous_values_if_measurement_does_not_finish(monkeypatch, tmp_path, cancel):
    name = "HumanGripper_L"
    wire = _mock_gripper(monkeypatch, name, "sts3215", 1)
    monkeypatch.setattr(gripper, "HF_LEROBOT_CALIBRATION", tmp_path)
    wire.seed(1, "present_position", 2047)
    path = tmp_path / "teleoperators" / "human_gripper" / f"{name}.json"
    path.parent.mkdir(parents=True)
    path.write_text('{"previous": true}')

    def confirm(instruction):
        if cancel and instruction.startswith("Fully open"):
            raise KeyboardInterrupt

    error = KeyboardInterrupt if cancel else ValueError
    with pytest.raises(error):
        gripper.calibrate_human_gripper(gripper.HumanGripperSetupConfig(name, "/dev/test-gripper"), confirm)

    assert path.read_text() == '{"previous": true}'
    assert wire.stored(1, "min_position_limit") == 80
    assert wire.stored(1, "max_position_limit") == 4095
    assert wire.stored(1, "homing_offset") == 100
    assert wire.stored(1, "operating_mode") == 1
    assert wire.closed


def test_calibration_refuses_to_touch_another_motor(monkeypatch, tmp_path):
    name = "HumanGripper_L"
    wire = _mock_gripper(monkeypatch, name, "sts3215", 1)
    monkeypatch.setattr(gripper, "HF_LEROBOT_CALIBRATION", tmp_path)
    wire.seed(2, "model_number", wire.stored(1, "model_number"))

    with pytest.raises(RuntimeError, match="Found multiple motors"):
        gripper.calibrate_human_gripper(
            gripper.HumanGripperSetupConfig(name, "/dev/test-gripper"), pytest.fail
        )

    assert not wire.torques and not wire.writes
    assert wire.closed
