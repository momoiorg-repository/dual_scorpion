"""Offline Motor-bus tests for the HumanGripper replay command."""

from types import SimpleNamespace

import numpy as np
import pytest
from telegrip.mocopi.dataset import gripper_hardware as replay


class MockMotorBus:
    def __init__(self, name, clock, *, overcurrent=False, dropped=False):
        self.port = f"/mock/{name}"
        self.is_connected = False
        self.is_calibrated = True
        self.position = dict(zip(replay.MOTORS, (0, 0, 0, 0, 0, 0, 0, 55), strict=True))
        self.calibration = {
            key: SimpleNamespace(
                id=i, homing_offset=50 if name == "left" else 60, range_min=10, range_max=4000
            )
            for i, key in enumerate(replay.MOTORS, 1)
        }
        self.clock, self.overcurrent, self.dropped = clock, overcurrent, dropped
        self.writes = []
        self.torque_limit = 500
        self.cut_gripper = False
        self.fail_goal = False

    def connect(self):
        self.is_connected = True

    def disconnect(self, *, disable_torque):
        assert disable_torque is False
        self.is_connected = False

    def read_calibration(self):
        return self.calibration

    def read(self, register, motor, *, normalize=False):
        assert motor == "gripper" and not normalize
        if register == "Torque_Limit":
            return self.torque_limit
        if register == "Present_Load":
            return 0
        assert register == "Present_Current"
        return 99 if self.overcurrent and self.writes else 0

    def write(self, register, motor, value, *, normalize=False):
        assert motor == "gripper" and not normalize
        if register == "Torque_Limit":
            self.torque_limit = value
        else:
            assert register == "Torque_Enable" and value == 0
            self.cut_gripper = True

    def sync_read(self, register, names, *, normalize=True):
        if register == "Operating_Mode":
            return dict.fromkeys(names, 0)
        if register == "Torque_Enable":
            return dict.fromkeys(names, 1)
        if register == "Goal_Position" and self.fail_goal:
            self.fail_goal = False
            raise ConnectionError("dropped command echo")
        values = {key: self.position[key] for key in names}
        return values if normalize else {key: round(value * 10) for key, value in values.items()}

    def sync_write(self, register, command):
        assert register == "Goal_Position"
        self.writes.append((self.clock(), command.copy()))
        self.position.update(command)
        if self.dropped and len(self.writes) == 1:
            self.fail_goal = True


@pytest.fixture
def schedule():
    class Clock:
        stamp = 0.0

        def now(self):
            return self.stamp

        def wait(self, delta):
            self.stamp += delta

    clock = Clock()
    native = [
        {"left": [0, 0, 0, 0, 0, 0, 0, 55], "right": [0, 0, 0, 0, 0, 0, 0, 55]},
        {"left": [0.1, 0, 0, 0, 0, 0, 0, 55.2], "right": [0.2, 0, 0, 0, 0, 0, 0, 54.9]},
        {"left": [0.2, 0, 0, 0, 0, 0, 0, 55.4], "right": [0.3, 0, 0, 0, 0, 0, 0, 54.8]},
    ]
    profile = {
        "max_start_arm_error_deg": 1,
        "max_start_gripper_error_percent": 2,
        "max_tracking_arm_error_deg": 1,
        "max_tracking_gripper_error_percent": 2,
        "max_bus_skew_s": 0.01,
        "max_transaction_s": 0.02,
        "sides": {
            s: {
                "torque_limit_raw": 120,
                "max_load_raw": 70,
                "max_current_raw": 50,
                "closing_increases_percent": s == "left",
                "safe_percent": [10, 90],
            }
            for s in replay.SIDES
        },
    }

    def stream(robot, active=replay.SIDES, transition=lambda a, b: None, cancelled=None):
        return replay.stream(
            robot,
            native,
            np.arange(3) / 30,
            profile,
            active,
            arm_speed=8,
            grip_speed=10,
            speed_factor=1,
            control_hz=30,
            check_transition=transition,
            clock=clock.now,
            wait=clock.wait,
            cancelled=cancelled,
        )

    return clock, stream


def test_both_bus_actions_include_grippers_at_next_frame_time(schedule):
    clock, playback = schedule
    left, right = (MockMotorBus(side, clock.now) for side in replay.SIDES)
    checked = []
    result = playback(
        SimpleNamespace(left_bus=left, right_bus=right), transition=lambda a, b: checked.append(a)
    )
    assert result["status"] == "completed" and len(checked) == 1
    assert result["last_action_source_time_s"] == pytest.approx(2 / 30)
    assert [row["source_time_s"] for row in result["commands"]] == [None, 1 / 30, 2 / 30]
    for bus, closing in ((left, 55.4), (right, 54.8)):
        start, action_0, action_1 = bus.writes
        assert tuple(action_0[1]) == replay.MOTORS
        assert action_0[0] - start[0] == pytest.approx(1 / 30)
        assert action_1[0] - start[0] == pytest.approx(2 / 30)
        assert action_1[1]["gripper"] == pytest.approx(closing)
        assert bus.torque_limit == 120
        assert not bus.is_connected and not bus.cut_gripper
    assert [row[0] for row in left.writes] == [row[0] for row in right.writes]


@pytest.mark.parametrize("fault", ["current", "communication"])
def test_aborts_on_gripper_current_or_missing_command_echo(schedule, fault):
    clock, playback = schedule
    left = MockMotorBus("left", clock.now, overcurrent=fault == "current", dropped=fault == "communication")
    right = MockMotorBus("right", clock.now)
    result = playback(SimpleNamespace(left_bus=left, right_bus=right))
    assert result["status"] == "aborted"
    assert left.cut_gripper and right.cut_gripper
    assert not left.is_connected and not right.is_connected
    assert all("gripper" not in bus.writes[-1][1] for bus in (left, right))


def test_operator_stop_quiets_mock_motors_in_the_middle_of_playback(schedule):
    clock, playback = schedule
    left, right = (MockMotorBus(side, clock.now) for side in replay.SIDES)
    result = playback(SimpleNamespace(left_bus=left, right_bus=right), cancelled=lambda: clock.now() >= 0.05)
    assert result["status"] == "aborted"
    assert result["reason"] == "Replay stopped by operator"
    assert result["commands_sent"] == 1
    assert left.cut_gripper and right.cut_gripper
    assert not left.is_connected and not right.is_connected
    assert all("gripper" not in bus.writes[-1][1] for bus in (left, right))


def test_single_arm_preserves_parked_bus_and_rejects_wrong_initial_pose(schedule):
    clock, playback = schedule
    left, right = (MockMotorBus(side, clock.now) for side in replay.SIDES)
    right.position["joint1"] = 1
    result = playback(SimpleNamespace(left_bus=left, right_bus=right), ("left",))
    assert result["status"] == "aborted"
    assert not left.writes and not right.writes
    right.position["joint1"] = 0
    result = playback(SimpleNamespace(left_bus=left, right_bus=right), ("left",))
    assert result["status"] == "completed"
    assert left.writes and not right.writes and not right.cut_gripper


def test_native_collision_checks_include_nonlinear_gripper_knots(monkeypatch):
    calls = []
    monkeypatch.setattr(replay, "swept_contact", lambda sim, a, b: calls.append((a, b)))
    document = {"sides": {s: {"sign": [1] * 7, "offset_deg": [0] * 7} for s in replay.SIDES}}
    profile = {
        "sides": {s: {"cad_deg_to_follower_percent": [[-40, 10], [-30, 60], [0, 90]]} for s in replay.SIDES}
    }
    a = {s: [0] * 7 + [10] for s in replay.SIDES}
    b = {s: [8] * 7 + [90] for s in replay.SIDES}
    assert replay._native_sweep(None, document, profile, a, b) is None
    assert len(calls) == 2
    assert calls[0][1]["left"] == pytest.approx([5] * 7 + [-30])


def test_table_preflight_requires_physical_holdout_and_rescales_acceleration(tmp_path, monkeypatch):
    physical = tmp_path / "rigidity.json"
    mapping, limits = tmp_path / "mapping.yml", tmp_path / "limits.yml"
    mapping.write_text("{}")
    limits.write_text("{}")
    calibration = {"method": "with_camera_table", "calibration_id": "test"}
    plan = {"fps": 30, "active_sides": ["left"], "obstacles": []}
    replay.bundle.write_new_json(
        physical,
        {
            "calibration_id": "test",
            "evidence": "real",
            "passes": True,
            "conditions": {
                name: {"side": "left", "passes": True, "independent_robot_point_error_m": {"samples": 3}}
                for name in ("stable", "remount")
            },
        },
    )
    rows = [{s: [angle] * 7 + [0.0] for s in replay.SIDES} for angle in (0.0, 0.2, 0.4)]
    monkeypatch.setattr(replay, "dataset_trajectory", lambda *args: (np.arange(3) / 30, rows, {}))
    monkeypatch.setattr(
        replay,
        "safety_profile",
        lambda path: {
            "max_arm_acceleration_deg_s2": 60,
            "physical_measurement_basis": "test threshold",
        },
    )
    monkeypatch.setattr(
        replay.pipeline,
        "preflight",
        lambda *args, **kwargs: {
            "native_commands": rows,
            "issues": [],
            "status": "offline_checks_passed",
        },
    )
    monkeypatch.setattr(replay, "load_mapping", lambda path: {"document": {}})
    monkeypatch.setattr(
        replay, "FullMujocoSimulation", lambda *args, **kwargs: SimpleNamespace(close=lambda: None)
    )
    monkeypatch.setattr(replay, "_native_sweep", lambda *args: None)
    config = {"robot": {}}

    def check(**kwargs):
        return replay.prepare(
            config,
            plan,
            calibration,
            "dataset",
            mapping,
            "robot",
            None,
            limits,
            speed_deg_s=10.0,
            gripper_speed_s=10.0,
            **kwargs,
        )

    with pytest.raises(ValueError, match="rigidity-report"):
        check()
    fast = check(rigidity_report=physical)
    assert fast["status"] == "failed" and fast["max_native_arm_acceleration_deg_s2"]["left"] == pytest.approx(
        180
    )
    slow = check(rigidity_report=physical, speed_factor=0.5)
    assert slow["status"] == "offline_checks_passed"
    assert slow["max_native_arm_acceleration_deg_s2"]["left"] == pytest.approx(45)
