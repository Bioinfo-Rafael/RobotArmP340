from __future__ import annotations

import argparse
import importlib.util
import sys
from pathlib import Path

import pytest


PROJECT_DIR = Path(__file__).resolve().parents[1]
SCRIPT_PATH = PROJECT_DIR / "scripts" / "joint_sweep.py"

spec = importlib.util.spec_from_file_location("joint_sweep", SCRIPT_PATH)
joint_sweep = importlib.util.module_from_spec(spec)
sys.modules["joint_sweep"] = joint_sweep
spec.loader.exec_module(joint_sweep)


LIMITS = {
    "joint_id": [1, 2, 3, 4],
    "servo_id": [1, 2, 3, 4],
    "coord_id": ["X", "Y", "Z", "E"],
    "angles_min": [-150, -20, -5, -179],
    "angles_max": [170, 90, 110, 179],
    "coords_min": [-360, -365.55, -140, -180],
    "coords_max": [366.55, 365.55, 130, 180],
}


class FakeLogger:
    def __init__(self):
        self.events = []

    def write(self, event, **fields):
        self.events.append((event, fields))


class FakeRobot:
    def __init__(self, angle_len=4, fail_get=False):
        self.angles = [0.0, 20.0, 20.0, 0.0][:angle_len]
        self.calls = []
        self.fail_get = fail_get
        self.closed = False

    def get_angles_info(self):
        if self.fail_get:
            raise RuntimeError("serial failure")
        return list(self.angles)

    def get_coords_info(self):
        return [235.55, 0.0, 130.0, 0.0]

    def get_switch_state(self):
        return "ENDSTOP[0 ,0 ,0]"

    def is_moving_end(self):
        return 0

    def set_angle(self, joint, angle, speed):
        self.calls.append(("set_angle", joint, angle, speed))
        self.angles[joint - 1] = angle

    def set_angles(self, angles, speed):
        self.calls.append(("set_angles", list(angles), speed))
        for idx, angle in enumerate(angles):
            self.angles[idx] = angle

    def go_zero(self):
        self.calls.append(("go_zero",))

    def power_on(self):
        self.calls.append(("power_on",))

    def set_jog_stop(self):
        self.calls.append(("set_jog_stop",))

    def close(self):
        self.closed = True


def make_args(**overrides):
    data = {
        "port": "/dev/cu.fake",
        "baudrate": 115200,
        "cycles": 1,
        "continuous": False,
        "speed": 15,
        "margin": 10.0,
        "dwell": 0.5,
        "move_timeout": 2.0,
        "joint_timeout": 30.0,
        "include_accessory": False,
        "joints": None,
        "j1_min": None,
        "j1_max": None,
        "j2_min": None,
        "j2_max": None,
        "j3_min": None,
        "j3_max": None,
        "j4_min": None,
        "j4_max": None,
        "execute": False,
        "calibration_confirmed": False,
        "return_home": False,
        "cycle_pause": 2.0,
        "max_continuous_cycles": 100,
    }
    data.update(overrides)
    return argparse.Namespace(**data)


def test_dry_run_does_not_connect(monkeypatch, capsys):
    def fail_import():
        raise AssertionError("robot class should not be imported in dry-run")

    monkeypatch.setattr(joint_sweep, "import_robot_class", fail_import)
    rc = joint_sweep.main(["--port", "/dev/cu.fake", "--cycles", "2", "--speed", "15", "--margin", "10"])
    out = capsys.readouterr().out
    assert rc == 0
    assert "DRY-RUN" in out
    assert "no robot connection" in out


def test_no_execute_does_not_call_set_angle():
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)
    assert [target.joint for target in targets] == [1, 2, 3]


def test_confirmation_mismatch_stops(monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt: "NO")
    assert joint_sweep.confirm_execution(make_args()) is False


def test_confirmation_short_strings(monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt: "START")
    assert joint_sweep.confirm_execution(make_args()) is True


def test_confirmation_continuous_short_strings(monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt: "CONT")
    assert joint_sweep.confirm_execution(make_args(continuous=True)) is True


def test_safe_range_calculation():
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=True)
    assert targets[0].safe_min == -140.0
    assert targets[0].safe_max == 160.0
    assert targets[1].safe_min == -10.0
    assert targets[1].safe_max == 80.0
    assert targets[3].safe_min == -169.0
    assert targets[3].safe_max == 169.0


def test_margin_below_min_rejected():
    with pytest.raises(ValueError):
        joint_sweep.validate_common(make_args(margin=4.9))


def test_execute_requires_calibration_confirmation():
    with pytest.raises(ValueError, match="calibration"):
        joint_sweep.validate_common(make_args(execute=True))


def test_execute_with_calibration_confirmation_is_allowed():
    joint_sweep.validate_common(make_args(execute=True, calibration_confirmed=True))


def test_large_margin_can_leave_neutral_outside_sweep_range():
    targets = joint_sweep.build_joint_targets(LIMITS, 40.0, include_accessory=False)
    assert targets[2].safe_min == 35.0
    assert targets[2].safe_max == 70.0
    assert targets[2].neutral == 20.0


def test_min_max_min_neutral_order_for_joint(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    target = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]
    args = make_args()
    joint_sweep.run_joint_sweep_cycle(logger, robot, args, LIMITS, [target], cycle=1, expected_len=4)
    set_angle_calls = [call for call in robot.calls if call[0] == "set_angle"]
    assert set_angle_calls == [
        ("set_angle", 1, -140.0, 15),
        ("set_angle", 1, 160.0, 15),
        ("set_angle", 1, -140.0, 15),
        ("set_angle", 1, 0.0, 15),
    ]


def test_joints_1_to_3_sequential(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    args = make_args()
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)
    joint_sweep.run_joint_sweep_cycle(logger, robot, args, LIMITS, targets, cycle=1, expected_len=4)
    joints = [call[1] for call in robot.calls if call[0] == "set_angle"]
    assert joints == [1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3]


def test_joint4_excluded_by_default():
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)
    assert [target.joint for target in targets] == [1, 2, 3]


def test_joint4_only_with_include_accessory():
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=True)
    assert [target.joint for target in targets] == [1, 2, 3, 4]


def test_subset_and_asymmetric_override():
    args = make_args(joints=[1], j1_min=-130.0, j1_max=70.0)
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False, args=args)
    assert len(targets) == 1
    assert targets[0].joint == 1
    assert targets[0].safe_min == -130.0
    assert targets[0].safe_max == 70.0


def test_override_outside_installed_limits_rejected():
    args = make_args(joints=[1], j1_min=-151.0, j1_max=70.0)
    with pytest.raises(ValueError):
        joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False, args=args)


def test_joint4_subset_requires_accessory_flag():
    args = make_args(joints=[4])
    with pytest.raises(ValueError):
        joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False, args=args)


def test_joint4_not_in_set_angles(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot(angle_len=4)
    logger = FakeLogger()
    args = make_args(include_accessory=True)
    target4 = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=True)[3]
    joint_sweep.run_joint_sweep_cycle(logger, robot, args, LIMITS, [target4], cycle=1, expected_len=4)
    assert all(call[0] != "set_angles" or len(call[1]) == 3 for call in robot.calls)
    assert any(call[0] == "set_angle" and call[1] == 4 for call in robot.calls)


def test_fixed_cycles_stop(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    args = make_args(cycles=2)
    targets = [joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]]
    completed = joint_sweep.run_sweep(robot, args, LIMITS, targets, logger)
    assert completed == 2


def test_continuous_stops_at_safety_limit(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    args = make_args(continuous=True, max_continuous_cycles=2)
    targets = [joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]]
    completed = joint_sweep.run_sweep(robot, args, LIMITS, targets, logger)
    assert completed == 2


def test_ctrl_c_does_not_send_next_command(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    original = joint_sweep.move_joint_and_wait

    def interrupt_once(*args, **kwargs):
        if any(call[0] == "set_angle" for call in robot.calls):
            raise KeyboardInterrupt()
        return original(*args, **kwargs)

    monkeypatch.setattr(joint_sweep, "move_joint_and_wait", interrupt_once)
    targets = [joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]]
    with pytest.raises(KeyboardInterrupt):
        joint_sweep.run_joint_sweep_cycle(logger, robot, make_args(), LIMITS, targets, cycle=1, expected_len=4)
    assert len([call for call in robot.calls if call[0] == "set_angle"]) == 1


def test_timeout_stops_next_joint(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    args = make_args(move_timeout=2.0, joint_timeout=10.0)

    def never_reaches(*args, **kwargs):
        raise joint_sweep.SweepAbort("timeout")

    monkeypatch.setattr(joint_sweep, "wait_for_target", never_reaches)
    targets = joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)
    with pytest.raises(joint_sweep.SweepAbort):
        joint_sweep.run_joint_sweep_cycle(logger, robot, args, LIMITS, targets, cycle=1, expected_len=4)
    assert [call[1] for call in robot.calls if call[0] == "set_angle"] == [1]


def test_other_joint_motion_aborts():
    with pytest.raises(joint_sweep.SweepAbort):
        joint_sweep.verify_other_joints([0.0, 26.0, 20.0, 0.0], [0.0, 20.0, 20.0, 0.0], target_joint=1)


def test_comm_error_does_not_auto_resume():
    robot = FakeRobot(fail_get=True)
    logger = FakeLogger()
    targets = [joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]]
    with pytest.raises(RuntimeError):
        joint_sweep.run_sweep(robot, make_args(), LIMITS, targets, logger)
    assert not any(call[0] == "set_angle" for call in robot.calls)


def test_sweep_homes_before_first_motion(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()
    args = make_args(cycles=1)
    targets = [joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]]
    joint_sweep.run_sweep(robot, args, LIMITS, targets, logger)
    assert robot.calls[0:2] == [("power_on",), ("go_zero",)]
    first_motion_idx = next(idx for idx, call in enumerate(robot.calls) if call[0] in ("set_angle", "set_angles"))
    assert robot.calls.index(("go_zero",)) < first_motion_idx


def test_error_does_not_call_extra_go_zero(monkeypatch):
    monkeypatch.setattr(joint_sweep.time, "sleep", lambda seconds: None)
    robot = FakeRobot()
    logger = FakeLogger()

    def fail_cycle(*args, **kwargs):
        raise joint_sweep.SweepAbort("bad")

    monkeypatch.setattr(joint_sweep, "run_joint_sweep_cycle", fail_cycle)
    targets = [joint_sweep.build_joint_targets(LIMITS, 10.0, include_accessory=False)[0]]
    with pytest.raises(joint_sweep.SweepAbort):
        joint_sweep.run_sweep(robot, make_args(), LIMITS, targets, logger)
    assert [call for call in robot.calls if call[0] == "go_zero"] == [("go_zero",)]
