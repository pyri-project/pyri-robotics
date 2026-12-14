"""The motion and jog services check their arguments and raise errors, rather than moving wrongly or failing silently"""

import types

import numpy as np
import pytest
import RobotRaconteur as RR

from pyri.robotics.robotics_motion_service import __main__ as motion
from pyri.robotics.robotics_jog_service import __main__ as jog

LOWER = np.deg2rad([-170.0, -100.0, -100.0, -180.0, -120.0, -360.0])
UPPER = np.deg2rad([170.0, 100.0, 100.0, 180.0, 120.0, 360.0])


def _rox_robot():
    return types.SimpleNamespace(joint_type=[0] * 6, joint_lower_limit=LOWER, joint_upper_limit=UPPER)


@pytest.mark.parametrize("speed", [1, 50, 100, "25"])
def test_check_speed_accepts(speed):
    assert motion._check_speed(speed) == float(speed)
    assert jog._check_speed(speed) == float(speed)


@pytest.mark.parametrize("speed", [0, 0.5, -10, 100.5, 1000, float("nan"), float("inf"), "fast", None])
def test_check_speed_refuses(speed):
    with pytest.raises(RR.InvalidArgumentException, match="speed percentage"):
        motion._check_speed(speed)
    with pytest.raises(RR.InvalidArgumentException, match="speed percentage"):
        jog._check_speed(speed)


def test_check_joint_position():
    q = motion._check_joint_position(_rox_robot(), [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert q.dtype == np.float64 and q.tolist() == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    # At the limit, and a hair past it (a position read from the robot)
    motion._check_joint_position(_rox_robot(), UPPER + 1e-9)

    with pytest.raises(RR.InvalidArgumentException, match="has 5 values, but the robot has 6 joints"):
        motion._check_joint_position(_rox_robot(), [0.0] * 5)
    with pytest.raises(RR.InvalidArgumentException, match="aren't finite"):
        motion._check_joint_position(_rox_robot(), [0.0] * 5 + [float("nan")])
    with pytest.raises(RR.InvalidArgumentException, match=r"outside the limits of joint 2: .*\(110\.0 deg\)"):
        motion._check_joint_position(_rox_robot(), np.deg2rad([0.0, 110.0, 0.0, 0.0, 0.0, 0.0]))
    with pytest.raises(motion.InverseKinematicsError, match="The path is outside"):
        motion._check_joint_position(
            _rox_robot(), np.deg2rad([0.0, 0.0, -101.0, 0.0, 0.0, 0.0]), "The path", motion.InverseKinematicsError
        )


def test_check_joint_position_without_limits():
    """A joint whose limits are both 0 has none given: any position is allowed"""
    rox_robot = _rox_robot()
    rox_robot.joint_lower_limit = np.zeros(6)
    rox_robot.joint_upper_limit = np.zeros(6)
    motion._check_joint_position(rox_robot, [10.0] * 6)


class _FakeDeviceManager:
    def __init__(self, robot):
        self.robot = robot

    def get_device_client(self, nickname, timeout=None):
        return self.robot


def _motion_service(q_current):
    robot = types.SimpleNamespace(
        robot_info="info",
        robot_state=types.SimpleNamespace(
            PeekInValue=lambda: (types.SimpleNamespace(joint_position=np.asarray(q_current, dtype=np.float64)), 0)
        ),
    )
    m = motion.RoboticsMotion_impl.__new__(motion.RoboticsMotion_impl)
    m.device_manager = _FakeDeviceManager(robot)
    m._robot_util = types.SimpleNamespace(robot_info_to_rox_robot=lambda info, i: _rox_robot())
    m._node = None
    return m


def test_movej_refuses_bad_arguments():
    m = _motion_service([0.0] * 6)
    with pytest.raises(RR.InvalidArgumentException, match="speed percentage"):
        m.movej("robot", [0.1] * 6, 0)
    with pytest.raises(RR.InvalidArgumentException, match="outside the limits of joint 1"):
        m.movej("robot", np.deg2rad([175.0, 0, 0, 0, 0, 0]), 50)
    with pytest.raises(RR.InvalidArgumentException, match="has 7 values"):
        m.movej("robot", [0.0] * 7, 50)


def test_movej_already_there():
    m = _motion_service([0.1] * 6)
    gen = m.movej("robot", [0.1] * 6, 50)
    assert isinstance(gen, motion.EmptyGenerator)


def test_movej_planning_failure_raises(monkeypatch):
    """The planner finding no trajectory used to give a generator that ended at once, so the move "succeeded" without
    moving"""
    m = _motion_service([0.0] * 6)
    monkeypatch.setattr(m, "_generate_movej_trajectory2", lambda *args: None)
    with pytest.raises(RR.OperationFailedException, match="Could not plan the motion"):
        m.movej("robot", [0.1] * 6, 50)


def test_move_joint_trajectory_checks_waypoints():
    m = _motion_service([0.0] * 6)
    wp = types.SimpleNamespace(joint_position=np.deg2rad([0.0, 0.0, 0.0, 0.0, 130.0, 0.0]), time_from_start=1.0)
    traj = types.SimpleNamespace(waypoints=[wp])
    with pytest.raises(RR.InvalidArgumentException, match="Waypoint 0 of the joint trajectory is outside"):
        m.move_joint_trajectory("robot", traj, 100)
    with pytest.raises(RR.InvalidArgumentException, match="no waypoints"):
        m.move_joint_trajectory("robot", types.SimpleNamespace(waypoints=[]), 100)
    with pytest.raises(RR.InvalidArgumentException, match="speed percentage"):
        m.move_joint_trajectory("robot", traj, 0)


class _FakeJogRobot:
    def __init__(self):
        self.calls = []
        self.robot_state = types.SimpleNamespace(
            PeekInValue=lambda: (types.SimpleNamespace(joint_position=np.zeros(6)), 0)
        )

    def jog_freespace(self, q, v, wait):
        self.calls.append(("jog_freespace", np.asarray(q).tolist(), wait))

    def jog_joint(self, v, timeout, wait):
        self.calls.append(("jog_joint", np.asarray(v).tolist(), timeout))


def _jog(robot):
    j = jog.RoboticsJog_impl.__new__(jog.RoboticsJog_impl)
    j.robot_sub = types.SimpleNamespace(TryGetDefaultClient=lambda: (robot is not None, robot))
    j.robot_rox = object()
    j.num_joints = 6
    j.joint_lower_limits = LOWER
    j.joint_upper_limits = UPPER
    j.joint_vel_limits = np.ones(6)
    return j


def test_jog_not_connected_raises():
    j = _jog(None)
    for call in (
        lambda: j.jog_joints_to_angles([0.0] * 6, 50),
        lambda: j.jog_joints(1, 1, 50),
        lambda: j.stop_joints(),
        lambda: j.setf_halt_mode(),
        lambda: j.jog_joint_to_angle(0, 0.1, 50),
    ):
        with pytest.raises(RR.InvalidOperationException, match="not connected"):
            call()


def test_jog_to_angles_checks():
    robot = _FakeJogRobot()
    j = _jog(robot)
    with pytest.raises(RR.InvalidArgumentException, match="outside the limits of joint 2"):
        j.jog_joints_to_angles(np.deg2rad([0.0, 120.0, 0.0, 0.0, 0.0, 0.0]), 50)
    with pytest.raises(RR.InvalidArgumentException, match="speed percentage"):
        j.jog_joints_to_angles([0.0] * 6, 0)
    with pytest.raises(RR.InvalidArgumentException, match="has 3 values"):
        j.jog_joints_to_angles([0.0] * 3, 50)
    with pytest.raises(RR.InvalidArgumentException, match="Joint index 6 doesn't exist"):
        j.jog_joint_to_angle(6, 0.1, 50)
    with pytest.raises(RR.InvalidArgumentException, match="Joint 7 doesn't exist"):
        j.jog_joints(7, 1, 50)
    assert robot.calls == []

    j.jog_joints_to_angles([0.1] * 6, 50)
    j.jog_joint_to_angle(2, 0.2, 50)
    assert robot.calls == [
        ("jog_freespace", [0.1] * 6, True),
        ("jog_freespace", [0.0, 0.0, 0.2, 0.0, 0.0, 0.0], True),
    ]


def test_jog_robot_error_is_raised():
    """An error from the robot (not in jog mode, for example) reaches the caller instead of being printed"""
    robot = _FakeJogRobot()

    def refuse(*args):
        raise RR.InvalidOperationException("Robot not in jog mode")

    robot.jog_freespace = refuse
    robot.jog_joint = refuse
    j = _jog(robot)
    with pytest.raises(RR.InvalidOperationException, match="not in jog mode"):
        j.jog_joints_to_angles([0.1] * 6, 50)
    with pytest.raises(RR.InvalidOperationException, match="not in jog mode"):
        j.jog_joints(1, 1, 50)


class _ModeRobot(_FakeJogRobot):
    HALT, JOG = 0, 1

    def __init__(self, mode):
        super().__init__()
        self.modes = [mode]

    @property
    def command_mode(self):
        return self.modes[-1]

    @command_mode.setter
    def command_mode(self, value):
        self.modes.append(value)


def _mode_jog(robot):
    j = _jog(robot)
    j.halt_mode, j.jog_mode = _ModeRobot.HALT, _ModeRobot.JOG
    return j


def test_setf_jog_mode_already_jogging(monkeypatch):
    """Enable Jog on a robot already in jog mode leaves it there, so jog commands sent meanwhile aren't refused"""
    monkeypatch.setattr(jog.time, "sleep", lambda s: None)
    robot = _ModeRobot(_ModeRobot.JOG)
    _mode_jog(robot).setf_jog_mode()
    assert robot.modes == [_ModeRobot.JOG]
    # From another mode, through halt
    robot = _ModeRobot(_ModeRobot.HALT)
    _mode_jog(robot).setf_jog_mode()
    assert robot.modes == [_ModeRobot.HALT, _ModeRobot.HALT, _ModeRobot.JOG]
