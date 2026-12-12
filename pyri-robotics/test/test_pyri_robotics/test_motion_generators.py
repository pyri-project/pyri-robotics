"""The robotics motion service's generators: Abort and Close reach the robot while a Next waits for it"""

import threading
import time
import types

import numpy as np
import pytest
import RobotRaconteur as RR

from pyri.robotics.robotics_motion_service.__main__ import PickPlaceMotionGenerator, TrajectoryMoveGenerator


class _Struct:
    pass


class FakeNode:
    _consts = {
        "tech.pyri.robotics.motion": {
            "RobotMoveOpStateCode": {"unknown": 0, "planning": 1, "move_planned": 2, "moving": 3, "move_complete": 4},
            "RobotMotionPlanarOpStateCode": {
                "unknown": 0,
                "motion_step_planned": 1,
                "motion_step_running": 2,
                "motion_step_complete": 3,
            },
        },
        "com.robotraconteur.robotics.robot": {"RobotCommandMode": {"halt": 0, "trajectory": 5}},
        "com.robotraconteur.action": {"ActionStatusCode": {"running": 2, "complete": 3}},
    }

    def GetStructureType(self, name):
        return _Struct

    def GetConstants(self, name):
        return self._consts[name]


class FakeTrajectoryGen:
    """The robot's execute_trajectory generator. Like the mini sim, Next answers when the trajectory ends, when it is
    aborted or closed, or after a while (here 5 s) with a status."""

    def __init__(self):
        self.event = threading.Event()
        self.err = None
        self.abort_calls = 0
        self.close_calls = 0

    def _wait(self):
        self.event.wait(5)
        if self.err is not None:
            raise self.err
        ret = _Struct()
        ret.current_waypoint = 1
        ret.trajectory_time = 0.5
        return ret

    def Next(self):
        return self._wait()

    def AsyncNext(self, param, handler):
        def run():
            try:
                ret = self._wait()
            except Exception as e:
                handler(None, e)
                return
            handler(ret, None)

        threading.Thread(target=run, daemon=True).start()

    def end(self):
        self.err = RR.StopIterationException("")
        self.event.set()

    def Abort(self):
        self.abort_calls += 1
        self.err = RR.OperationAbortedException("Trajectory execution aborted")
        self.event.set()

    def Close(self):
        self.close_calls += 1
        self.err = RR.OperationAbortedException("Trajectory execution cancelled")
        self.event.set()


class FakeRobot:
    def __init__(self):
        self.command_mode = 5
        self.gens = []
        state = types.SimpleNamespace(joint_position=np.zeros(6))
        self.robot_state = types.SimpleNamespace(PeekInValue=lambda: (state, 0))

    def execute_trajectory(self, traj):
        g = FakeTrajectoryGen()
        self.gens.append(g)
        return g


class FakeTool:
    def open(self):
        pass

    def close(self):
        pass


def _in_thread(fn):
    out = {}

    def run():
        try:
            out["ret"] = fn()
        except Exception as e:
            out["err"] = e

    t = threading.Thread(target=run, daemon=True)
    t.start()
    return t, out


def _moving_trajectory_gen():
    robot = FakeRobot()
    gen = TrajectoryMoveGenerator(robot, None, "traj", FakeNode())
    gen.Next()  # move planned
    gen.Next()  # trajectory started
    assert len(robot.gens) == 1
    return gen, robot.gens[0]


def test_trajectory_abort_during_next():
    gen, traj = _moving_trajectory_gen()
    t, out = _in_thread(gen.Next)
    time.sleep(0.1)
    t0 = time.monotonic()
    gen.Abort()
    assert time.monotonic() - t0 < 0.5, "Abort waited for Next"
    assert traj.abort_calls == 1
    t.join(1)
    assert not t.is_alive()
    assert isinstance(out.get("err"), RR.OperationAbortedException), out
    with pytest.raises(RR.OperationAbortedException):
        gen.Next()


def test_trajectory_close_during_next():
    gen, traj = _moving_trajectory_gen()
    t, out = _in_thread(gen.Next)
    time.sleep(0.1)
    t0 = time.monotonic()
    gen.Close()
    assert time.monotonic() - t0 < 0.5, "Close waited for Next"
    assert traj.close_calls == 1
    t.join(1)
    assert isinstance(out.get("err"), RR.StopIterationException), out


def test_trajectory_normal_end():
    gen, traj = _moving_trajectory_gen()
    traj.event.set()
    ret = gen.Next()
    assert ret.move_state == 3 and ret.current_waypoint == 1
    traj.event.clear()
    traj.end()
    ret = gen.Next()
    assert ret.move_state == 4
    with pytest.raises(RR.StopIterationException):
        gen.Next()


def test_trajectory_robot_error():
    gen, traj = _moving_trajectory_gen()
    traj.err = RR.OperationFailedException("fault")
    traj.event.set()
    with pytest.raises(RR.OperationFailedException):
        gen.Next()


def _moving_pick_place_gen():
    robot = FakeRobot()
    gen = PickPlaceMotionGenerator(robot, None, FakeTool(), "before", "grab", "after", True, FakeNode())
    gen.Next()  # step 0: planned
    gen.Next()  # step 1: trajectory started
    assert len(robot.gens) == 1
    return gen, robot.gens[0]


def test_pick_place_abort_during_next():
    """Abort aborts the robot's trajectory, and the waiting Next raises at once"""
    gen, traj = _moving_pick_place_gen()
    t, out = _in_thread(gen.Next)
    time.sleep(0.1)
    t0 = time.monotonic()
    gen.Abort()
    assert traj.abort_calls == 1
    t.join(1)
    assert not t.is_alive()
    assert time.monotonic() - t0 < 0.5
    assert isinstance(out.get("err"), RR.OperationAbortedException), out


def test_pick_place_close_during_next():
    gen, traj = _moving_pick_place_gen()
    t, out = _in_thread(gen.Next)
    time.sleep(0.1)
    gen.Close()
    assert traj.close_calls == 1
    t.join(1)
    assert not t.is_alive()
    assert isinstance(out.get("err"), RR.StopIterationException), out


def test_pick_place_normal_step():
    gen, traj = _moving_pick_place_gen()
    traj.end()
    ret = gen.Next()
    assert ret.motion_state == 3
