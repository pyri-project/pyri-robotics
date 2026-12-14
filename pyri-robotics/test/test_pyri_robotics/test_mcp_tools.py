"""The robotics MCP subtools: their kinds, schemas and the physical-action marks"""

from pyri.robotics.mcp_tools import get_mcp_tools_factory
from pyri.robotics import sandbox_functions
from pyri.sandbox_context import (
    PhysicalActionNotAllowedError,
    PyriSandboxActionRunner,
    PyriSandboxContextScope,
    is_physical_action,
)
from pyri.util import mcp_schema

import numpy as np
import pytest


def test_subtools():
    f = get_mcp_tools_factory()
    assert f.get_tool_prefix() == "robotics"
    tools = {f"robotics.{t.name}": t for t in f.get_tools()}
    assert {n: (t.kind, t.runs_in) for n, t in tools.items()} == {
        "robotics.get_robot_state": ("read", "client"),
        "robotics.move_joints": ("run", "sandbox"),
        "robotics.move_linear": ("run", "sandbox"),
        "robotics.gripper": ("run", "sandbox"),
        "robotics.jog_to_joints": ("run", "client"),
        "robotics.jog_joint": ("run", "client"),
        "robotics.stop_jog": ("stop", "client"),
    }
    for t in tools.values():
        if t.runs_in == "client":
            mcp_schema.function_parameters(t.function, skip_first=True)
        else:
            mcp_schema.check_function(t.function)
        schema = mcp_schema.function_schema(t.function, skip_first=t.runs_in == "client")
        assert schema["additionalProperties"] is False
    s = mcp_schema.function_schema(tools["robotics.move_linear"].function)
    assert s["required"] == ["position_m", "orientation_rpy_deg"]
    assert s["properties"]["frame"]["enum"] == ["robot", "world"]


def test_physical_marks():
    functions = sandbox_functions._get_sandbox_functions()
    physical = sorted(n for n, f in functions.items() if is_physical_action(f))
    assert physical == [
        "robot_move_joint_trajectory",
        "robot_movej",
        "robot_movel",
        "robot_planar_grab",
        "robot_planar_place",
        "robot_tool_gripper",
    ]
    # A run that doesn't allow physical actions refuses them before using a device
    with PyriSandboxContextScope(None, None, print, PyriSandboxActionRunner(allow_physical_actions=False)):
        with pytest.raises(PhysicalActionNotAllowedError):
            sandbox_functions.robot_movej([0] * 6, 10, True)


class _Wire:
    def __init__(self, value):
        self.value = value

    def PeekInValue(self):
        return self.value, None


class _State:
    def __init__(self, q, mode):
        self.joint_position = np.array(q, dtype=np.float64)
        self.command_mode = mode


class _Node:
    def GetConstants(self, service, obj):
        return {"RobotCommandMode": {"halt": 0, "jog": 1, "trajectory": 3}}


class _Jog:
    def __init__(self, robot):
        self.robot = robot
        self.calls = []
        # The robot doesn't move (stopped elsewhere)
        self.hold = False

    def setf_jog_mode(self):
        self.calls.append("jog_mode")
        self.robot.robot_state.value.command_mode = 1

    def jog_joints_with_limits(self, q, max_velocity, wait):
        self.calls.append(("to", np.rad2deg(q).round(3).tolist(), np.round(max_velocity, 3).tolist(), wait))
        if not self.hold:
            self.robot.robot_state.value.joint_position = np.array(q)

    def stop_joints(self):
        self.calls.append("stop")


class _Robot:
    def __init__(self):
        self.robot_state = _Wire(_State(np.deg2rad([10, 20, 30]), 0))


class _JogService:
    def __init__(self, jog):
        self.jog = jog

    def get_jog(self, name):
        return self.jog


class _Ctx:
    def __init__(self, max_jog_speed=25):
        self.robot = _Robot()
        self.jog = _Jog(self.robot)
        self.node = _Node()
        self.max_jog_speed = max_jog_speed

    def device(self, nickname, timeout=5):
        return {"robot": self.robot, "robotics_jog": _JogService(self.jog)}[nickname]


def test_jog_subtools(monkeypatch):
    from pyri.plugins.mcp_tools import McpBackgroundAction
    from pyri.robotics import mcp_tools

    monkeypatch.setattr(mcp_tools, "_joint_vel_limits", lambda client: np.array([1.0, 2.0, 3.0]))
    monkeypatch.setattr(mcp_tools, "_JOG_STALL_TIME", 0.2)

    ctx = _Ctx()
    a = mcp_tools.jog_to_joints(ctx, [1, 2, 3], 20)
    assert isinstance(a, McpBackgroundAction)
    # Jog mode before the move
    assert ctx.jog.calls == ["jog_mode"]
    result = a.run()
    assert ctx.jog.calls[1] == ("to", [1.0, 2.0, 3.0], [0.2, 0.4, 0.6], False)
    np.testing.assert_allclose(result["joint_position_deg"], [1, 2, 3])
    np.testing.assert_allclose(a.progress()["joint_position_deg"], [1, 2, 3])
    a.stop()
    assert ctx.jog.calls[-1] == "stop"

    ctx = _Ctx()
    mcp_tools.jog_joint(ctx, 2, 5, relative=True).run()
    mcp_tools.jog_joint(ctx, 3, -40).run()
    assert [c[1] for c in ctx.jog.calls if c[0] == "to"] == [[10.0, 25.0, 30.0], [10.0, 25.0, -40.0]]
    with pytest.raises(ValueError, match="Joint 4 doesn't exist"):
        mcp_tools.jog_joint(ctx, 4, 0)

    with pytest.raises(ValueError, match="above this server's limit for jogging, 25%"):
        mcp_tools.jog_to_joints(ctx, [0, 0, 0], 30)
    with pytest.raises(ValueError, match="between 1 and 100"):
        mcp_tools.jog_to_joints(_Ctx(max_jog_speed=100), [0, 0, 0], 0)

    # Stopped here, or stopped elsewhere (the robot stops short of the target)
    import threading

    import RobotRaconteur as RR

    ctx = _Ctx()
    ctx.jog.hold = True
    a = mcp_tools.jog_to_joints(ctx, [0, 0, 0])
    threading.Timer(0.1, a.stop).start()
    with pytest.raises(RR.OperationAbortedException, match="The jog was stopped"):
        a.run()
    assert ctx.jog.calls[-1] == "stop"
    with pytest.raises(RR.OperationAbortedException, match="stopped before the target"):
        mcp_tools.jog_to_joints(ctx, [0, 0, 0]).run()

    # stop_jog: only in jog mode
    ctx = _Ctx()
    r = mcp_tools.stop_jog(ctx)
    assert ctx.jog.calls == [] and r["robot"] == "robot"
    ctx.robot.robot_state.value.command_mode = 1
    mcp_tools.stop_jog(ctx)
    assert ctx.jog.calls == ["stop"]
