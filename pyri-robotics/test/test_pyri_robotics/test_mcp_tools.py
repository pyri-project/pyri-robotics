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
    }
    for t in tools.values():
        mcp_schema.check_function(t.function, skip_first=t.runs_in == "client")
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
