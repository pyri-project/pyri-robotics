"""The robotics subtools of the PyRI MCP server (pyri-mcp), through the pyri.plugins.mcp_tools plugin type"""

import general_robotics_toolbox as rox
import numpy as np

from pyri.plugins.mcp_tools import McpTool, McpToolContext, PyriMcpToolsPluginFactory


def _names(node, robot, enum_name, value):
    consts = node.GetConstants("com.robotraconteur.robotics.robot", robot)[enum_name]
    for k, v in consts.items():
        if v == value:
            return k
    return str(value)


def get_robot_state(ctx: McpToolContext, robot: str = "robot") -> dict:
    """The state of a robot: its joint positions (in radians and degrees), the joint limits, the end pose in the
    robot's own frame (the flange, from the joint positions), its command mode (such as halt, jog or trajectory), its
    operational and controller states, and its state flags (such as ready, enabled, error, estop).

    robot is the robot's device nickname (list_devices lists the devices). Moving it needs plugin_action."""
    from RobotRaconteurCompanion.Util.RobotUtil import RobotUtil

    node = ctx.node
    client = ctx.device(robot)
    state, _ = client.robot_state.PeekInValue()
    q = np.asarray(state.joint_position, dtype=np.float64)
    info = client.robot_info
    rox_robot = RobotUtil(client_obj=client).robot_info_to_rox_robot(info, 0)

    flags_value = int(state.robot_state_flags)
    flag_consts = node.GetConstants("com.robotraconteur.robotics.robot", client)["RobotStateFlags"]
    flags = sorted(k for k, v in flag_consts.items() if v and flags_value & v == v)

    T = rox.fwdkin(rox_robot, q)
    return {
        "robot": robot,
        "joint_names": list(rox_robot.joint_names or []),
        "joint_position_rad": q,
        "joint_position_deg": np.rad2deg(q),
        "joint_lower_limit_deg": np.rad2deg(np.asarray(rox_robot.joint_lower_limit, dtype=np.float64)),
        "joint_upper_limit_deg": np.rad2deg(np.asarray(rox_robot.joint_upper_limit, dtype=np.float64)),
        "end_pose": {
            "position_m": T.p,
            "orientation_quaternion_wxyz": rox.R2q(T.R),
            "orientation_rpy_deg": np.rad2deg(rox.R2rpy(T.R)),
        },
        "command_mode": _names(node, client, "RobotCommandMode", state.command_mode),
        "operational_mode": _names(node, client, "RobotOperationalMode", state.operational_mode),
        "controller_state": _names(node, client, "RobotControllerState", state.controller_state),
        "state_flags": flags,
        "trajectory_running": bool(state.trajectory_running),
    }


class RoboticsMcpToolsPluginFactory(PyriMcpToolsPluginFactory):
    def get_plugin_name(self):
        return "pyri-robotics"

    def get_tool_prefix(self):
        return "robotics"

    def get_tools(self):
        return [McpTool("get_robot_state", get_robot_state, "read", "client")]


def get_mcp_tools_factory():
    return RoboticsMcpToolsPluginFactory()
