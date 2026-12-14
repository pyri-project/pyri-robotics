"""The robotics subtools of the PyRI MCP server (pyri-mcp), through the pyri.plugins.mcp_tools plugin type"""

from typing import Annotated, List, Literal

import general_robotics_toolbox as rox
import numpy as np

from pyri.plugins.mcp_tools import McpBackgroundAction, McpTool, McpToolContext, PyriMcpToolsPluginFactory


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


# The sandbox subtools: each runs in the sandbox as a run of its own, through the robotics sandbox functions, so stop
# and stop_all stop the robot

Speed = Annotated[float, "Speed in percent of the robot's maximum, 1 to 100"]
RobotName = Annotated[str, "The robot's device nickname"]


def _joint_position_deg(robot):
    from .sandbox_functions import robot_get_joint_position

    return np.rad2deg(np.asarray(robot_get_joint_position(), dtype=np.float64))


def move_joints(
    joint_position_deg: Annotated[List[float], "The target joint positions in degrees, one per joint"],
    speed: Speed = 25,
    robot: RobotName = "robot",
) -> dict:
    """Move a robot to joint positions (in degrees), in joint space, and wait until it stops. Fails if a position is
    outside the joint limits or the robot isn't ready. Returns the joint positions it reached.

    robotics.get_robot_state gives the current positions and the limits."""
    from .sandbox_functions import robot_movej, robot_set_active_robot

    robot_set_active_robot(robot)
    robot_movej(np.deg2rad(np.asarray(joint_position_deg, dtype=np.float64)), speed, True)
    return {"robot": robot, "joint_position_deg": _joint_position_deg(robot)}


def move_linear(
    position_m: Annotated[List[float], "The target flange position x, y, z in meters"],
    orientation_rpy_deg: Annotated[List[float], "The target flange orientation as roll, pitch, yaw in degrees"],
    frame: Annotated[Literal["robot", "world"], "The frame of the target: the robot's base, or the world"] = "robot",
    speed: Speed = 25,
    robot: RobotName = "robot",
) -> dict:
    """Move a robot's flange in a straight line to a pose, and wait until it stops. The world frame uses the robot's
    origin calibration (the global robot_origin_calibration, or <robot>_origin_calibration). Fails if the path can't
    be followed (outside the reach or the joint limits). Returns the joint positions it reached.

    robotics.get_robot_state gives the current end pose in the robot frame (position_m, orientation_rpy_deg)."""
    from RobotRaconteurCompanion.Util.GeometryUtil import GeometryUtil

    from pyri.sandbox_context import PyriSandboxContext

    from .sandbox_functions import robot_movel, robot_set_active_robot

    p = np.asarray(position_m, dtype=np.float64)
    rpy = np.asarray(orientation_rpy_deg, dtype=np.float64)
    if p.shape != (3,) or rpy.shape != (3,):
        raise ValueError("position_m and orientation_rpy_deg must have 3 values each")
    robot_set_active_robot(robot)
    client = PyriSandboxContext.device_manager.get_device_client(robot, 1)
    pose = GeometryUtil(client_obj=client).rox_transform_to_pose(rox.Transform(rox.rpy2R(np.deg2rad(rpy)), p))
    robot_movel(pose, speed, frame, True)
    return {"robot": robot, "joint_position_deg": _joint_position_deg(robot)}


def gripper(
    open: Annotated[bool, "True to open the gripper, false to close it"],
    tool: Annotated[str, "The tool's device nickname"] = "tool",
) -> dict:
    """Open or close a gripper, and wait until it is done"""
    from .sandbox_functions import robot_set_active_tool, robot_tool_gripper

    robot_set_active_tool(tool)
    robot_tool_gripper(1 if open else 0)
    return {"tool": tool, "open": open}


# Jog to point: client subtools, through the robotics jog service, like the WebUI's jog panel. They move to a target
# only: velocity jogging needs a caller that resends every 0.2 s.

JogSpeed = Annotated[
    float, "Speed in percent of the joint velocity limits, 1 to 100; at most the server's --max-jog-speed (default 25)"
]


def _jog_state(client, robot) -> dict:
    state, _ = client.robot_state.PeekInValue()
    return {"robot": robot, "joint_position_deg": np.rad2deg(np.asarray(state.joint_position, dtype=np.float64))}


def _start_jog(ctx: McpToolContext, robot: str, speed: float):
    """The robot's client and jog object, in jog mode, after checking the speed"""
    speed = float(speed)
    if not 1 <= speed <= 100:
        raise ValueError(f"speed must be between 1 and 100, not {speed:g}")
    if speed > ctx.max_jog_speed:
        raise ValueError(
            f"speed {speed:g}% is above this server's limit for jogging, {ctx.max_jog_speed:g}% (pyri-mcp "
            "--max-jog-speed)"
        )
    client = ctx.device(robot)
    jog = ctx.device("robotics_jog").get_jog(robot)
    modes = ctx.node.GetConstants("com.robotraconteur.robotics.robot", client)["RobotCommandMode"]
    state, _ = client.robot_state.PeekInValue()
    if state.command_mode != modes["jog"]:
        jog.setf_jog_mode()
    return client, jog


# A jog has arrived when every joint is this close to the target (radians)
_JOG_ARRIVED = np.deg2rad(0.1)
# A jog that moves less than this (radians) in _JOG_STALL_TIME seconds, short of the target, was stopped elsewhere
_JOG_STALL = np.deg2rad(0.002)
_JOG_STALL_TIME = 1.0
_JOG_POLL = 0.05


def _joint_vel_limits(client) -> np.ndarray:
    from RobotRaconteurCompanion.Util.RobotUtil import RobotUtil

    rox_robot = RobotUtil(client_obj=client).robot_info_to_rox_robot(client.robot_info, 0)
    return np.asarray(rox_robot.joint_vel_limit, dtype=np.float64)


def _jog_action(client, jog, robot, joint_position_rad, speed) -> McpBackgroundAction:
    """Jog to joint_position_rad in the background. The jog service's jog_joints_to_angles blocks until the robot
    arrives, and a Robot Raconteur request times out after 15 s, so the jog is started without waiting and the robot
    state is followed here: it ends when the robot arrives, is stopped (stop()), or stops short of the target
    (robotics.stop_jog, the WebUI)."""
    import threading
    import time

    import RobotRaconteur as RR

    q = np.asarray(joint_position_rad, dtype=np.float64)
    stopping = threading.Event()

    def position():
        state, _ = client.robot_state.PeekInValue()
        return np.asarray(state.joint_position, dtype=np.float64)

    def run():
        max_velocity = float(speed) * 0.01 * _joint_vel_limits(client)
        jog.jog_joints_with_limits(q, max_velocity, False)
        last = position()
        last_t = time.monotonic()
        while True:
            if stopping.wait(_JOG_POLL):
                raise RR.OperationAbortedException("The jog was stopped")
            now = position()
            if np.all(np.abs(now[: len(q)] - q[: len(now)]) <= _JOG_ARRIVED):
                return _jog_state(client, robot)
            t = time.monotonic()
            if np.any(np.abs(now - last) > _JOG_STALL):
                last, last_t = now, t
            elif t - last_t > _JOG_STALL_TIME:
                raise RR.OperationAbortedException("The jog stopped before the target (stopped elsewhere)")

    def stop():
        stopping.set()
        jog.stop_joints()

    return McpBackgroundAction(run, stop, lambda: _jog_state(client, robot))


def jog_to_joints(
    ctx: McpToolContext,
    joint_position_deg: Annotated[List[float], "The target joint positions in degrees, one per joint"],
    speed: JogSpeed = 10,
    robot: RobotName = "robot",
) -> McpBackgroundAction:
    """Jog a robot to joint positions (in degrees), as the WebUI's jog panel does: the robot goes to jog mode and
    moves there in joint space. Fails if a position is outside the joint limits. Returns the joint positions reached,
    or, if it is still moving after the call's wait, an action id to follow with get_plugin_action. robotics.stop_jog,
    stop_all and cancelling the call stop it. Refused while the sandbox runs a procedure or the main program runs.

    robotics.get_robot_state gives the current positions and the limits."""
    q = np.deg2rad(np.asarray(joint_position_deg, dtype=np.float64))
    client, jog = _start_jog(ctx, robot, speed)
    return _jog_action(client, jog, robot, q, speed)


def jog_joint(
    ctx: McpToolContext,
    joint: Annotated[int, "The joint, from 1"],
    position_deg: Annotated[float, "The joint's target position in degrees, or the change with relative"],
    relative: Annotated[bool, "position_deg is a change from the current position"] = False,
    speed: JogSpeed = 10,
    robot: RobotName = "robot",
) -> McpBackgroundAction:
    """Jog one joint of a robot to a position (in degrees), or by an angle with relative; the other joints stay.
    Otherwise like robotics.jog_to_joints."""
    client, jog = _start_jog(ctx, robot, speed)
    state, _ = client.robot_state.PeekInValue()
    q = np.array(state.joint_position, dtype=np.float64)
    if not 1 <= joint <= len(q):
        raise ValueError(f"Joint {joint} doesn't exist: the robot has joints 1 to {len(q)}")
    target = np.deg2rad(position_deg)
    q[joint - 1] = q[joint - 1] + target if relative else target
    return _jog_action(client, jog, robot, q, speed)


def stop_jog(ctx: McpToolContext, robot: RobotName = "robot") -> dict:
    """Stop a robot's jog (from robotics.jog_to_joints, robotics.jog_joint or the WebUI's jog panel). Returns the
    joint positions where it stopped. Doesn't stop procedures: stop_all does that, and jogs too."""
    client = ctx.device(robot)
    modes = ctx.node.GetConstants("com.robotraconteur.robotics.robot", client)["RobotCommandMode"]
    state, _ = client.robot_state.PeekInValue()
    if state.command_mode == modes["jog"]:
        ctx.device("robotics_jog").get_jog(robot).stop_joints()
    return _jog_state(client, robot)


class RoboticsMcpToolsPluginFactory(PyriMcpToolsPluginFactory):
    def get_plugin_name(self):
        return "pyri-robotics"

    def get_tool_prefix(self):
        return "robotics"

    def get_tools(self):
        return [
            McpTool("get_robot_state", get_robot_state, "read", "client"),
            McpTool("move_joints", move_joints, "run", "sandbox"),
            McpTool("move_linear", move_linear, "run", "sandbox"),
            McpTool("gripper", gripper, "run", "sandbox"),
            McpTool("jog_to_joints", jog_to_joints, "run", "client"),
            McpTool("jog_joint", jog_joint, "run", "client"),
            McpTool("stop_jog", stop_jog, "stop", "client"),
        ]


def get_mcp_tools_factory():
    return RoboticsMcpToolsPluginFactory()
