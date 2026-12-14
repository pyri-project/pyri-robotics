from RobotRaconteurCompanion.Util.GeometryUtil import GeometryUtil
from RobotRaconteurCompanion.Util.RobotUtil import RobotUtil
from pyri.plugins.sandbox_functions import PyriSandboxFunctionsPluginFactory
from pyri.sandbox_context import PyriSandboxContext, physical_action
import numpy as np
import time
import general_robotics_toolbox as rox
from .util import invkin


def robot_set_active_robot(robot_name):
    """
    Set the active robot. All robot functions will act on this robot.
    This has not effect on robots that are executing an asynchronous
    operation. The default robot device name is `robot`.

    Parameters:

    * robot_name (str): The robot name
    """

    PyriSandboxContext.context_vars["active_robot"] = robot_name


def _get_active_robot_name():
    # TODO: verify robot exists
    if "active_robot" in PyriSandboxContext.context_vars:
        return PyriSandboxContext.context_vars["active_robot"]
    else:
        return "robot"


def robot_set_origin_calibration(calibration_name):
    """
    Sets the active robot calibration. Robot calibration is normally a NamedPose or
    NamedPoseWithCovariance variable saved in the global variable table. This calibration
    can be created using the vision package calibration utilities, or by creating
    a new NamedPose in the global variable table manually. The default
    calibration name is `robot_origin_calibration`.

    Parameters:

    * calibration_name (str): The name of the global variable containing the calibration pose

    """

    # TODO: verify robot and calibration_name exist
    if "robot_origin_calibration" not in PyriSandboxContext.context_vars:
        PyriSandboxContext.context_vars["robot_origin_calibration"] = dict()
    PyriSandboxContext.context_vars["robot_origin_calibration"][_get_active_robot_name()] = calibration_name


def _get_robot_origin_calibration():
    robot_name = _get_active_robot_name()

    if "robot_origin_calibration" not in PyriSandboxContext.context_vars:
        return "robot_origin_calibration"
    if robot_name not in PyriSandboxContext.context_vars["robot_origin_calibration"]:
        return f"{robot_name}_origin_calibration"
    return PyriSandboxContext.context_vars["robot_origin_calibration"][robot_name]


def robot_set_active_tool(tool_name):
    """
    Set the active tool. All tool related functions will act on this tool.
    This has not effect on tools that are executing an asynchronous
    operation. The default tool device name is `tool`.

    Parameters:

    * tool_name (str): The tool name
    """
    PyriSandboxContext.context_vars["active_tool"] = tool_name


def _get_active_tool_name():
    # TODO: verify robot exists
    if "active_tool" in PyriSandboxContext.context_vars:
        return PyriSandboxContext.context_vars["active_tool"]
    else:
        return "tool"


@physical_action
def robot_movej(joint_position, speed_perc, wait):
    """
    Move a robot in joint space with the specified speed percentage. A
    trapezoidal trajectory will be used for the move. If wait is `True`,
    the function will block until the robot has stopped. If it is
    `False`, the function will return immediately. Use
    `time_wait_for_completion()` or `time_wait_for_completion_all()`
    to synchronize completion of the operation.

    Parameters:

    * joint_position (array): The desired joint position in radians (use `geometry_degrees_to_radians()` to
      convert from degrees)
    * speed_perc (float): The move speed percentage, must be between 1 and 100
    * wait (bool): True to block until completion, False to return immediately
    """

    robot_name = _get_active_robot_name()

    device_manager = PyriSandboxContext.device_manager
    motion_service = device_manager.get_device_client("robotics_motion", 1)
    move_gen = motion_service.movej(robot_name, joint_position, float(speed_perc))

    PyriSandboxContext.action_runner.run_action(robot_name, move_gen, wait)


@physical_action
def robot_movel(target_pose, speed_perc, frame, wait):
    """
    Move a robot in a strait line in cartesian space with the specified
    speed percentage. A
    trapezoidal trajectory will be used for the move. If wait is `True`,
    the function will block until the robot has stopped. If it is
    `False`, the function will return immediately. Use
    `time_wait_for_completion()` or `time_wait_for_completion_all()`
    to synchronize completion of the operation.

    Parameters:

    * target_pose (Pose): The desired robot flange pose in the specified frame
    * speed_perc (float): The move speed percentage, must be between 1 and 100
    * frame (str): The frame to use for `target_pose`. Must be `robot` or `world`.
    * wait (bool): True to block until completion, False to return immediately
    """

    while hasattr(target_pose, "pose"):
        target_pose = target_pose.pose

    robot_name = _get_active_robot_name()
    robot_origin_calib = _get_robot_origin_calibration()

    device_manager = PyriSandboxContext.device_manager
    motion_service = device_manager.get_device_client("robotics_motion", 1)
    move_gen = motion_service.movel(robot_name, target_pose, frame, robot_origin_calib, float(speed_perc))

    # TODO: Tool frame

    PyriSandboxContext.action_runner.run_action(robot_name, move_gen, wait)


@physical_action
def robot_move_joint_trajectory(joint_trajectory, speed_perc, wait):
    """
    Execute a previously planned trajectory. This is typically returned
    by a planner routine, or other advanced function.

    Parameters:

    * joint_trajectory (JointTrajectory): The trajectory to execute
    * speed_perc (float): The move speed percentage, must be between 1 and 100
    * wait (bool): True to block until completion, False to return immediately

    """

    robot_name = _get_active_robot_name()

    device_manager = PyriSandboxContext.device_manager
    motion_service = device_manager.get_device_client("robotics_motion", 1)
    move_gen = motion_service.move_joint_trajectory(robot_name, joint_trajectory, float(speed_perc))

    PyriSandboxContext.action_runner.run_action(robot_name, move_gen, wait)


def robot_get_joint_position():
    """
    Returns the joint position of the active robot, in radians (use `geometry_radians_to_degrees()` to convert
    to degrees).

    Return (array): The joint position in radians
    """
    robot_name = _get_active_robot_name()

    device_manager = PyriSandboxContext.device_manager
    robot = device_manager.get_device_client(robot_name, 1)
    robot_state, _ = robot.robot_state.PeekInValue()

    return np.asarray(robot_state.joint_position, dtype=np.float64).tolist()


def _active_robot_client():
    return PyriSandboxContext.device_manager.get_device_client(_get_active_robot_name(), 1)


def _active_robot_kinematics(robot):
    return RobotUtil(client_obj=robot).robot_info_to_rox_robot(robot.robot_info, 0)


def _frame_name(frame, allowed=("robot", "world")):
    frame_name = str(frame).lower()
    if frame_name not in allowed:
        raise ValueError(f'Unknown frame "{frame}": use ' + " or ".join(f'"{a}"' for a in allowed))
    return frame_name


def _robot_origin_transform(robot):
    """The robot's base frame in the world frame, from the robot origin calibration"""
    var_storage = PyriSandboxContext.device_manager.get_device_client("variable_storage")
    robot_origin_pose = var_storage.getf_variable_value("globals", _get_robot_origin_calibration()).data
    return GeometryUtil(client_obj=robot).named_pose_to_rox_transform(robot_origin_pose.pose)


def _joint_position_arg(rox_robot, joint_position):
    q = np.asarray(joint_position, dtype=np.float64).flatten()
    n = len(rox_robot.joint_type)
    if q.shape != (n,):
        raise ValueError(f"Expected a joint position with {n} joints, got {q.size}")
    return q


def _in_limits(rox_robot, q, tol=1e-6):
    lower = rox_robot.joint_lower_limit
    upper = rox_robot.joint_upper_limit
    if lower is not None and np.any(q < np.asarray(lower) - tol):
        return False
    if upper is not None and np.any(q > np.asarray(upper) + tol):
        return False
    return True


def _pose_to_robot_frame(robot, pose, frame):
    while hasattr(pose, "pose"):
        pose = pose.pose
    T = GeometryUtil(client_obj=robot).pose_to_rox_transform(pose)
    if _frame_name(frame) == "world":
        T = _robot_origin_transform(robot).inv() * T
    return T


def _solve_invkin(robot, pose, frame):
    """The joint position for the pose, solved from the current joint position, or None"""
    rox_robot = _active_robot_kinematics(robot)
    T = _pose_to_robot_frame(robot, pose, frame)
    robot_state, _ = robot.robot_state.PeekInValue()
    q_seed = np.array(robot_state.joint_position, dtype=np.float64)
    try:
        q, converged = invkin.update_ik_info3(rox_robot, T, q_seed)
    except AssertionError:
        # rox.fwdkin asserts that the joints are within the limits. The search can leave them while it looks for an
        # unreachable pose.
        return None
    q = np.atleast_1d(np.asarray(q, dtype=np.float64))
    if not converged or not _in_limits(rox_robot, q):
        return None
    return q


def robot_get_kinematics():
    """
    Returns the kinematic model of the active robot, for use with the rox functions in Python procedures. Units are
    meters and radians. The model is in the robot's own frame and ends at the flange, so
    `rox.fwdkin(robot, robot_get_joint_position())` matches `robot_get_end_pose("robot")`.

    For example:

        robot = robot_get_kinematics()
        q = robot_get_joint_position()
        T = rox.fwdkin(robot, q)
        J = rox.robotjacobian(robot, q)
        q2 = rox.iterative_invkin(robot, T, q)[1][0]

    The model also has the joint limits and names: `robot.joint_lower_limit`, `robot.joint_upper_limit`,
    `robot.joint_vel_limit` and `robot.joint_names`.

    Return (rox.Robot): The kinematic model of the active robot
    """
    return _active_robot_kinematics(_active_robot_client())


def robot_get_end_pose(frame):
    """
    Returns the end pose of a robot. This end pose is reported by the
    robot driver. It is typically defined as the flange of the robot,
    but may be the tool if the driver is configured to report
    the tool pose.

    Parameters:

    * frame (str): The frame to return the pose in. May be `robot` or `world`.

    Return (Pose): The robot end pose in the requested frame
    """
    robot = _active_robot_client()
    robot_state, _ = robot.robot_state.PeekInValue()
    return robot_fwdkin(robot_state.joint_position, frame)


def robot_fwdkin(joint_position, frame):
    """
    Computes the flange pose of the active robot at a joint position (forward kinematics), without moving the
    robot.

    Parameters:

    * joint_position (array): The joint position in radians
    * frame (str): The frame to return the pose in. May be `robot` or `world`.

    Return (Pose): The flange pose in the requested frame
    """
    robot = _active_robot_client()
    frame_name = _frame_name(frame)
    rox_robot = _active_robot_kinematics(robot)
    T = rox.fwdkin(rox_robot, _joint_position_arg(rox_robot, joint_position))
    if frame_name == "world":
        T = _robot_origin_transform(robot) * T
    return GeometryUtil(client_obj=robot).rox_transform_to_pose(T)


def robot_invkin(pose, frame):
    """
    Computes the joint position that puts the active robot's flange at a pose (inverse kinematics), without moving
    the robot. The solution is searched for starting from the robot's current joint position, so it is the
    configuration nearest the current one. Use it with `robot_movej()` to move to a pose without a straight line
    path. Raises an error if there is no solution within the joint limits.

    Parameters:

    * pose (Pose): The flange pose
    * frame (str): The frame of the pose. May be `robot` or `world`.

    Return (array): The joint position in radians
    """
    q = _solve_invkin(_active_robot_client(), pose, frame)
    if q is None:
        raise ValueError("Could not solve inverse kinematics: the pose is out of reach or outside the joint limits")
    return q.tolist()


def robot_is_reachable(pose, frame):
    """
    Tests if the active robot's flange can reach a pose, within the joint limits. Uses the same search as
    `robot_invkin()`.

    Parameters:

    * pose (Pose): The flange pose
    * frame (str): The frame of the pose. May be `robot` or `world`.

    Return (bool): True if the pose can be reached
    """
    return _solve_invkin(_active_robot_client(), pose, frame) is not None


def robot_get_joint_limits(kind):
    """
    Returns joint limits of the active robot

    Parameters:

    * kind (str): `lower` or `upper` (position, radians), `velocity` (radians/s) or `acceleration` (radians/s^2)

    Return (array): The limit of each joint
    """
    rox_robot = _active_robot_kinematics(_active_robot_client())
    attrs = {
        "lower": "joint_lower_limit",
        "upper": "joint_upper_limit",
        "velocity": "joint_vel_limit",
        "acceleration": "joint_acc_limit",
    }
    kind_name = str(kind).lower()
    if kind_name not in attrs:
        raise ValueError(f'Unknown limit "{kind}": use "lower", "upper", "velocity" or "acceleration"')
    limit = getattr(rox_robot, attrs[kind_name])
    if limit is None:
        raise ValueError(f"The robot does not report {kind_name} joint limits")
    return np.asarray(limit, dtype=np.float64).tolist()


def robot_joint_position_in_limits(joint_position):
    """
    Tests if a joint position is within the active robot's joint position limits

    Parameters:

    * joint_position (array): The joint position in radians

    Return (bool): True if every joint is within its limits
    """
    rox_robot = _active_robot_kinematics(_active_robot_client())
    return _in_limits(rox_robot, _joint_position_arg(rox_robot, joint_position))


def robot_jacobian(joint_position, frame):
    """
    Computes the Jacobian of the active robot at a joint position: the matrix that maps joint velocities to the
    flange's angular and linear velocity. The first 3 rows are the angular velocity (radians/s) and the last 3 the
    linear velocity of the flange origin (m/s).

    Parameters:

    * joint_position (array): The joint position in radians
    * frame (str): The frame the velocities are expressed in. May be `robot`, `world` or `flange`.

    Return (matrix): The 6 x N Jacobian, N the number of joints
    """
    robot = _active_robot_client()
    frame_name = _frame_name(frame, ("robot", "world", "flange"))
    rox_robot = _active_robot_kinematics(robot)
    q = _joint_position_arg(rox_robot, joint_position)
    J = rox.robotjacobian(rox_robot, q)
    if frame_name == "robot":
        return J
    if frame_name == "world":
        R = _robot_origin_transform(robot).R
    else:
        R = rox.fwdkin(rox_robot, q).R.T
    J2 = np.empty_like(J)
    J2[0:3] = R @ J[0:3]
    J2[3:6] = R @ J[3:6]
    return J2


def robot_condition_number(joint_position):
    """
    Computes the condition number of the active robot's Jacobian at a joint position, in the form used in
    robotics: the ratio of its smallest and largest singular values (numpy's `cond` with `p=-2`). It is 1 when the
    robot can move equally well in every direction, and goes to 0 at a singularity, where the robot loses the
    ability to move in some direction and joint speeds become very large. It does not depend on the frame.

    Parameters:

    * joint_position (array): The joint position in radians

    Return (float): The condition number, from 0 to 1
    """
    rox_robot = _active_robot_kinematics(_active_robot_client())
    J = rox.robotjacobian(rox_robot, _joint_position_arg(rox_robot, joint_position))
    return float(np.linalg.cond(J, -2))


@physical_action
def robot_tool_gripper(state):
    """
    Opens or closes the tool.

    Parameters:

    state (int): 1 to open, 0 to close
    """

    tool_name = _get_active_tool_name()

    device_manager = PyriSandboxContext.device_manager
    jog_service = device_manager.get_device_client("robotics_jog", 1)
    tool = jog_service.get_tool(tool_name)
    call = tool.open if bool(int(state)) else tool.close
    # An action of the tool: not while another action of the tool runs, and its failure is handled as a device
    # action's. A Robot Raconteur call can't be cancelled, so stopping the procedure waits for it to return.
    PyriSandboxContext.action_runner.run_call(tool_name, call, wait=True)


@physical_action
def robot_planar_grab(object_pose, grab_reference_pose, z_offset_before, z_offset_grab, speed_perc, wait):
    """
    Execute a planar grab operation. The planar grab operation is useful to grab an object
    off a flat surface, such as a table. It is assumed that the world origin is configured
    to be on the surface of the table, and that the XY plane is flat on the surface. A
    "reference pose" of joint angles is trained for the grab. This function will translate
    the this reference pose to the specified X, Y, and Yaw position of the object as specified
    in `object_pose` (all other components are ignored).

    This function will move the tool above the object to `z_offset_before`, lower the tool
    to `z_offset_grab`, close the tool, and raise the gripper to `z_offset_grab`. `z_offset_before`
    and `z_offset_grab` are in meters, relative to the reference pose.

    If wait is `True`,
    the function will block until the robot has stopped. If it is
    `False`, the function will return immediately. Use
    `time_wait_for_completion()` or `time_wait_for_completion_all()`
    to synchronize completion of the operation.

    Parameters:

    * object_pose (Pose): The pose of the object to grab. This pose must be flat on the table
    * grab_reference_pose (array): A reference pose joint array, in radians
    * z_offset_before (float): Z offset before grab, in meters, relative to reference pose
    * z_offset_grab (float): Z offset of grab, in meters, relative to reference pose
    * speed_perc (float): The move speed percentage, must be between 1 and 100
    * wait (bool): True to block until completion, False to return immediately
    """

    robot_name = _get_active_robot_name()
    tool_name = _get_active_tool_name()
    calib_name = _get_robot_origin_calibration()

    # TODO: Better detection of named pose
    if hasattr(object_pose, "pose"):
        object_pose = object_pose.pose
        if hasattr(object_pose, "pose"):
            object_pose = object_pose.pose

    # TODO: Handle transform type as well?

    is_pose2d = False
    if "z" not in object_pose[0]["position"].dtype.names:
        is_pose2d = True

    device_manager = PyriSandboxContext.device_manager
    motion_service = device_manager.get_device_client("robotics_motion", 1)
    if is_pose2d:
        gen = motion_service.grab_object_planar(
            robot_name,
            tool_name,
            calib_name,
            grab_reference_pose,
            object_pose,
            z_offset_before,
            z_offset_grab,
            speed_perc,
        )
    else:
        gen = motion_service.grab_object_planar2(
            robot_name,
            tool_name,
            calib_name,
            grab_reference_pose,
            object_pose,
            z_offset_before,
            z_offset_grab,
            speed_perc,
        )
    PyriSandboxContext.action_runner.run_action(robot_name, gen, wait)


@physical_action
def robot_planar_place(target_pose, place_reference_pose, z_offset_before, z_offset_place, speed_perc, wait):
    """
    Execute a planar place operation. The planar place operation is used to place an object
    on a flat surface, such as a table. It is assumed that the world origin is configured
    to be on the surface of the table, and that the XY plane is flat on the surface. A
    "place reference pose" of joint angles is trained for the place. This function will translate
    the this reference pose to the specified X, Y, and Yaw position of the object as specified
    in `target_pose` (all other components are ignored).

    This function will move the tool above the target pose to `z_offset_before`, lower the tool
    to `z_offset_place`, open the tool, and raise the gripper to `z_offset_place`. `z_offset_before`
    and `z_offset_place` are in meters, relative to the reference pose.

    If wait is `True`,
    the function will block until the robot has stopped. If it is
    `False`, the function will return immediately. Use
    `time_wait_for_completion()` or `time_wait_for_completion_all()`
    to synchronize completion of the operation.

    This function is normally used to place on object grabbed using `robot_planar_grab()`.

    Parameters:

    * target_pose (Pose): The pose of the target object position. This pose must be flat on the table
    * place_reference_pose (array): A reference pose joint array, in radians
    * z_offset_before (float): Z offset before place, in meters, relative to reference pose
    * z_offset_place (float): Z offset of place, in meters, relative to reference pose
    * speed_perc (float): The move speed percentage, must be between 1 and 100
    * wait (bool): True to block until completion, False to return immediately
    """

    robot_name = _get_active_robot_name()
    tool_name = _get_active_tool_name()
    calib_name = _get_robot_origin_calibration()

    # TODO: Better detection of named pose
    if hasattr(target_pose, "pose"):
        target_pose = target_pose.pose
        if hasattr(target_pose, "pose"):
            target_pose = target_pose.pose

    # TODO: Handle transform type as well?

    is_pose2d = False
    if "z" not in target_pose[0]["position"].dtype.names:
        is_pose2d = True

    device_manager = PyriSandboxContext.device_manager
    motion_service = device_manager.get_device_client("robotics_motion", 1)
    if is_pose2d:
        gen = motion_service.place_object_planar(
            robot_name,
            tool_name,
            calib_name,
            place_reference_pose,
            target_pose,
            z_offset_before,
            z_offset_place,
            speed_perc,
        )
    else:
        gen = motion_service.place_object_planar2(
            robot_name,
            tool_name,
            calib_name,
            place_reference_pose,
            target_pose,
            z_offset_before,
            z_offset_place,
            speed_perc,
        )
    PyriSandboxContext.action_runner.run_action(robot_name, gen, wait)


def _get_sandbox_functions():
    return {
        "robot_movej": robot_movej,
        "robot_movel": robot_movel,
        "robot_move_joint_trajectory": robot_move_joint_trajectory,
        "robot_tool_gripper": robot_tool_gripper,
        "robot_planar_grab": robot_planar_grab,
        "robot_planar_place": robot_planar_place,
        "robot_get_joint_position": robot_get_joint_position,
        "robot_get_end_pose": robot_get_end_pose,
        "robot_get_kinematics": robot_get_kinematics,
        "robot_fwdkin": robot_fwdkin,
        "robot_invkin": robot_invkin,
        "robot_is_reachable": robot_is_reachable,
        "robot_get_joint_limits": robot_get_joint_limits,
        "robot_joint_position_in_limits": robot_joint_position_in_limits,
        "robot_jacobian": robot_jacobian,
        "robot_condition_number": robot_condition_number,
        "robot_set_active_robot": robot_set_active_robot,
        "robot_set_origin_calibration": robot_set_origin_calibration,
        "robot_set_active_tool": robot_set_active_tool,
    }


class RoboticsSandboxFunctionsPluginFactory(PyriSandboxFunctionsPluginFactory):
    def get_plugin_name(self):
        return "pyri-robotics"

    def get_sandbox_function_names(self):
        return list(_get_sandbox_functions().keys())

    def get_sandbox_functions(self):
        return _get_sandbox_functions()


def get_sandbox_functions_factory():
    return RoboticsSandboxFunctionsPluginFactory()
