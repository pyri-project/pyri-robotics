# Robotics Blocks and Sandbox Functions

"Robotics" section in the Blockly toolbox. Provides blocks and functions to query and command robots. These functions and blocks are provided by the `pyri-robotics` package.

## robot_movej

![](figures/blocks/robot_movej.png)

    robot_movej(joint_position, speed_perc, wait)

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

## robot_movel

![](figures/blocks/robot_movel.png)

    robot_movel(target_pose, speed_perc, frame, wait)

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

## robot_move_joint_trajectory

![](figures/blocks/robot_move_joint_trajectory.png)

    robot_move_joint_trajectory(joint_trajectory, speed_perc, wait)

Execute a previously planned trajectory. This is typically returned
by a planner routine, or other advanced function.

Parameters:

* joint_trajectory (JointTrajectory): The trajectory to execute
* speed_perc (float): The move speed percentage, must be between 1 and 100
* wait (bool): True to block until completion, False to return immediately

## robot_get_end_pose

![](figures/blocks/robot_get_end_pose.png)

    robot_get_end_pose(frame)

Returns the end pose of a robot. This end pose is reported by the
robot driver. It is typically defined as the flange of the robot,
but may be the tool if the driver is configured to report
the tool pose.

Parameters:

* frame (str): The frame to return the pose in. May be `robot` or `world`.

Return (Pose): The robot end pose in the requested frame

## robot_get_joint_position

![](figures/blocks/robot_get_joint_position.png)

    robot_get_joint_position()

Returns the joint position of the active robot, in radians (use `geometry_radians_to_degrees()` to convert
to degrees).

Return (array): The joint position in radians

## robot_fwdkin

    robot_fwdkin(joint_position, frame)

Computes the flange pose of the active robot at a joint position (forward kinematics), without moving the
robot.

Parameters:

* joint_position (array): The joint position in radians
* frame (str): The frame to return the pose in. May be `robot` or `world`.

Return (Pose): The flange pose in the requested frame

## robot_invkin

    robot_invkin(pose, frame)

Computes the joint position that puts the active robot's flange at a pose (inverse kinematics), without moving
the robot. The solution is searched for starting from the robot's current joint position, so it is the
configuration nearest the current one. Use it with `robot_movej()` to move to a pose without a straight line
path. Raises an error if there is no solution within the joint limits.

Parameters:

* pose (Pose): The flange pose
* frame (str): The frame of the pose. May be `robot` or `world`.

Return (array): The joint position in radians

## robot_is_reachable

    robot_is_reachable(pose, frame)

Tests if the active robot's flange can reach a pose, within the joint limits. Uses the same search as
`robot_invkin()`.

Parameters:

* pose (Pose): The flange pose
* frame (str): The frame of the pose. May be `robot` or `world`.

Return (bool): True if the pose can be reached

## robot_get_joint_limits

    robot_get_joint_limits(kind)

Returns joint limits of the active robot

Parameters:

* kind (str): `lower` or `upper` (position, radians), `velocity` (radians/s) or `acceleration` (radians/s^2)

Return (array): The limit of each joint

## robot_joint_position_in_limits

    robot_joint_position_in_limits(joint_position)

Tests if a joint position is within the active robot's joint position limits

Parameters:

* joint_position (array): The joint position in radians

Return (bool): True if every joint is within its limits

## robot_jacobian

    robot_jacobian(joint_position, frame)

Computes the Jacobian of the active robot at a joint position: the matrix that maps joint velocities to the
flange's angular and linear velocity. The first 3 rows are the angular velocity (radians/s) and the last 3 the
linear velocity of the flange origin (m/s).

Parameters:

* joint_position (array): The joint position in radians
* frame (str): The frame the velocities are expressed in. May be `robot`, `world` or `flange`.

Return (matrix): The 6 x N Jacobian, N the number of joints

## robot_condition_number

    robot_condition_number(joint_position)

Computes the condition number of the active robot's Jacobian at a joint position, in the form used in
robotics: the ratio of its smallest and largest singular values (numpy's `cond` with `p=-2`). It is 1 when the
robot can move equally well in every direction, and goes to 0 at a singularity, where the robot loses the
ability to move in some direction and joint speeds become very large. It does not depend on the frame.

Parameters:

* joint_position (array): The joint position in radians

Return (float): The condition number, from 0 to 1

## robot_get_kinematics

No block: use it in PyRI procedures with the `rox` module.

    robot_get_kinematics()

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

## robot_tool_gripper

![](figures/blocks/robot_tool_gripper.png)

    robot_tool_gripper(state)

Opens or closes the tool.

Parameters:

state (int): 1 to open, 0 to close

## robot_planar_grab

![](figures/blocks/robot_planar_grab.png)

    robot_planar_grab(object_pose, grab_reference_pose, z_offset_before, z_offset_grab, speed_perc, wait)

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

## robot_planar_place

![](figures/blocks/robot_planar_place.png)

    robot_planar_place(target_pose, place_reference_pose, z_offset_before, z_offset_place, speed_perc, wait)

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

## robot_set_active_robot

![](figures/blocks/robot_set_active_robot.png)

    robot_set_active_robot(robot_name)

Set the active robot. All robot functions will act on this robot.
This has not effect on robots that are executing an asynchronous
operation. The default robot device name is `robot`.

Parameters:

* robot_name (str): The robot name

## robot_set_origin_calibration

![](figures/blocks/robot_set_origin_calibration.png)

    robot_set_origin_calibration(calibration_name)

Sets the active robot calibration. Robot calibration is normally a NamedPose or
NamedPoseWithCovariance variable saved in the global variable table. This calibration
can be created using the vision package calibration utilities, or by creating
a new NamedPose in the global variable table manually. The default
calibration name is `robot_origin_calibration`.

Parameters:

* calibration_name (str): The name of the global variable containing the calibration pose

## robot_set_active_tool

![](figures/blocks/robot_set_active_tool.png)

    robot_set_active_tool(tool_name)

Set the active tool. All tool related functions will act on this tool.
This has not effect on tools that are executing an asynchronous
operation. The default tool device name is `tool`.

Parameters:

* tool_name (str): The tool name
