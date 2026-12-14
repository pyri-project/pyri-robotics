# @burakaksoy plugin-jogJointSpace-service.py

import sys
import RobotRaconteur as RR

RRN = RR.RobotRaconteurNode.s
import numpy as np
import argparse
import RobotRaconteurCompanion as RRC
from pyri.device_manager_client import DeviceManagerClient
import importlib.resources as resources
from RobotRaconteurCompanion.Util.InfoFileLoader import InfoFileLoader
from RobotRaconteurCompanion.Util.AttributesUtil import AttributesUtil
from RobotRaconteurCompanion.Util.RobotUtil import RobotUtil
from RobotRaconteurCompanion.Util.GeometryUtil import GeometryUtil

import time
import threading
import traceback
import general_robotics_toolbox as rox
from scipy.optimize import lsq_linear
from ..util import invkin

from pyri.util.service_setup import PyriServiceNodeSetup


def _check_speed(speed_perc):
    """The speed percentage, as a float. Raises InvalidArgumentException if it isn't between 1 and 100."""
    try:
        s = float(speed_perc)
    except (TypeError, ValueError):
        raise RR.InvalidArgumentException(f"The speed percentage must be a number, not {speed_perc!r}")
    if not np.isfinite(s) or s < 1.0 or s > 100.0:
        raise RR.InvalidArgumentException(f"The speed percentage must be between 1 and 100, not {speed_perc!r}")
    return s


class RoboticsJog_impl(object):
    def __init__(self, parent, robot_sub):
        self.robot_sub = robot_sub
        self.parent = parent

        self.robot_rox = None  # Robotics Toolbox robot object
        self.robot_util = RobotUtil()

        res, robot = self.robot_sub.TryGetDefaultClient()
        if res:
            self.assign_robot_details(robot)

        robot_sub.ClientConnected += lambda a, b, robot: self.assign_robot_details(robot)

        self.degree_diff = 10  # in degrees
        self.dt = 0.01  # seconds, amount of time continuosly jog joints

        self.service_path = None
        self.jog_joints_joystick_group = -1
        self.jog_joints_joystick_last_enable_time = 0
        self.jog_joints_joystick_speed_perc = 10

        self.jog_cartesian_joystick_last_enable_time = 0
        self.jog_cartesian_joystick_frame = None
        self.jog_cartesian_joystick_speed_perc = 10

        self._lock = threading.Lock()
        self.joystick_last_command_time = 0

        self.joystick_deadzone = 0.35

    def RRServiceObjectInit(self, ctx, service_path):
        self.service_path = service_path

    @property
    def robot(self):
        res, r = self.robot_sub.TryGetDefaultClient()
        if not res:
            return None
        return r

    def _connected_robot(self):
        """The robot client, with the robot's details loaded. Raises InvalidOperationException if the robot isn't
        connected."""
        robot = self.robot
        if robot is None:
            raise RR.InvalidOperationException("The robot is not connected to the jog service")
        if self.robot_rox is None:
            self.assign_robot_details(robot)
        return robot

    def stop_joints(self):
        robot = self._connected_robot()
        # Jogging sends joint velocities with a timeout (robot.jog_joint) in jog mode: stop with a zero velocity,
        # staying in jog mode so jogging can continue
        robot.jog_joint(np.zeros((self.num_joints,)), 0.2, False)

    def jog_joints(self, q_i, sign, speed_perc):
        robot = self._connected_robot()
        speed_perc = _check_speed(speed_perc)
        if q_i < 1 or q_i > self.num_joints:
            raise RR.InvalidArgumentException(f"Joint {q_i} doesn't exist: the robot has joints 1 to {self.num_joints}")
        joint_vel = np.zeros((self.num_joints,))
        joint_vel[q_i - 1] = np.sign(sign) * self.joint_vel_limits[q_i - 1] * 0.25
        robot.jog_joint(speed_perc * 0.01 * joint_vel, 0.2, False)

    def _check_joint_position(self, joint_position):
        joint_position = np.asarray(joint_position, dtype=np.float64).flatten()
        if len(joint_position) < self.num_joints:
            raise RR.InvalidArgumentException(
                f"The joint position has {len(joint_position)} values, but the robot has {self.num_joints} joints"
            )
        # Extra values are ignored
        joint_position = joint_position[: self.num_joints]
        if not np.all(np.isfinite(joint_position)):
            raise RR.InvalidArgumentException(
                f"The joint position has values that aren't finite numbers: {joint_position.tolist()}"
            )
        for i in range(self.num_joints):
            lower = self.joint_lower_limits[i]
            upper = self.joint_upper_limits[i]
            # A joint whose limits are both 0 (or otherwise empty) has no limits given
            if not lower < upper:
                continue
            if not lower <= joint_position[i] <= upper:
                raise RR.InvalidArgumentException(
                    f"The joint position is outside the limits of joint {i + 1}: {joint_position[i]:.4f} rad "
                    f"({np.rad2deg(joint_position[i]):.1f} deg) is not between {lower:.4f} and {upper:.4f} rad "
                    f"({np.rad2deg(lower):.1f} and {np.rad2deg(upper):.1f} deg)"
                )
        return joint_position

    def jog_joints_with_limits(self, joint_position, max_velocity, wait=True):
        robot = self._connected_robot()
        joint_position = self._check_joint_position(joint_position)
        robot.jog_freespace(joint_position, max_velocity, wait)

    def jog_joints_zeros(self):
        self._connected_robot()
        self.jog_joints_with_limits(np.zeros((self.num_joints,)), self.joint_vel_limits, True)

    def jog_joints_to_angles(self, joint_position, speed_perc):
        # Moves the robot to the joint angles, at the speed percentage of the joint velocity limits
        self._connected_robot()
        speed_perc = _check_speed(speed_perc)
        self.jog_joints_with_limits(joint_position, speed_perc * 0.01 * self.joint_vel_limits, True)

    # For blockly
    def jog_joints_to_angles_relative(self, diff_joint_position, speed_perc):
        self._connected_robot()
        speed_perc = _check_speed(speed_perc)
        cur_q = self.get_current_joint_positions()
        diff_joint_position = np.asarray(diff_joint_position, dtype=np.float64).flatten()
        if len(diff_joint_position) < self.num_joints:
            raise RR.InvalidArgumentException(
                f"The joint position change has {len(diff_joint_position)} values, but the robot has "
                f"{self.num_joints} joints"
            )
        diff_joint_position = diff_joint_position[: self.num_joints]
        self.jog_joints_with_limits(diff_joint_position + cur_q, speed_perc * 0.01 * self.joint_vel_limits, True)

    def jog_joint_to_angle(self, joint, position, speed_perc):
        self._connected_robot()
        speed_perc = _check_speed(speed_perc)
        if joint < 0 or joint >= self.num_joints:
            raise RR.InvalidArgumentException(
                f"Joint index {joint} doesn't exist: the robot has joints 0 to {self.num_joints - 1}"
            )
        cur_q = np.array(self.get_current_joint_positions(), dtype=np.float64)
        cur_q[joint] = position
        self.jog_joints_with_limits(cur_q, speed_perc * 0.01 * self.joint_vel_limits, True)

    def jog_joints_to_angles2(self, joint_position, speed_perc):
        self.jog_joints_to_angles(joint_position, speed_perc)

    def enable_jog_joints_joystick(self, group, speed_perc):
        self._connected_robot()
        if group != 0 and group != 1:
            raise RR.InvalidArgumentException(f"The joystick joint group must be 0 or 1, not {group}")
        if self.num_joints != 6 and self.num_joints != 7:
            raise RR.InvalidOperationException("Joystick jogging is only available for 6 or 7 axis robots")
        speed_perc = _check_speed(speed_perc)
        with self._lock:
            self.jog_joints_joystick_group = group
            self.jog_joints_joystick_speed_perc = float(speed_perc)
            self.jog_joints_joystick_last_enable_time = time.time()
        self.parent.joystick_enabled()

    def disable_jog_joints_joystick(self):
        with self._lock:
            self.jog_joints_joystick_group = -1

    def enable_jog_cartesian_joystick(self, speed_perc, frame):
        if frame != "robot":
            raise RR.InvalidArgumentException(f'Unknown frame "{frame}": only "robot" is supported')
        speed_perc = _check_speed(speed_perc)
        with self._lock:
            self.jog_cartesian_joystick_frame = frame
            self.jog_cartesian_joystick_speed_perc = float(speed_perc)
            self.jog_cartesian_joystick_last_enable_time = time.time()
        self.parent.joystick_enabled()

    def disable_jog_cartesian_joystick(self):
        with self._lock:
            self.jog_cartesian_joystick_frame = None

    def joystick_state_cb(self, joy_state):
        with self._lock:
            group = self.jog_joints_joystick_group
            frame = self.jog_cartesian_joystick_frame
            if group < 0 and frame is None:
                return

            # Rate limit command sends
            now = time.time()

            have_command = False
            if now - self.jog_joints_joystick_last_enable_time > 0.2:
                self.jog_joints_joystick_group = -1
            else:
                have_command = True
            if now - self.jog_cartesian_joystick_last_enable_time > 0.2:
                self.jog_cartesian_joystick_frame = None
            else:
                have_command = True

            if not have_command:
                return

            if now - self.joystick_last_command_time < 0.05:
                return
            self.joystick_last_command_time = now
        try:
            joy_vals = joy_state.axes / 32767.0

            for i in range(len(joy_vals)):
                if joy_vals[i] > 0:
                    if joy_vals[i] < self.joystick_deadzone:
                        joy_vals[i] = 0
                    else:
                        joy_vals[i] = (joy_vals[i] - self.joystick_deadzone) * (1 - self.joystick_deadzone)
                if joy_vals[i] < 0:
                    if -joy_vals[i] < self.joystick_deadzone:
                        joy_vals[i] = 0
                    else:
                        joy_vals[i] = (joy_vals[i] + self.joystick_deadzone) * (1 - self.joystick_deadzone)

            if group >= 0:
                jog_command = np.zeros((self.num_joints,), dtype=np.float64)

                if self.num_joints == 6:
                    if group == 0:
                        jog_command[0:3] = joy_vals[0:3]
                    else:
                        jog_command[3:6] = joy_vals[0:3]
                elif self.num_joints == 7:
                    if group == 0:
                        jog_command[0:4] = joy_vals[0:4]
                    else:
                        jog_command[4:7] = joy_vals[0:3]
                else:
                    return

                jog_command = (
                    0.01 * self.jog_joints_joystick_speed_perc * np.multiply(jog_command, self.joint_vel_limits) * 0.25
                )
                self.robot.jog_joint(jog_command, 0.2, False)
            elif frame is not None:
                if frame == "robot":
                    R_axis = joy_vals[3:6] * np.deg2rad(45)
                    P_axis = joy_vals[0:3] * 0.254

                    R_spacemouse = rox.rot([1, 0, 0], np.pi)
                    R_axis = R_spacemouse @ R_axis
                    P_axis = R_spacemouse @ P_axis

                    # TODO: Rotate frame about X 180 degrees
                    try:
                        qdot = self.update_qdot2(R_axis, P_axis, self.jog_cartesian_joystick_speed_perc)
                    except RR.OperationFailedException:
                        # No solution in this pose: hold still. The joystick sends again in 50 ms.
                        qdot = np.zeros((self.num_joints,))
                    self.robot.jog_joint(qdot, 0.2, False)
        except:
            traceback.print_exc()

    def assign_robot_details(self, robot):

        if robot is not None:
            self.robot_const = RRN.GetConstants("com.robotraconteur.robotics.robot", robot)
            self.halt_mode = self.robot_const["RobotCommandMode"]["halt"]
            self.jog_mode = self.robot_const["RobotCommandMode"]["jog"]

            self.position_mode = self.robot_const["RobotCommandMode"]["position_command"]

            self.robot_info = robot.robot_info
            self.joint_info = self.robot_info.joint_info  # A list of jointInfo

            self.joint_types = []  # A list or array of N numbers containing the joint type. 1 for rotary, 3 for prismatic
            self.joint_lower_limits = []  # list or numpy.array
            self.joint_upper_limits = []  # list or numpy.array
            self.joint_vel_limits = []  # list or numpy.array
            self.joint_acc_limits = []  # list or numpy.array
            self.joint_names = []  # list of string
            self.joint_uuids = []
            for joint in self.joint_info:
                self.joint_types.append(joint.joint_type)
                self.joint_lower_limits.append(joint.joint_limits.lower)
                self.joint_upper_limits.append(joint.joint_limits.upper)
                self.joint_vel_limits.append(joint.joint_limits.velocity)
                self.joint_acc_limits.append(joint.joint_limits.acceleration)
                self.joint_names.append(joint.joint_identifier.name)
                self.joint_uuids.append(joint.joint_identifier.uuid)

            # convert them to numpy arrays
            self.joint_types = np.asarray(self.joint_types)
            self.joint_lower_limits = np.asarray(self.joint_lower_limits)
            self.joint_upper_limits = np.asarray(self.joint_upper_limits)
            self.joint_vel_limits = np.asarray(self.joint_vel_limits)
            self.joint_acc_limits = np.asarray(self.joint_acc_limits)

            self.num_joints = len(self.joint_info)

            self.robot_rox = self.robot_util.robot_info_to_rox_robot(self.robot_info, 0)
        else:
            # Loaded when the robot connects
            pass

    def get_current_joint_positions(self):
        cur_robot_state = self._connected_robot().robot_state.PeekInValue()
        cur_q = cur_robot_state[0].joint_position
        return cur_q  # in radian ndarray

    def setf_halt_mode(self):
        robot = self._connected_robot()
        robot.command_mode = self.halt_mode

    def setf_jog_mode(self):
        robot = self._connected_robot()
        # Already jogging: switching through halt would refuse jog commands sent meanwhile, such as a jog button
        # held down right after Enable Jog. A robot that faults leaves jog mode, so this doesn't skip clearing an error.
        if robot.command_mode == self.jog_mode:
            return
        robot.command_mode = self.halt_mode
        time.sleep(0.1)
        robot.command_mode = self.jog_mode

    ## Cartesian jog mode support

    def jog_cartesian(self, vel, speed_perc, frame):
        robot = self._connected_robot()
        speed_perc = _check_speed(speed_perc)
        if frame != "robot":
            raise RR.InvalidArgumentException(f'Unknown frame "{frame}": only "robot" is supported')
        vel2 = RRN.NamedArrayToArray(vel)[0]
        R_axis = vel2[0:3] * np.deg2rad(45)
        P_axis = vel2[3:6] * 0.254
        # The joint velocities (q_dot) that give the cartesian velocity
        qdot = self.update_qdot2(R_axis, P_axis, speed_perc)
        robot.jog_joint(qdot, 0.2, False)

    def update_qdot2(self, R_axis, P_axis, speed_perc):  # inverse velocity kinematics that uses LSQ Linear solver

        # Get the corresponding joint angles at that time
        d_q = self.get_current_joint_positions()
        q_cur = d_q.reshape((self.num_joints, 1))

        # Update the end effector pose info
        pose = rox.fwdkin(self.robot_rox, q_cur.flatten())
        R_cur = pose.R

        # calculate current Jacobian
        J0T = rox.robotjacobian(self.robot_rox, q_cur.flatten())

        # Transform Jacobian to End effector frame from the base frame
        Tr = np.zeros((6, 6))
        Tr[:3, :3] = R_cur.T
        Tr[3:, 3:] = R_cur.T
        # J0T = Tr @ J0T

        # Normalize R_axis and P_axis
        # R_axis = R_axis/(np.linalg.norm(R_axis))
        # P_axis = P_axis/(np.linalg.norm(P_axis))

        # Create the corresponding velocities
        w = R_axis  # * self.rotate_angle
        v = P_axis  # * self.move_distance

        b = np.concatenate([w, v]) * 0.01 * speed_perc
        np.nan_to_num(b, copy=False, nan=0.0, posinf=None, neginf=None)
        # print(b)
        # print(J0T)

        joint_vel_limits = 0.01 * speed_perc * self.joint_vel_limits
        res = lsq_linear(J0T, b, bounds=(-1.0 * joint_vel_limits, joint_vel_limits))

        if res.success:
            qdot_star = res.x
        else:
            raise RR.OperationFailedException("No joint velocities give that cartesian velocity in this pose")

        # print("self.joint_vel_limits")
        # print(self.joint_vel_limits)

        # q_dot = self.normalize_dq(qdot_star)
        q_dot = qdot_star

        return q_dot

    def jog_joints_to_pose(self, pose, speed_perc):
        # Moves the robot to the pose, at the speed percentage of the joint velocity limits
        robot = self._connected_robot()
        speed_perc = _check_speed(speed_perc)
        robot_state, _ = robot.robot_state.PeekInValue()
        q_current = robot_state.joint_position

        geom_util = GeometryUtil(client_obj=robot)
        T_des = geom_util.pose_to_rox_transform(pose)

        q_des, res = invkin.update_ik_info3(self.robot_rox, T_des, q_current)
        if not res:
            raise RR.OperationFailedException("Inverse kinematics failed: the robot can't reach the pose")

        self.jog_joints_with_limits(q_des, speed_perc * 0.01 * self.joint_vel_limits, True)


class JogTool_impl:
    def __init__(self, tool_sub):
        self.tool_sub = tool_sub

    def RRServiceObjectInit(self, ctx, service_path):
        self.service_path = service_path

    def open(self):
        self.tool_sub.GetDefaultClient().open()

    def close(self):
        self.tool_sub.GetDefaultClient().close()

    def setf_position(self, command):
        self.tool_sub.GetDefaultClient().setf_command(command)


class RoboticsJogService_impl:
    def __init__(self, device_manager, device_info=None, node: RR.RobotRaconteurNode = None):
        if node is None:
            self._node = RR.RobotRaconteurNode.s
        else:
            self._node = node
        self.device_info = device_info

        self._lock = threading.Lock()

        self._jogs = {}
        self._tools = {}

        self.service_path = None
        self.ctx = None

        self._device_manager = device_manager
        self._device_manager.connect_device_type("com.robotraconteur.robotics.robot.Robot")
        self._device_manager.connect_device_type("com.robotraconteur.robotics.tool.Tool")
        self._device_manager.connect_device_type("com.robotraconteur.hid.joystick.Joystick")
        self._device_manager.device_added += self._device_added
        self._device_manager.device_removed += self._device_removed
        self._device_manager.refresh_devices(5)

        self._joystick_sub = None
        self._joystick_wire_sub = None

    def RRServiceObjectInit(self, ctx, service_path):
        self.service_path = service_path
        self.ctx = ctx

    def get_jog(self, robot_name):
        with self._lock:
            jog = RoboticsJog_impl(self, self._device_manager.get_device_subscription(robot_name))
            self._jogs[robot_name] = jog
            return jog, "tech.pyri.robotics.jog.JogRobot"

    def get_tool(self, tool_name):
        with self._lock:
            tool = JogTool_impl(self._device_manager.get_device_subscription(tool_name))
            self._tools[tool_name] = tool
            return tool, "tech.pyri.robotics.jog.JogTool"

    def _device_added(self, nickname):
        pass

    def _device_removed(self, nickname):
        with self._lock:
            if nickname in self._jogs:
                service_path = self._jogs[nickname].service_path
                del self._jogs[nickname]
                try:
                    self.ctx.ReleaseServicePath(service_path)
                except:
                    pass
            if nickname in self._tools:
                service_path = self._tools[nickname].service_path
                del self._tools[nickname]
                try:
                    self.ctx.ReleaseServicePath(service_path)
                except:
                    pass

            if nickname == "joystick":
                if self._joystick_sub is not None:
                    try:
                        self._joystick_sub.Close()
                        self._joystick_wire_sub.Close()
                    except:
                        pass

    def joystick_enabled(self):
        with self._lock:
            if self._joystick_sub is None or self._joystick_wire_sub is None:
                self._joystick_sub = self._device_manager.get_device_subscription("joystick")
                self._joystick_wire_sub = self._joystick_sub.SubscribeWire("joystick_state")
                self._joystick_wire_sub.WireValueChanged += self._joystick_state_cb

    def joystick_disabled(self):
        pass

    def _joystick_state_cb(self, sub, joy_state, ts):
        with self._lock:
            jogs = list(self._jogs.values())

        for j in jogs:
            try:
                j.joystick_state_cb(joy_state)
            except:
                traceback.print_exc()


def main():

    # RR.ServerNodeSetup("NodeName", TCP listen port, optional set of flags as parameters)
    with PyriServiceNodeSetup(
        "tech.pyri.robotics.jog",
        55906,
        extra_service_defs=[(__package__, "tech.pyri.robotics.jog.robdef")],
        default_info=(__package__, "pyri_robotics_jog_service_default_info.yml"),
        display_description="PyRI Jog Joint Service",
        device_manager_autoconnect=False,
        distribution_name="pyri-robotics",
    ) as service_node_setup:
        # create object
        RoboticsJogService_inst = RoboticsJogService_impl(
            service_node_setup.device_manager, device_info=service_node_setup.device_info_struct, node=RRN
        )
        # register service with service name "robotics_jog", type "tech.pyri.robotics.jog.RoboticsJogService", actual object: RoboticsJogService_inst
        service_node_setup.register_service(
            "robotics_jog", "tech.pyri.robotics.jog.RoboticsJogService", RoboticsJogService_inst
        )

        service_node_setup.wait_exit()


if __name__ == "__main__":
    main()
