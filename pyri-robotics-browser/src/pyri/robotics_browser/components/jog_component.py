from pyri.webui_browser import dialogs
from typing import List, Dict, Callable, Any
import importlib.resources
import js
import sys
import traceback
from RobotRaconteur.Client import *
from pyri.webui_browser import util, name_items, name_sources
from pyri.webui_browser.util import to_js2
from pyri.webui_browser.pyri_vue import (
    PyriVue,
    VueComponent,
    vue_register_component,
    vue_data,
    vue_method,
    vue_prop,
    vue_computed,
    vue_watch,
)
import asyncio
from pyodide.ffi import jsnull

import numpy as np
from pyri.util.variable_storage import new_variable_definition


def R2rpy(R):
    assert np.linalg.norm(R[0:2, 0]) > np.finfo(float).eps * 10.0, "Singular rpy requested"

    r = np.arctan2(R[2, 1], R[2, 2])
    y = np.arctan2(R[1, 0], R[0, 0])
    p = np.arctan2(-R[2, 0], np.linalg.norm(R[2, 1:3]))

    return (r, p, y)


def q2R(q):

    I = np.identity(3)
    qhat = hat(q[1:4])
    qhat2 = qhat.dot(qhat)
    return I + 2 * q[0] * qhat + 2 * qhat2


def hat(k):
    khat = np.zeros((3, 3))
    khat[0, 1] = -k[2]
    khat[0, 2] = k[1]
    khat[1, 0] = k[2]
    khat[1, 2] = -k[0]
    khat[2, 0] = -k[1]
    khat[2, 1] = k[0]
    return khat


def _find_elements(id_prefix, count):
    """The elements with ids id_prefix0 to id_prefix<count-1>, or [] if they are not all there yet (Vue has not
    rendered them). getElementById returns jsnull, not None, when there is no element."""
    els = []
    for i in range(count):
        el = js.document.getElementById(f"{id_prefix}{i}")
        if el is None or el is jsnull:
            return []
        els.append(el)
    return els


def _elements_current(els, count):
    """Whether els are count elements still in the page (Vue replaces them when it renders the panel again)"""
    return len(els) == count and all(el.isConnected for el in els)


@VueComponent
class PyriJogComponent(PyriVue):
    vue_template = importlib.resources.files(__package__).joinpath("jog_component.html").read_text(encoding="utf-8")

    current_robot = vue_data(None)
    current_tool = vue_data(None)
    current_robot_options = vue_data(lambda: [])
    current_robot_status = vue_data("disconnected")
    current_tool_options = vue_data(lambda: [])
    current_tool_status = vue_data("disconnected")
    current_robot_mode = vue_data("Invalid")
    load_joint_pose_selected = vue_data("")
    load_joint_pose_options = vue_data(lambda: [])
    selected_jog_speed = vue_data(10)
    selected_joystick_enable = vue_data("disable")
    joint_state = vue_data(lambda: [])
    cur_ZYX_angles = vue_data("")
    cur_position = vue_data("jog_panel_obj.cur_position")
    joint_pos = vue_data(lambda: [])
    joint_standby = vue_data(lambda: [])
    joint_jog_standby_visible = vue_data(False)

    def __init__(self):
        super().__init__()
        self.mousedown = False
        self.jog_connected = False

    def core_ready(self):
        super().core_ready()

        self.core.create_task(self.run())

    @vue_watch(vue_watch_property="current_robot_options")
    def watch_current_robot_options(self, new_value, *args):
        if new_value.length > 0:
            if self.current_robot is None:
                self.current_robot = new_value[0].value
        else:
            self.current_robot = None

    def _joint_state(self):

        current_robot = self.current_robot
        if current_robot is None:
            return [], []

        ret = []
        ret2 = []
        joint_info = None
        joint_position = None
        try:
            joint_info = self.core.device_infos[current_robot]["extended_info"][
                "com.robotraconteur.robotics.robot.RobotInfo"
            ].data.joint_info
        except AttributeError:
            pass
        except KeyError:
            pass

        if joint_info is None:
            return [], []

        try:
            e_state = self.core.devices_states.devices_states[current_robot].state
            if e_state is not None:
                for e in e_state:
                    if e.type == "com.robotraconteur.robotics.robot.RobotState":
                        joint_position = e.state_data.data.joint_position
        except AttributeError:
            traceback.print_exc()
        except KeyError:
            traceback.print_exc()

        for i in range(len(joint_info)):
            v = dict()
            v["joint_number"] = i
            if joint_info is not None:
                v["lower"] = f"{np.rad2deg(joint_info[i].joint_limits.lower):.2f}"
                v["upper"] = f"{np.rad2deg(joint_info[i].joint_limits.upper):.2f}"
            else:
                v["lower"] = "N/A"
                v["upper"] = "N/A"

            if joint_position is not None:
                try:
                    ret2.append(f"{np.rad2deg(joint_position[i]):.2f}")
                except KeyError:
                    ret2.append("N/A")
            else:
                ret2.append("N/A")

            ret.append(v)
        return ret, ret2

    def _current_robot_mode(self):
        current_robot = self.current_robot
        if current_robot is None:
            return "Invalid"

        mode = "Invalid"

        try:
            e_state = self.core.devices_states.devices_states[current_robot].state
            if e_state is not None:
                for e in e_state:
                    if e.type == "com.robotraconteur.robotics.robot.RobotState":
                        command_mode = e.state_data.data.command_mode

                        if command_mode < 0:
                            mode = "Error"
                        elif command_mode == 0:
                            mode = "Halt"
                        elif command_mode == 1:
                            mode = "Jog"
                        elif command_mode == 2:
                            mode = "Trajectory"
                        elif command_mode == 3:
                            mode = "Position Command"
                        elif command_mode == 4:
                            mode = "Velocity Command"
                        elif command_mode == 5:
                            mode = "Homing"
                        else:
                            mode = f"Unknown ({command_mode})"
        except AttributeError:
            traceback.print_exc()
        except KeyError:
            traceback.print_exc()

        return mode

    def current_robot_connected(self, vue, *args):
        try:
            current_robot = getattr(vue, "$data").current_robot
            return self.core.devices_states.devices_states[current_robot].connected
        except:
            return False

    def current_robot_error(self, vue, *args):
        try:
            current_robot = getattr(vue, "$data").current_robot
            return self.core.devices_states.devices_states[current_robot].error
        except:
            return True

    def current_robot_ready(self, vue, *args):
        try:
            current_robot = getattr(vue, "$data").current_robot
            return self.core.devices_states.devices_states[current_robot].ready
        except:
            return False

    def current_tool_connected(self, vue, *args):
        try:
            current_tool = getattr(vue, "$data").current_tool
            return self.core.devices_states.devices_states[current_tool].connected
        except:
            return False

    def current_tool_error(self, vue, *args):
        try:
            current_tool = getattr(vue, "$data").current_tool
            return self.core.devices_states.devices_states[current_tool].error
        except:
            return True

    def current_tool_ready(self, vue, *args):
        try:
            current_tool = getattr(vue, "$data").current_tool
            return self.core.devices_states.devices_states[current_tool].ready
        except:
            return False

    async def get_jog(self):

        # TODO: Fix connect_device("robotics_jog")
        if not self.jog_connected:
            self.core.device_manager.connect_device("robotics_jog")
            self.jog_connected = True

        current_robot = self.current_robot
        if current_robot is None:
            return None, None
        try:
            jog_service = await self.core.device_manager.get_device_subscription("robotics_jog").AsyncGetDefaultClient(
                None, timeout=1
            )
            jog = await jog_service.async_get_jog(current_robot, None)
            return jog
        except:
            traceback.print_exc()
            return None

    def _show_error(self, what):
        """Call in an except block: log the error and show it, so a refused jog (a joint limit, the robot not in jog
        mode) isn't silent"""
        traceback.print_exc()
        e = sys.exc_info()[1]
        dialogs.alert(f"{what} failed: {e}")

    def jog_joints(self, q_i, sign):
        # @burakaksoy RR-Client-WebBrowser-Robot.py:380
        self.core.create_task(self.async_jog_joints(q_i, sign))

    async def async_jog_joints(self, q_i, sign):
        try:
            # @burakaksoy RR-Client-WebBrowser-Robot.py:391
            jog = await self.get_jog()
            while self.mousedown:
                # Call Jog Joint Space Service funtion to handle this jogging
                # await plugin_jogJointSpace.async_jog_joints2(q_i, sign, None)
                speed_perc = float(self.selected_jog_speed)
                await jog.async_jog_joints(q_i, sign, speed_perc, None)
                await asyncio.sleep(0.01)

            # await plugin_jogJointSpace.async_stop_joints(None)
        except:
            self._show_error("Jog")

    @vue_method
    def jog_decrement_mousedown(self, joint_index):
        self.jog_joints(joint_index + 1, -1)

    @vue_method
    def jog_increment_mousedown(self, joint_index):
        self.jog_joints(joint_index + 1, +1)

    @vue_method
    async def set_jog_mode(self, evt):
        try:
            jog = await self.get_jog()
            if jog is None:
                return
            await jog.async_setf_jog_mode(None)
        except:
            self._show_error("Set jog mode")

    @vue_method
    async def set_halt_mode(self, evt):
        try:
            jog = await self.get_jog()
            if jog is None:
                return
            await jog.async_setf_halt_mode(None)
        except:
            self._show_error("Set halt mode")

    @vue_method(vue_method_name="mousedown")
    def mousedown_evt(self, evt):
        self.mousedown = True

    @vue_method(vue_method_name="mouseup")
    def mouseup_evt(self, evt):
        self.mousedown = False

    @vue_method(vue_method_name="mouseleave")
    def mouseleave_evt(self, evt):
        self.mousedown = False

    @vue_method
    def jog_cart_decrement_mousedown(self, index):
        # self.jog_joints(joint_index+1,-1)
        if index == 0:
            self.jog_cartesian(np.array(([-1.0, 0.0, 0.0])), np.array(([0.0, 0.0, 0.0])))
            return
        if index == 1:
            self.jog_cartesian(np.array(([0.0, -1.0, 0.0])), np.array(([0.0, 0.0, 0.0])))
            return
        if index == 2:
            self.jog_cartesian(np.array(([0.0, 0.0, -1.0])), np.array(([0.0, 0.0, 0.0])))
            return
        if index == 3:
            self.jog_cartesian(np.array(([0.0, 0.0, 0.0])), np.array(([-1.0, 0.0, 0.0])))
            return
        if index == 4:
            self.jog_cartesian(np.array(([0.0, 0.0, 0.0])), np.array(([0.0, -1.0, 0.0])))
            return
        if index == 5:
            self.jog_cartesian(np.array(([0.0, 0.0, 0.0])), np.array(([0.0, 0.0, -1.0])))
            return

    @vue_method
    def jog_cart_increment_mousedown(self, index):
        # self.jog_joints(joint_index+1,+1)
        if index == 0:
            self.jog_cartesian(np.array(([+1.0, 0.0, 0.0])), np.array(([0.0, 0.0, 0.0])))
            return
        if index == 1:
            self.jog_cartesian(np.array(([0.0, +1.0, 0.0])), np.array(([0.0, 0.0, 0.0])))
            return
        if index == 2:
            self.jog_cartesian(np.array(([0.0, 0.0, +1.0])), np.array(([0.0, 0.0, 0.0])))
            return
        if index == 3:
            self.jog_cartesian(np.array(([0.0, 0.0, 0.0])), np.array(([+1.0, 0.0, 0.0])))
            return
        if index == 4:
            self.jog_cartesian(np.array(([0.0, 0.0, 0.0])), np.array(([0.0, +1.0, 0.0])))
            return
        if index == 5:
            self.jog_cartesian(np.array(([0.0, 0.0, 0.0])), np.array(([0.0, 0.0, +1.0])))
            return

    def jog_cartesian(self, P_axis, R_axis):
        # @burakaksoy RR-Client-WebBrowser-Robot.py:508
        self.core.create_task(self.async_jog_cartesian(P_axis, R_axis))

    async def async_jog_cartesian(self, P_axis, R_axis):
        # @burakaksoy RR-Client-WebBrowser-Robot.py:520
        try:
            jog = await self.get_jog()
            # await jog.async_prepare_jog(None)

            while self.mousedown:
                # Call Jog Cartesian Space Service funtion to handle this jogging
                # await plugin_jogCartesianSpace.async_jog_cartesian(P_axis, R_axis, None)
                spatial_velocity_dtype = RRN.GetNamedArrayDType("com.robotraconteur.geometry.SpatialVelocity", jog)
                vel = RRN.ArrayToNamedArray(np.concatenate((R_axis, P_axis)), spatial_velocity_dtype)
                speed_perc = float(self.selected_jog_speed)
                await jog.async_jog_cartesian(vel, speed_perc, "robot", None)
                await asyncio.sleep(0.01)

            # await plugin_jogCartesianSpace.async_stop_joints(None)
        except:
            self._show_error("Jog")

    def _cur_ZYX_angles(self):
        current_robot = self.current_robot
        if current_robot is None:
            return ""

        current_rpy = ""
        try:
            e_state = self.core.devices_states.devices_states[current_robot].state
            if e_state is not None:
                for e in e_state:
                    if e.type == "com.robotraconteur.robotics.robot.RobotState":
                        current_rpy = np.array2string(
                            np.rad2deg(
                                R2rpy(
                                    q2R(
                                        np.array(
                                            [e.state_data.data.kin_chain_tcp[0][0][x] for x in range(4)],
                                            dtype=np.float64,
                                        )
                                    )
                                )
                            ),
                            formatter={"float_kind": lambda x: "%.2f" % x},
                        )
        except AttributeError:
            # traceback.print_exc()
            pass
        except KeyError:
            # traceback.print_exc()
            pass

        return current_rpy

    def _cur_position(self):

        current_robot = self.current_robot
        if current_robot is None:
            return ""

        current_position = ""
        try:
            e_state = self.core.devices_states.devices_states[current_robot].state
            if e_state is not None:
                for e in e_state:
                    if e.type == "com.robotraconteur.robotics.robot.RobotState":
                        current_position = np.array2string(
                            np.array([e.state_data.data.kin_chain_tcp[0][1][x] for x in range(3)], dtype=np.float64),
                            formatter={"float_kind": lambda x: "%.2f" % x},
                        )
        except AttributeError:
            # traceback.print_exc()
            pass
        except KeyError:
            # traceback.print_exc()
            pass

        return current_position

    @vue_method
    async def move_to_standby(self, evt):
        try:
            target_angles = self.get_target_joint_angles()
            if target_angles is None:
                return
            jog = await self.get_jog()
            speed_perc = float(self.selected_jog_speed)
            await jog.async_jog_joints_to_angles(target_angles, speed_perc, None)
        except:
            self._show_error("Move to standby")

    def get_target_joint_angles(self):
        try:
            current_robot = self.current_robot
            joint_info = self.core.device_infos[current_robot]["extended_info"][
                "com.robotraconteur.robotics.robot.RobotInfo"
            ].data.joint_info
        except:
            traceback.print_exc()
            dialogs.alert("Robot not selected!")
            return None

        n_joints = len(joint_info)
        target_angles = [0.0] * n_joints
        try:
            target_angles1 = self.joint_standby
            for i in range(len(target_angles1)):
                target_angles[i] = target_angles1[i]

            target_angles = np.deg2rad(np.array(target_angles))
        except:
            traceback.print_exc()
            dialogs.alert("Invalid joint angle entries")
            return
        return target_angles

    def set_standby_joint_angles(self, target_angles):
        # TODO: Verify the length and boards of target_angles
        try:
            for i in range(len(target_angles)):
                js.jQuery.find(f"#standby_j{i}_angle_in")[0].value = f"{target_angles[i]:.4f}"
            # self.joint_standby = to_js2(list(target_angles))
        except:
            traceback.print_exc()
            dialogs.alert("Invalid joint angle entries")
            return
        return target_angles

    @vue_method
    def joint_jog_standby_show(self, *args):
        try:
            standby = self.joint_standby
            for i in range(len(standby)):
                js.jQuery.find(f"#standby_j{i}_angle_in")[0].value = f"{standby[i]:.4f}"
        except:
            traceback.print_exc()

    def current_edit_standby(self):
        joint_state = self.joint_state
        current_standby = [0.0] * len(joint_state)
        for i in range(len(joint_state)):
            current_standby[i] = float(js.jQuery.find(f"#standby_j{i}_angle_in")[0].value)
        return current_standby

    @vue_method
    def joint_jog_standby_ok(self, *args):
        try:
            current_standby = self.current_edit_standby()
            self.joint_standby = to_js2(list(current_standby))
        except:
            traceback.print_exc()

    @vue_method
    async def load_joint_pose(self, evt):
        try:
            selected_pose = self.load_joint_pose_selected
            var_storage = self.core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()
            joint_pose = await var_storage.async_getf_variable_value("globals", selected_pose, None)
            # Saved joint poses are in radians; the standby fields are in degrees
            self.set_standby_joint_angles(list(np.rad2deg(joint_pose.data)))

        except:
            traceback.print_exc()
            dialogs.alert(f"Refresh joint pose failed:\n\n{traceback.format_exc()}")

    @vue_method
    def set_standby_current(self, *args):
        current_robot = self.current_robot
        joint_angles = None
        e_state = self.core.devices_states.devices_states[current_robot].state
        if e_state is not None:
            for e in e_state:
                if e.type == "com.robotraconteur.robotics.robot.RobotState":
                    joint_angles = np.rad2deg([j for j in e.state_data.data.joint_position])
        if joint_angles is None:
            dialogs.alert("Could not determine robot pose")
            return
        self.set_standby_joint_angles(joint_angles)

    @vue_method
    async def refresh_joint_pose_options(self, evt):
        try:
            var_storage = self.core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()
            joint_pose_names = await var_storage.async_filter_variables("globals", ".*", ["kind:joint_pose"], None)
            self.load_joint_pose_options = to_js2(joint_pose_names)
        except:
            traceback.print_exc()
            dialogs.alert(f"Refresh joint pose list failed:\n\n{traceback.format_exc()}")

    @vue_method
    async def save_standby(self, evt):
        try:
            existing = await name_sources.global_items(self.core, tags=["kind:joint_pose"])
        except Exception:
            traceback.print_exc()
            existing = []
        name = await dialogs.select_name(
            "Joint pose name (pick an existing pose to replace it)",
            existing,
            new_name_regex=name_items.NAME_REGEX,
            new_name_hint=name_items.NAME_HINT,
        )
        if name is None:
            return
        overwrite = False
        if name in {i["name"] for i in existing}:
            if not await dialogs.confirm(f"Replace joint pose '{name}' with the standby position?"):
                return
            overwrite = True
        joint_angles = None
        try:
            joint_angles = self.current_edit_standby()
        except:
            traceback.print_exc()
        if joint_angles is None or len(joint_angles) == 0:
            dialogs.alert("Joint position standby not set!")
            return
        try:
            var_storage = self.core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()
            var_consts = RRN.GetConstants("tech.pyri.variable_storage", var_storage)
            variable_persistence = var_consts["VariablePersistence"]

            await var_storage.async_add_variable3(
                new_variable_definition(
                    RRN,
                    var_storage,
                    "globals",
                    name,
                    "double[]",
                    RR.VarValue(np.deg2rad(np.array(joint_angles, dtype=np.float64)), "double[]"),
                    ["kind:joint_pose"],
                    persistence=variable_persistence["const"],
                    doc="Saved joint pose",
                ),
                overwrite,
                None,
            )
            await self.refresh_joint_pose_options(None)
        except:
            traceback.print_exc()
            dialogs.alert(f"Save joint pose failed:\n\n{traceback.format_exc()}")

    @vue_method
    async def delete_joint_pose(self, evt):
        try:
            selected_pose = self.load_joint_pose_selected
            var_storage = self.core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()
            await var_storage.async_delete_variable("globals", selected_pose, None)

        except:
            traceback.print_exc()
            dialogs.alert(f"Delete joint pose failed:\n\n{traceback.format_exc()}")

    @vue_watch(vue_watch_property="current_tool_options")
    def watch_current_tool_options(self, new_value, *args):
        if new_value.length > 0:
            if self.current_tool is None:
                self.current_tool = new_value[0].value
        else:
            self.current_tool = None

    async def get_tool(self):

        # TODO: Fix connect_device("jog_joint")
        if not self.jog_connected:
            self.core.device_manager.connect_device("robotics_jog")
            self.jog_connected = True

        current_tool = self.current_tool
        if current_tool is None:
            return None
        try:
            jog_service = await self.core.device_manager.get_device_subscription("robotics_jog").AsyncGetDefaultClient(
                None, timeout=1
            )
        except:
            return None
        return await jog_service.async_get_tool(current_tool, None)

    @vue_method
    async def tool_open(self, *args):
        try:
            tool = await self.get_tool()
            await tool.async_open(None)
        except:
            self._show_error("Tool open")

    @vue_method
    async def tool_close(self, *args):
        try:
            tool = await self.get_tool()
            await tool.async_close(None)
        except:
            self._show_error("Tool close")

    @vue_method
    async def selected_joystick_enable_changed(self, e):
        try:
            if e == "disable":
                jog = await self.get_jog()
                await jog.async_disable_jog_joints_joystick(None)
                return
            if e == "group1":
                group = 0
            elif e == "group2":
                group = 1
            elif e == "cartesian":
                group = 1000
            else:
                assert False, "Invalid joint jog group"

            jog = await self.get_jog()
            while self.selected_joystick_enable == e:
                # Call Jog Joint Space Service funtion to handle this jogging
                # await plugin_jogJointSpace.async_jog_joints2(q_i, sign, None)
                speed_perc = float(self.selected_jog_speed)
                if e != "cartesian":
                    await jog.async_enable_jog_joints_joystick(group, speed_perc, None)
                else:
                    await jog.async_enable_jog_cartesian_joystick(speed_perc, "robot", None)
                await asyncio.sleep(0.01)

            # await plugin_jogJointSpace.async_stop_joints(None)
        except:
            self.selected_joystick_enable = "disable"
            self._show_error("Joystick jog")

    @vue_method
    def current_robot_changed(self, e):
        self.selected_joystick_enable = "disable"
        self.joint_standby = to_js2([])

    @vue_method
    def joint_standby_disp(self, j):
        try:
            p = self.joint_standby[j]
            return f"{p:.2f}"
        except:
            return ""

    async def run(self):

        last_robots = set()
        last_tools = set()
        last_joint_state = []

        joint_pos_els = []
        joint_pos_els2 = []

        while True:
            try:
                devices_states = self.core.devices_states

                new_robots = util.get_devices_with_type(self.core, "com.robotraconteur.robotics.robot.Robot")
                new_tools = util.get_devices_with_type(self.core, "com.robotraconteur.robotics.tool.Tool")
                if set(new_robots) != last_robots:
                    self.current_robot_options = to_js2(util.device_names_to_dropdown_options(new_robots))
                    last_robots = set(new_robots)

                if set(new_tools) != last_tools:
                    self.current_tool_options = to_js2(util.device_names_to_dropdown_options(new_tools))
                    last_tools = set(new_tools)

                if self.current_robot is not None:
                    if self.current_robot not in new_robots:
                        self.current_robot = None

                if self.current_tool is not None:
                    if self.current_tool not in new_tools:
                        self.current_tool = None

                try:
                    self.current_robot_status = util.device_status_name(devices_states, self.current_robot)
                    self.current_robot_mode = self._current_robot_mode()
                except:
                    traceback.print_exc()

                try:
                    self.current_tool_status = util.device_status_name(devices_states, self.current_tool)
                except:
                    traceback.print_exc()

                try:
                    joint_state, joint_pos = self._joint_state()
                    if last_joint_state != joint_state:
                        self.joint_state = to_js2(joint_state)
                        last_joint_state = joint_state
                        joint_pos_els = []

                    if not _elements_current(joint_pos_els, len(joint_pos)):
                        joint_pos_els = _find_elements("joint_pos_", len(joint_pos))

                    if self.joint_jog_standby_visible:
                        if not _elements_current(joint_pos_els2, len(joint_pos)):
                            joint_pos_els2 = _find_elements("standby_joint_pos_", len(joint_pos))
                    else:
                        joint_pos_els2 = []

                    if joint_pos_els is not None:
                        for i in range(len(joint_pos_els)):
                            joint_pos_els[i].textContent = joint_pos[i]
                    if joint_pos_els2 is not None:
                        for i in range(len(joint_pos_els2)):
                            joint_pos_els2[i].textContent = joint_pos[i]

                except:
                    traceback.print_exc()

                try:
                    self.cur_ZYX_angles = self._cur_ZYX_angles()
                    self.cur_position = self._cur_position()
                except:
                    traceback.print_exc()

            except:
                traceback.print_exc()

            # getattr(self.vue,"$forceUpdate")()
            await asyncio.sleep(0.1)


def register_vue_components():
    vue_register_component("pyri-robotics-jog", PyriJogComponent)
