"""The New Variable and edit dialogs of a joint pose (double[] with kind:joint_pose), in degrees
(pyri.plugins.webui_browser_variable_dialog plugin). The variable stores radians. A pose can be typed, or taken from
a robot's current position. These win over the core's Number Array dialogs for a joint pose."""

import traceback
from typing import Dict, List, Tuple, TYPE_CHECKING

import numpy as np
from RobotRaconteur.Client import *

from pyri.util.variable_storage import new_variable_definition
from pyri.webui_browser import dialogs, util
from pyri.webui_browser.plugins.variable_dialog import (
    PyriWebUIBrowserVariableDialogInfo,
    PyriWebUIBrowserVariableDialogPluginFactory,
)
from pyri.webui_browser.variable_dialogs.simple_variable_dialogs import PERSISTENCE_OPTIONS, ask_value

from .joint_pose_values import format_joint_pose_degrees, parse_joint_pose_degrees

if TYPE_CHECKING:
    from pyri.webui_browser import PyriWebUIBrowser

JOINT_POSE_TAG = "kind:joint_pose"

_variable_dialog_infos = {
    ("double[]", (JOINT_POSE_TAG,)): PyriWebUIBrowserVariableDialogInfo(
        "joint_pose", "Joint Pose", "double[]", [JOINT_POSE_TAG], "A robot's joint positions (double[], radians)"
    ),
}

_ENTERED = "entered"


def _robot_positions(core) -> Dict[str, np.ndarray]:
    """The current joint positions (radians) of the active robots whose state is known, by device name"""
    ret = {}
    try:
        robots = util.get_devices_with_type(core, "com.robotraconteur.robotics.robot.Robot")
    except Exception:
        traceback.print_exc()
        return ret
    for name in robots:
        try:
            for e in core.devices_states.devices_states[name].state or []:
                if e.type == "com.robotraconteur.robotics.robot.RobotState":
                    ret[name] = np.array(e.state_data.data.joint_position, dtype=np.float64)
        except (AttributeError, KeyError):
            pass
    return ret


def _pose_fields(core, degrees_text):
    """The source (typed, or a robot's current position) and value fields, and a parse function for ask_value"""
    robots = _robot_positions(core)
    fields = []
    if robots:
        fields.append(
            {
                "name": "source",
                "label": "Joint angles from",
                "type": "select",
                "options": [(_ENTERED, "The angles below")]
                + [(f"robot:{n}", f'The current position of "{n}"') for n in robots],
                "value": _ENTERED,
            }
        )
    fields.append(
        {
            "name": "value",
            "label": "Joint angles (degrees)",
            "type": "textarea",  # Wraps the angles of a robot with many joints
            "rows": 3,
            "value": degrees_text,
            "help": "One angle per joint, separated by commas or spaces",
        }
    )

    def parse(values, original_radians=None):
        source = values.get("source", _ENTERED)
        if source.startswith("robot:"):
            name = source[len("robot:") :]
            # Read again: the robot may have moved since the dialog opened
            pose = _robot_positions(core).get(name)
            if pose is None:
                raise ValueError(f'The current position of "{name}" is not known')
            return pose
        return parse_joint_pose_degrees(values["value"], original_radians)

    return fields, robots, parse


def _db(core):
    return core.device_manager.get_device_subscription("variable_storage").GetDefaultClient()


async def show_new_joint_pose_dialog(new_name: str, variable_tags: List[str], core):
    try:
        fields, robots, parse = _pose_fields(core, "")
        if robots:
            # Start from the first robot's current position
            fields[1]["value"] = format_joint_pose_degrees(next(iter(robots.values())))
        fields += [
            {"name": "doc", "label": "Doc", "value": ""},
            {
                "name": "persistence",
                "label": "Persistence",
                "type": "select",
                "options": PERSISTENCE_OPTIONS,
                "value": "const",  # As the Jogging panel's Save Pose
            },
        ]
        ret = await ask_value(f'New Joint Pose "{new_name}"', fields, parse)
        if ret is None:
            return
        values, radians = ret
        db = _db(core)
        persistence = RRN.GetConstants("tech.pyri.variable_storage", db)["VariablePersistence"]
        tags = list(variable_tags)
        if JOINT_POSE_TAG not in tags:
            tags.append(JOINT_POSE_TAG)
        await db.async_add_variable3(
            new_variable_definition(
                RRN,
                db,
                "globals",
                new_name,
                "double[]",
                RR.VarValue(radians, "double[]"),
                tags,
                persistence=persistence[values["persistence"]],
                reset_value=RR.VarValue(radians, "double[]"),
                doc=values["doc"] or "Joint pose",
            ),
            False,
            None,
        )
    except Exception:
        traceback.print_exc()
        dialogs.alert(f'Creating joint pose "{new_name}" failed:\n\n{traceback.format_exc()}')


async def show_edit_joint_pose_dialog(variable_name: str, core):
    try:
        db = _db(core)
        info = await db.async_getf_variable_info("globals", variable_name, None)
        # A per-configuration variable: edit the value of the configuration the dialog names
        config = info.configuration if info.per_configuration else None
        if config is not None:
            value = await db.async_getf_variable_value_for_configuration("globals", variable_name, config, None)
        else:
            value = await db.async_getf_variable_value("globals", variable_name, None)
        original = np.asarray(value.data, dtype=np.float64).reshape(-1)
        fields, _, parse = _pose_fields(core, format_joint_pose_degrees(original))
        title = f'Edit Joint Pose "{variable_name}"' + (f" (configuration: {config})" if config is not None else "")
        ret = await ask_value(title, fields, lambda values: parse(values, original))
        if ret is None:
            return
        new_value = RR.VarValue(ret[1], "double[]")
        if config is not None:
            await db.async_setf_variable_value_for_configuration("globals", variable_name, config, new_value, None)
        else:
            await db.async_setf_variable_value("globals", variable_name, new_value, None)
    except Exception:
        traceback.print_exc()
        dialogs.alert(f'Editing joint pose "{variable_name}" failed:\n\n{traceback.format_exc()}')


class PyriRoboticsWebUIBrowserVariableDialogPluginFactory(PyriWebUIBrowserVariableDialogPluginFactory):
    def get_plugin_name(self) -> str:
        return "pyri-robotics-browser"

    def get_variable_dialog_infos(self) -> Dict[Tuple[str, Tuple[str]], PyriWebUIBrowserVariableDialogInfo]:
        return _variable_dialog_infos

    def show_variable_new_dialog(
        self, new_name: str, variable_type: str, variable_tags: List[str], core: "PyriWebUIBrowser"
    ) -> None:
        core.create_task(show_new_joint_pose_dialog(new_name, variable_tags, core))

    def show_variable_edit_dialog(
        self, variable_name: str, variable_type: str, variable_tags: List[str], core: "PyriWebUIBrowser"
    ) -> None:
        core.create_task(show_edit_joint_pose_dialog(variable_name, core))


def get_webui_browser_variable_dialog_factory():
    return PyriRoboticsWebUIBrowserVariableDialogPluginFactory()
