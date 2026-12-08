"""The variable tags of pyri-robotics (pyri.plugins.variable_tags plugin)"""

from pyri.plugins.variable_tags import PyriVariableTagsPluginFactory, TagDefinitionInfo


class RoboticsVariableTagsPluginFactory(PyriVariableTagsPluginFactory):
    def get_plugin_name(self):
        return "pyri-robotics"

    def get_tag_definitions(self):
        return [TagDefinitionInfo("kind", "joint_pose", "A robot's joint positions, in radians (double[])")]


def get_variable_tags_factory():
    return RoboticsVariableTagsPluginFactory()
