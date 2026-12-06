"""The webui_resources.json of pyri-robotics: what pyri-webui-install installs for the browser"""

import importlib.resources
import json

import pytest


def test_webui_resources_json():
    resources = json.loads(importlib.resources.files("pyri.robotics").joinpath("webui_resources.json").read_text())
    assert resources["browser_packages"] == ["pyri-robotics-browser"]
    plugins = pytest.importorskip("pyri.webui_resources.plugins")
    plugins.validate_resources(resources, "pyri-robotics")
