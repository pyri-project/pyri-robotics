import importlib.util
from pathlib import Path

import numpy as np
import pytest

_path = Path(__file__).parent.parent / "src" / "pyri" / "robotics_browser" / "variable_dialogs" / "joint_pose_values.py"
_spec = importlib.util.spec_from_file_location("joint_pose_values_test", _path)
jpv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(jpv)


def test_format():
    assert jpv.format_joint_pose_degrees(np.deg2rad([0.0, 90.0, -45.5, 12.3456789])) == "0, 90, -45.5, 12.345679"
    assert jpv.format_joint_pose_degrees([]) == ""


def test_parse():
    np.testing.assert_allclose(jpv.parse_joint_pose_degrees("90, -45 180"), np.deg2rad([90, -45, 180]))
    np.testing.assert_allclose(jpv.parse_joint_pose_degrees("[10, 20]"), np.deg2rad([10, 20]))


def test_unchanged_text_keeps_the_original():
    original = np.array([0.123456789012345, -1.0, np.pi / 3])
    text = jpv.format_joint_pose_degrees(original)
    back = jpv.parse_joint_pose_degrees(text, original)
    np.testing.assert_array_equal(back, original)  # Exactly, not rounded to 6 decimals of degrees
    # Spacing changes alone don't count as a change
    np.testing.assert_array_equal(jpv.parse_joint_pose_degrees(text.replace(", ", "  "), original), original)
    # A changed value is parsed
    changed = jpv.parse_joint_pose_degrees("0, 0, 0", original)
    np.testing.assert_array_equal(changed, [0, 0, 0])


@pytest.mark.parametrize("text, message", [("", "one angle"), ("1, a", "isn't a number"), ("1, inf", "finite")])
def test_parse_errors(text, message):
    with pytest.raises(ValueError, match=message):
        jpv.parse_joint_pose_degrees(text)
