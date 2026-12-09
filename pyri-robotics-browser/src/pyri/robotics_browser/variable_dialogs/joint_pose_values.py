"""A joint pose's text in degrees, for its editor. The variable stores radians (double[], kind:joint_pose). Pure
Python: no Pyodide needed, so it is tested in CPython."""

import numpy as np

from pyri.util.simple_values import parse_simple_value

# Shown in degrees to this many decimals: enough for any robot, without the noise of the radians conversion
DECIMALS = 6


def format_joint_pose_degrees(radians) -> str:
    """The joint angles in degrees, separated by commas"""
    deg = np.round(np.rad2deg(np.asarray(radians, dtype=np.float64).reshape(-1)), DECIMALS)
    return ", ".join(f"{d:.{DECIMALS}f}".rstrip("0").rstrip(".") if d != 0 else "0" for d in deg)


def parse_joint_pose_degrees(text, original_radians=None) -> np.ndarray:
    """The joint angles in radians of text in degrees (separated by commas or spaces, or a JSON list). If the text is
    what format_joint_pose_degrees shows for original_radians, the original is returned, so opening and saving a pose
    doesn't round it. Raises ValueError with a message for the user"""
    if original_radians is not None and _same_text(text, format_joint_pose_degrees(original_radians)):
        return np.asarray(original_radians, dtype=np.float64).reshape(-1)
    deg = parse_simple_value("double[]", text)
    if deg.size == 0:
        raise ValueError("Enter one angle for each joint")
    if not np.all(np.isfinite(deg)):
        raise ValueError("The joint angles must be finite numbers")
    return np.deg2rad(deg)


def _same_text(a, b):
    try:
        return np.array_equal(parse_simple_value("double[]", a), parse_simple_value("double[]", b))
    except ValueError:
        return False
