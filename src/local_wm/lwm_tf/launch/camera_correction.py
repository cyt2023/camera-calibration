"""Apply a per-robot camera mount correction to the URDF at launch time.

The camera calibration (`ros2 run lwm_tf camera_calibration`) measures how the
real camera mount differs from the URDF and writes the result to a YAML file on
the robot. tf_tree.launch.py reads that file and composes the
correction onto `camera_link_joint` before the URDF is handed to
robot_state_publisher. The URDF in the repository is never modified.

Correction file format:

    camera_link_joint_correction:
      roll_deg: 0.54     # rotation about camera_link x (forward)
      pitch_deg: 0.47    # rotation about camera_link y (left); + tilts the camera down
      yaw_deg: 0.0       # rotation about camera_link z (up)
      x_m: 0.0
      y_m: 0.0
      z_m: 0.027         # + moves the camera up
"""

import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml

DEFAULT_CORRECTION_FILE = os.path.expanduser("~/.humanoid/camera_correction.yaml")
CORRECTED_JOINT = "camera_link_joint"
_KEYS = ("roll_deg", "pitch_deg", "yaw_deg", "x_m", "y_m", "z_m")
# A real mount error is well inside these; anything larger is a failed calibration or a broken mount
# and must not silently reach the TF tree.
MAX_ROTATION_DEG = 2.0
MAX_TRANSLATION_M = 0.05
# Launch argument values that switch the correction off (camera_correction_file:=none).
DISABLED_VALUES = ("", "none", "off", "false")


def rpy_to_matrix(roll, pitch, yaw):
    """URDF convention: fixed-axis X, then Y, then Z (R = Rz * Ry * Rx)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_to_rpy(rot):
    pitch = math.asin(-max(-1.0, min(1.0, rot[2, 0])))
    roll = math.atan2(rot[2, 1], rot[2, 2])
    yaw = math.atan2(rot[1, 0], rot[0, 0])
    return roll, pitch, yaw


def load_correction(path):
    """Return the correction dict, or None when the file does not exist."""
    if not path or not os.path.isfile(path):
        return None
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    corr = data.get("camera_link_joint_correction")
    if not isinstance(corr, dict):
        raise ValueError(f"{path}: missing 'camera_link_joint_correction' mapping")
    unknown = set(corr) - set(_KEYS)
    if unknown:
        raise ValueError(f"{path}: unknown keys {sorted(unknown)}")
    values = {key: float(corr.get(key, 0.0)) for key in _KEYS}
    for key, value in values.items():
        limit = MAX_ROTATION_DEG if key.endswith("_deg") else MAX_TRANSLATION_M
        if not math.isfinite(value) or abs(value) > limit:
            raise ValueError(f"{path}: {key}={value} outside the accepted range +-{limit}")
    return values


def corrected_robot_description(urdf_text, path):
    """URDF text with the correction applied when it is valid, else the unchanged URDF.

    Returns (urdf_text, level, message). A missing file is normal (level "info"). An unreadable,
    malformed or out-of-range file must never stop the robot stack, so it falls back to the URDF
    camera mount with level "error".
    """
    if str(path).strip().lower() in DISABLED_VALUES:
        return urdf_text, "info", "camera correction disabled (camera_correction_file:=none), using the URDF camera mount"
    try:
        correction = load_correction(path)
        if correction is None:
            return urdf_text, "info", f"no camera correction at {path}, using the URDF camera mount"
        return (apply_camera_correction(urdf_text, correction), "info",
                f"applied camera correction from {path}: {correction} (to disable: camera_correction_file:=none)")
    except Exception as exc:  # noqa: BLE001 - any failure here must fall back, not crash the launch
        return urdf_text, "error", f"IGNORED camera correction {path} ({exc}); using the URDF camera mount"


def apply_camera_correction(urdf_text, correction):
    """Return URDF text with `camera_link_joint` origin := origin * correction."""
    root = ET.fromstring(urdf_text)
    joints = [j for j in root.iter("joint") if j.get("name") == CORRECTED_JOINT]
    if len(joints) != 1:
        raise ValueError(f"expected exactly one '{CORRECTED_JOINT}' in the URDF, found {len(joints)}")
    origin = joints[0].find("origin")
    if origin is None:
        origin = ET.SubElement(joints[0], "origin")
    xyz = np.array([float(v) for v in origin.get("xyz", "0 0 0").split()])
    rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]

    base = np.eye(4)
    base[:3, :3] = rpy_to_matrix(*rpy)
    base[:3, 3] = xyz
    delta = np.eye(4)
    delta[:3, :3] = rpy_to_matrix(*(math.radians(correction[k]) for k in ("roll_deg", "pitch_deg", "yaw_deg")))
    delta[:3, 3] = [correction["x_m"], correction["y_m"], correction["z_m"]]
    new = base @ delta

    origin.set("xyz", " ".join(f"{v:.6f}" for v in new[:3, 3]))
    origin.set("rpy", " ".join(f"{v:.6f}" for v in matrix_to_rpy(new[:3, :3])))
    return ET.tostring(root, encoding="unicode")
