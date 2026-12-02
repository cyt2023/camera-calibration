import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "launch"))
from camera_correction import (  # noqa: E402
    apply_camera_correction,
    load_correction,
    matrix_to_rpy,
    rpy_to_matrix,
)

URDF = """<robot name="t1">
  <link name="HeadPoint"/><link name="camera_link"/>
  <joint name="camera_link_joint" type="fixed">
    <origin xyz="0.1 0.2 0.3" rpy="0 0 0"/>
    <parent link="HeadPoint"/><child link="camera_link"/>
  </joint>
</robot>"""

ZERO = {"roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0, "x_m": 0.0, "y_m": 0.0, "z_m": 0.0}


def _origin(text):
    joint = [j for j in ET.fromstring(text).iter("joint") if j.get("name") == "camera_link_joint"][0]
    o = joint.find("origin")
    return [float(v) for v in o.get("xyz").split()], [float(v) for v in o.get("rpy").split()]


def test_rpy_roundtrip():
    for rpy in [(0.1, -0.2, 0.3), (0.0, 0.0, 0.0), (-1.2, 0.4, 2.5)]:
        assert np.allclose(matrix_to_rpy(rpy_to_matrix(*rpy)), rpy)


def test_rpy_convention_matches_urdf():
    # URDF/ROS: rpy is fixed-axis X then Y then Z, so R = Rz * Ry * Rx.
    r = rpy_to_matrix(0.0, math.radians(90), 0.0)
    assert np.allclose(r @ [1, 0, 0], [0, 0, -1])  # +pitch turns x (forward) downwards


def test_zero_correction_keeps_origin():
    xyz, rpy = _origin(apply_camera_correction(URDF, ZERO))
    assert np.allclose(xyz, [0.1, 0.2, 0.3])
    assert np.allclose(rpy, [0, 0, 0])


def test_correction_is_composed_after_existing_origin():
    urdf = URDF.replace('rpy="0 0 0"', 'rpy="0 0 1.5707963"')  # camera_link yawed 90 deg
    corr = dict(ZERO, pitch_deg=2.0, x_m=0.01, z_m=0.02)
    xyz, rpy = _origin(apply_camera_correction(urdf, corr))
    # Translation is applied in the rotated camera_link frame: +x of camera_link is +y of the parent.
    assert np.allclose(xyz, [0.1, 0.21, 0.32], atol=1e-6)
    expected = rpy_to_matrix(0, 0, math.pi / 2) @ rpy_to_matrix(0, math.radians(2.0), 0)
    assert np.allclose(rpy_to_matrix(*rpy), expected, atol=1e-6)


def test_missing_joint_raises():
    with pytest.raises(ValueError):
        apply_camera_correction("<robot name='x'/>", ZERO)


def test_load_correction(tmp_path):
    assert load_correction(str(tmp_path / "missing.yaml")) is None
    path = tmp_path / "c.yaml"
    path.write_text("camera_link_joint_correction:\n  roll_deg: 0.5\n  z_m: 0.027\n")
    corr = load_correction(str(path))
    assert corr["roll_deg"] == 0.5 and corr["z_m"] == 0.027 and corr["pitch_deg"] == 0.0


def test_load_correction_rejects_unknown_keys(tmp_path):
    path = tmp_path / "c.yaml"
    path.write_text("camera_link_joint_correction:\n  pitch: 0.5\n")
    with pytest.raises(ValueError):
        load_correction(str(path))


def test_load_correction_rejects_out_of_range(tmp_path):
    path = tmp_path / "c.yaml"
    path.write_text("camera_link_joint_correction:\n  pitch_deg: 8.0\n")
    with pytest.raises(ValueError):
        load_correction(str(path))
    path.write_text("camera_link_joint_correction:\n  z_m: .nan\n")
    with pytest.raises(ValueError):
        load_correction(str(path))


def test_corrected_robot_description_falls_back_on_bad_files(tmp_path):
    from camera_correction import corrected_robot_description

    missing = corrected_robot_description(URDF, str(tmp_path / "missing.yaml"))
    assert missing[0] == URDF and missing[1] == "info"
    for content in ("{not yaml: [", "camera_link_joint_correction: 3\n", "camera_link_joint_correction:\n  roll_deg: 10\n"):
        path = tmp_path / "bad.yaml"
        path.write_text(content)
        text, level, message = corrected_robot_description(URDF, str(path))
        assert text == URDF and level == "error" and "IGNORED" in message
    good = tmp_path / "good.yaml"
    good.write_text("camera_link_joint_correction:\n  pitch_deg: 0.5\n")
    text, level, _ = corrected_robot_description(URDF, str(good))
    assert level == "info" and text != URDF


def test_correction_can_be_switched_off(tmp_path):
    from camera_correction import corrected_robot_description

    good = tmp_path / "good.yaml"
    good.write_text("camera_link_joint_correction:\n  pitch_deg: 0.5\n")
    for value in ("none", "NONE", "off", ""):
        text, level, message = corrected_robot_description(URDF, value)
        assert text == URDF and level == "info" and "disabled" in message


def test_rotation_limit_is_two_degrees(tmp_path):
    path = tmp_path / "c.yaml"
    path.write_text("camera_link_joint_correction:\n  roll_deg: 1.9\n")
    assert load_correction(str(path))["roll_deg"] == 1.9
    path.write_text("camera_link_joint_correction:\n  roll_deg: 2.1\n")
    with pytest.raises(ValueError):
        load_correction(str(path))
