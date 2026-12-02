import os
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

pytest.importorskip("scipy")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "calibration"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "launch"))
from calib_common import SafetyStop, SweepGuard, write_correction  # noqa: E402
from camera_correction import load_correction  # noqa: E402


def _data(**corr):
    base = {"roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0, "x_m": 0.0, "y_m": 0.0, "z_m": 0.0}
    return {"robot": "test", "camera_link_joint_correction": {**base, **corr}}


def test_write_correction_roundtrip_and_no_temp_left(tmp_path):
    path = tmp_path / "sub" / "camera_correction.yaml"
    write_correction(str(path), _data(pitch_deg=0.5, z_m=0.02), source="test")
    assert load_correction(str(path))["pitch_deg"] == 0.5
    assert os.listdir(path.parent) == ["camera_correction.yaml"]


def test_write_correction_refuses_out_of_range_and_keeps_old_file(tmp_path):
    path = tmp_path / "camera_correction.yaml"
    write_correction(str(path), _data(roll_deg=1.0), source="test")
    for bad in (_data(pitch_deg=5.0), _data(z_m=0.2), _data(roll_deg=float("nan"))):
        with pytest.raises(ValueError):
            write_correction(str(path), bad, source="test")
    assert yaml.safe_load(path.read_text())["camera_link_joint_correction"]["roll_deg"] == 1.0


class _FakeRobot:
    """Stand-in for booster_robotics_sdk_python and its loco client."""

    def __init__(self):
        self.mode = "walking"
        self.rpy = [0.01, 0.04, 0.3]
        self.RobotMode = SimpleNamespace(kWalking="walking")
        robot = self

        class Subscriber:
            def __init__(self, callback):
                self.callback = callback

            def InitChannel(self):
                robot.publish = lambda: self.callback(SimpleNamespace(imu_state=SimpleNamespace(rpy=robot.rpy)))
                robot.publish()

        self.B1LowStateSubscriber = Subscriber

    def GetMode(self):
        return SimpleNamespace(mode=self.mode)


def test_sweep_guard_stops_on_mode_tilt_and_head_mismatch():
    robot = _FakeRobot()
    guard = SweepGuard(robot, robot)
    robot.publish()  # the real robot streams low-state at 500 Hz
    guard.check_mode()
    guard.check_head(0.5, 0.3, 0.5 + np.radians(1.0), 0.3)

    with pytest.raises(SafetyStop, match="head"):
        guard.check_head(0.5, 0.3, 0.5 + np.radians(10.0), 0.3)

    robot.rpy = [0.01, 0.04 + np.radians(20.0), 0.3]
    robot.publish()
    with pytest.raises(SafetyStop, match="tilted"):
        guard.check_mode()

    robot.rpy = [0.01, 0.04, 0.3]
    robot.publish()
    robot.mode = "damping"
    with pytest.raises(SafetyStop, match="walking"):
        guard.check_mode()


def test_sweep_guard_stops_when_imu_goes_silent():
    robot = _FakeRobot()
    guard = SweepGuard(robot, robot)
    time.sleep(0.6)
    with pytest.raises(SafetyStop, match="IMU"):
        guard.check_mode()


def test_write_correction_refuses_large_jump_unless_accepted(tmp_path):
    path = tmp_path / "camera_correction.yaml"
    write_correction(str(path), _data(pitch_deg=0.5, z_m=0.02), source="test")
    write_correction(str(path), _data(pitch_deg=0.9, z_m=0.025), source="test")  # small change: fine
    with pytest.raises(ValueError, match="accept-jump"):
        write_correction(str(path), _data(pitch_deg=1.95, z_m=0.025), source="test")  # +1.05 deg
    with pytest.raises(ValueError, match="accept-jump"):
        write_correction(str(path), _data(pitch_deg=0.9, z_m=0.05), source="test")  # +2.5 cm
    assert load_correction(str(path))["pitch_deg"] == 0.9
    write_correction(str(path), _data(pitch_deg=1.95, z_m=0.025), source="test", accept_jump=True)
    assert load_correction(str(path))["pitch_deg"] == 1.95


def test_write_correction_replaces_unreadable_old_file(tmp_path):
    path = tmp_path / "camera_correction.yaml"
    path.write_text("{broken: [")
    write_correction(str(path), _data(roll_deg=0.3), source="test")
    assert load_correction(str(path))["roll_deg"] == 0.3
