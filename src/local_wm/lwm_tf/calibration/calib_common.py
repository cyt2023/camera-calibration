"""Shared pieces of the camera calibrations: transforms, our head-camera chain, leg kinematics, paths.

Used by camera_field_calibration.py and camera_ground_check.py. Both run on the robot with the Booster
SDK Python; see the `camera_calibration` entry point next to this file.
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation as R

BOOSTER_URDF = "/opt/booster/BoosterAutoHandeyeCalib/install/auto_handeye_calib/share/auto_handeye_calib/T1_23dof.urdf"
SOLE_OFFSET = np.array([0.0101079, 0.0, -0.0435508])  # sole centre in *_ankle_roll_link (Booster URDF collision box)
DEFAULT_CORRECTION_FILE = os.path.expanduser("~/.humanoid/camera_correction.yaml")
URDF_NAME = "T1_23dof_full_hal.urdf"


# ---------------------------------------------------------------- geometry
def tf(xyz, rpy) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = xyz
    return T


def joint_origin(j) -> np.ndarray:
    o = j.find("origin")
    if o is None:
        return np.eye(4)
    return tf([float(v) for v in o.get("xyz", "0 0 0").split()], [float(v) for v in o.get("rpy", "0 0 0").split()])


class OurHeadChain:
    """Trunk -> camera_color_optical_frame from our URDF, with an extra correction after camera_link_joint."""

    def __init__(self, urdf_path: str):
        root = ET.parse(urdf_path).getroot()
        self.j = {j.get("name"): joint_origin(j) for j in root.findall("joint")}

    def T_trunk_optical(self, yaw: float, pitch: float, delta: np.ndarray) -> np.ndarray:
        j = self.j
        return (j["head_yaw"] @ tf([0, 0, 0], [0, 0, yaw]) @ j["head_pitch"] @ tf([0, 0, 0], [0, pitch, 0])
                @ j["head_point_joint"] @ j["camera_link_joint"] @ delta
                @ j["camera_color_joint"] @ j["camera_color_optical_joint"])


class LegFK:
    """Ground plane in the Booster `trunk` frame from leg joint angles."""

    def __init__(self, urdf_path: str):
        joints = ET.parse(urdf_path).getroot().findall("joint")
        self.by_child = {j.find("child").get("link"): j for j in joints}

    def link_pose(self, link: str, q: dict) -> np.ndarray:
        chain = []
        while link in self.by_child:
            chain.append(self.by_child[link])
            link = self.by_child[link].find("parent").get("link")
        T = np.eye(4)
        for j in reversed(chain):
            T = T @ joint_origin(j)
            if j.get("type") == "revolute":
                axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
                Rj = np.eye(4)
                Rj[:3, :3] = R.from_rotvec(axis * q.get(j.get("name"), 0.0)).as_matrix()
                T = T @ Rj
        return T

    def ground_plane(self, q: dict) -> tuple[np.ndarray, float]:
        """Return (n, d) with n.x + d = 0 for points on the floor, n pointing up, in Trunk."""
        points, normals = [], []
        for side in ("left", "right"):
            T = self.link_pose(f"{side}_ankle_roll_link", q)
            points.append((T @ np.r_[SOLE_OFFSET, 1.0])[:3])
            normals.append(T[:3, 2])
        n = np.mean(normals, axis=0)
        n /= np.linalg.norm(n)
        return n, -float(np.dot(n, np.mean(points, axis=0)))

    def feet_midpoint(self, q: dict) -> np.ndarray:
        """Midpoint of the two sole centres in Trunk (the robot's position on the floor)."""
        return np.mean([(self.link_pose(f"{side}_ankle_roll_link", q) @ np.r_[SOLE_OFFSET, 1.0])[:3]
                        for side in ("left", "right")], axis=0)


# ---------------------------------------------------------------- default paths
def default_urdf() -> str:
    """lwm_tf URDF: installed share/lwm_tf/urdf next to this file's lib dir, else the source tree."""
    here = os.path.dirname(os.path.abspath(__file__))
    for path in (os.path.join(here, "..", "..", "share", "lwm_tf", "urdf", URDF_NAME),  # <prefix>/lib/lwm_tf/
                 os.path.join(here, "..", "urdf", URDF_NAME)):                           # src/local_wm/lwm_tf/calibration/
        if os.path.isfile(path):
            return os.path.normpath(path)
    raise FileNotFoundError(f"{URDF_NAME} not found; pass --urdf")


def default_field(name: str | None = None) -> str:
    """Field yaml: config/fields/<name>.yaml, or with no name the active infolib.yaml (appman's default).

    Looks in the deployed infolib config (<install>/infolib/share/infolib/config) and in the repo config/.
    """
    here = os.path.dirname(os.path.abspath(__file__))
    roots = [os.path.join(here, "..", "..", "..", "infolib", "share", "infolib", "config"),  # isolated install
             os.path.join(here, "..", "..", "share", "infolib", "config"),                    # merged install
             os.path.join(here, "..", "..", "..", "..", "config")]                            # source tree
    rel = os.path.join("fields", f"{name}.yaml") if name else "infolib.yaml"
    for root in roots:
        path = os.path.join(root, rel)
        if os.path.isfile(path):
            return os.path.normpath(path)
    raise FileNotFoundError(f"field file {rel} not found; pass --field PATH or --field-name NAME")


def available_fields() -> list[str]:
    """Names of the field files next to the default field lookup locations."""
    here = os.path.dirname(os.path.abspath(__file__))
    names = set()
    for root in (os.path.join(here, "..", "..", "..", "infolib", "share", "infolib", "config", "fields"),
                 os.path.join(here, "..", "..", "share", "infolib", "config", "fields"),
                 os.path.join(here, "..", "..", "..", "..", "config", "fields")):
        if os.path.isdir(root):
            names.update(f[:-5] for f in os.listdir(root) if f.endswith(".yaml"))
    return sorted(names)


# ---------------------------------------------------------------- safety
# Must match lwm_tf/launch/camera_correction.py: a correction outside these is never written.
MAX_ROTATION_DEG = 2.0
MAX_TRANSLATION_M = 0.05
# A robot's mount does not move between calibrations unless it was hit. A larger change than this
# against the saved correction needs a human to look, so it is not overwritten automatically.
MAX_JUMP_DEG = 1.0
MAX_JUMP_M = 0.02


def write_correction(path: str, data: dict, source: str, accept_jump: bool = False) -> None:
    """Atomically write the correction file read by lwm_tf at launch (temp file + rename).

    Refuses values the launch would reject, so a half-written or out-of-range file never exists, and
    refuses a large change against the saved correction unless accept_jump is set.
    """
    import yaml
    corr = data["camera_link_joint_correction"]
    for key, value in corr.items():
        limit = MAX_ROTATION_DEG if key.endswith("_deg") else MAX_TRANSLATION_M
        if not np.isfinite(value) or abs(value) > limit:
            raise ValueError(f"{key}={value} outside +-{limit}: not saved. Check the camera mount.")
    if not accept_jump and os.path.isfile(path):
        try:
            old = (yaml.safe_load(open(path)) or {}).get("camera_link_joint_correction") or {}
        except Exception:  # noqa: BLE001 - an unreadable old file is simply replaced
            old = {}
        for key, value in corr.items():
            limit = MAX_JUMP_DEG if key.endswith("_deg") else MAX_JUMP_M
            change = abs(value - float(old.get(key, 0.0)))
            if old and change > limit:
                raise ValueError(f"{key} changed by {change:.3g} against the saved correction ({old.get(key, 0.0)} -> {value}),"
                                 f" more than {limit}: not saved. Check the mount (was the robot hit?) and rerun,"
                                 f" or pass --accept-jump to overwrite.")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = f"{path}.tmp{os.getpid()}"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(f"# Written by {source}; applied by lwm_tf tf_tree.launch.py at the next stack start.\n")
        yaml.safe_dump(data, handle, sort_keys=False)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


class SafetyStop(RuntimeError):
    """Raised to abort a head sweep; the caller returns the head to centre and exits."""


class SweepGuard:
    """Checks before each head pose that the sweep is still safe and meaningful.

    Stops when the robot left walking mode (fall, operator), the trunk tilted away from its start
    attitude (falling or pushed), or the head is not where it was commanded (another controller,
    e.g. the match behaviour, is moving it, or the head is blocked).
    """

    MAX_TILT_DEG = 10.0
    MAX_HEAD_ERROR_DEG = 4.0

    def __init__(self, br, client):
        import threading
        import time
        self._br, self._client, self._time = br, client, time
        self._lock = threading.Lock()
        self._rpy, self._stamp = None, 0.0

        def on_low_state(msg):
            with self._lock:
                self._rpy = np.array([float(v) for v in msg.imu_state.rpy])
                self._stamp = time.time()

        self._sub = br.B1LowStateSubscriber(on_low_state)
        self._sub.InitChannel()
        time.sleep(0.5)
        with self._lock:
            if self._rpy is None:
                raise SafetyStop("no low-state (IMU) messages from the robot")
            self._rpy0 = self._rpy.copy()

    def check_mode(self):
        mode = getattr(self._client.GetMode(), "mode", None)
        if mode != self._br.RobotMode.kWalking:
            raise SafetyStop(f"robot left walking mode ({mode})")
        with self._lock:
            age = self._time.time() - self._stamp
            tilt = np.degrees(np.abs(self._rpy[:2] - self._rpy0[:2])).max()
        if age > 0.5:
            raise SafetyStop("IMU messages stopped")
        if tilt > self.MAX_TILT_DEG:
            raise SafetyStop(f"trunk tilted {tilt:.1f} deg from the start (falling or pushed)")

    def check_head(self, cmd_yaw, cmd_pitch, yaw, pitch):
        err = np.degrees(max(abs(yaw - cmd_yaw), abs(pitch - cmd_pitch)))
        if err > self.MAX_HEAD_ERROR_DEG:
            raise SafetyStop(f"head is {err:.1f} deg from the commanded pose: is another node moving it?")
