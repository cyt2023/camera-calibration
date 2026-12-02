#!/usr/bin/env python3
"""Camera calibration against the field lines from a known spot on the field.

The robot stands on a known field point (default: where the halfway line meets
a touchline) facing into the field. The head sweeps a grid of poses. In every
image the white field-line pixels are extracted. With a candidate camera mount
and robot pose, each pixel ray is intersected with the floor (from leg
kinematics) and placed on the field. Its distance to the nearest line of the
field model (config/fields/<name>.yaml) is the residual, in metres.

Solved jointly: camera_link_joint correction (roll, pitch, height) and the
robot pose on the field (x, y, heading). Camera yaw cannot be separated from
the robot heading and is left as in the URDF; the fitted heading is reported.

Before/after: half the poses fit the correction; on the other half the robot
pose is refitted with the URDF mount and with the corrected mount, and the mean
line-pixel distance to the field model is compared. This is a field-space error
in cm, independent of the leg-kinematics floor check.

The correction is written to ~/.humanoid/camera_correction.yaml (read by
lwm_tf at launch); overlay images of the field model projected with the URDF
and the corrected mount are saved with the report.

Run with --selftest to check the solver on synthetic data (no robot needed).
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
from datetime import datetime

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calib_common import (BOOSTER_URDF, DEFAULT_CORRECTION_FILE, LegFK, OurHeadChain,  # noqa: E402
                          SafetyStop, SweepGuard, available_fields, default_field, default_urdf, tf,
                          write_correction)

DEFAULT_POSES_DEG = [(y, p) for p in (12, 28, 44) for y in (-60, -40, -20, 0, 20, 40, 60)]
MAX_RANGE = 9.0  # m, ignore line pixels further away than this


# ---------------------------------------------------------------- field model
def load_field(path: str) -> dict:
    import yaml
    f = yaml.safe_load(open(path))["field"]
    return {"length": f["length"], "width": f["width"], "pa_len": f["penaltyarea"]["length"],
            "pa_wid": f["penaltyarea"]["width"], "ga_len": f["goalarea"]["length"], "ga_wid": f["goalarea"]["width"],
            "corner_r": f.get("corner_radius", 0.0), "circle_r": f["circle_radius"],
            "pen_dist": f["penalty_spot_distance"], "line_w": f.get("line_width", 0.08)}


def field_line_points(f: dict, step: float = 0.01) -> np.ndarray:
    """Centre lines of all field markings, sampled every `step` metres, in the field frame."""
    hl, hw = f["length"] / 2, f["width"] / 2
    segs = [((-hl, -hw), (hl, -hw)), ((-hl, hw), (hl, hw)), ((-hl, -hw), (-hl, hw)), ((hl, -hw), (hl, hw)),
            ((0, -hw), (0, hw))]
    for sx in (-1, 1):
        for depth, half in ((f["pa_len"], f["pa_wid"] / 2), (f["ga_len"], f["ga_wid"] / 2)):
            xi = sx * (hl - depth)
            segs += [((xi, -half), (xi, half)), ((sx * hl, half), (xi, half)), ((sx * hl, -half), (xi, -half))]
    pts = []
    for (x0, y0), (x1, y1) in segs:
        n = max(2, int(np.hypot(x1 - x0, y1 - y0) / step))
        t = np.linspace(0, 1, n)
        pts.append(np.c_[x0 + t * (x1 - x0), y0 + t * (y1 - y0)])
    a = np.linspace(0, 2 * np.pi, int(2 * np.pi * f["circle_r"] / step))
    pts.append(np.c_[f["circle_r"] * np.cos(a), f["circle_r"] * np.sin(a)])
    if f["corner_r"] > 0:
        a = np.linspace(0, np.pi / 2, int(np.pi / 2 * f["corner_r"] / step))
        for sx in (-1, 1):
            for sy in (-1, 1):
                pts.append(np.c_[sx * (hl - f["corner_r"] * np.cos(a)), sy * (hw - f["corner_r"] * np.sin(a))])
    for x in (-(hl - f["pen_dist"]), 0.0, hl - f["pen_dist"]):  # penalty marks and centre mark
        pts.append(np.array([[x, 0.0]]))
    return np.vstack(pts)


MARKER_CLASSES = ("LCross", "TCross", "XCross", "PenaltyPoint")


def field_markers(f: dict) -> dict:
    """Field-frame positions of the marker classes the vision model detects."""
    hl, hw = f["length"] / 2, f["width"] / 2
    hpa, hga, cr = f["pa_wid"] / 2, f["ga_wid"] / 2, f["corner_r"]
    pa, ga = hl - f["pa_len"], hl - f["ga_len"]
    s = (1, -1)
    out = {
        "LCross": [(sx * x, sy * y) for sx in s for sy in s for x, y in ((pa, hpa), (ga, hga), (hl, hw))],
        "TCross": [(0.0, sy * hw) for sy in s] + [(sx * hl, sy * y) for sx in s for sy in s for y in (hpa, hga)],
        "XCross": [(0.0, sy * f["circle_r"]) for sy in s],
        "PenaltyPoint": [(sx * (hl - f["pen_dist"]), 0.0) for sx in s],
    }
    if cr > 0:  # corner arcs meet the outline in T junctions
        out["TCross"] += [(sx * hl, sy * (hw - cr)) for sx in s for sy in s] + [(sx * (hl - cr), sy * hw) for sx in s for sy in s]
    return {k: np.array(v) for k, v in out.items()}


# ---------------------------------------------------------------- geometry
def ground_frame(fk_plane_point, fk_normal) -> np.ndarray:
    """T_trunk_G: origin at the feet midpoint, z = floor normal, x = trunk x projected on the floor."""
    n = fk_normal / np.linalg.norm(fk_normal)
    x = np.array([1.0, 0.0, 0.0]) - n[0] * n
    x /= np.linalg.norm(x)
    T = np.eye(4)
    T[:3, :3] = np.c_[x, np.cross(n, x), n]
    T[:3, 3] = fk_plane_point
    return T


def delta_from(p) -> np.ndarray:
    # camera_link_joint correction: [roll, pitch, dz] (rad, rad, m), same convention as camera_ground_check
    return tf([0.0, 0.0, p[2]], [p[0], p[1], 0.0])


def body_from(p) -> np.ndarray:
    # Floor-model correction p[3:5] = [roll, pitch] (rad) about the feet midpoint. It absorbs errors of the
    # leg-kinematics floor (leg compliance, sole model). It does not turn with the head, unlike the camera
    # correction, which is what separates the two when the head sweeps.
    if len(p) < 5:
        return np.eye(4)
    return tf([0.0, 0.0, 0.0], [p[3], p[4], 0.0])


def T_G_optical(frame, chain, corr) -> np.ndarray:
    return np.linalg.inv(frame["T_trunk_G"] @ body_from(corr)) @ chain.T_trunk_optical(
        frame["yaw"], frame["pitch"], delta_from(corr))


def rays_to_field(frame, chain: OurHeadChain, corr, pose):
    """Intersect a frame's pixel rays with the floor and return field xy (N,2) for rays that hit within range."""
    T_G_opt = T_G_optical(frame, chain, corr)
    d = frame["rays"] @ T_G_opt[:3, :3].T
    o = T_G_opt[:3, 3]
    s = -o[2] / np.where(d[:, 2] < -1e-6, d[:, 2], np.nan)
    g = o[:2] + s[:, None] * d[:, :2]
    ok = np.isfinite(s) & (s > 0) & (np.hypot(g[:, 0] - o[0], g[:, 1] - o[1]) < MAX_RANGE)
    c, sn = np.cos(pose[2]), np.sin(pose[2])
    fx = pose[0] + c * g[:, 0] - sn * g[:, 1]
    fy = pose[1] + sn * g[:, 0] + c * g[:, 1]
    return np.c_[fx, fy], ok


# Detected crosses use the box centre, which is a few cm off the true crossing for L/T shapes, so a
# marker counts as 3x less precise than a line pixel. Markers are few, so their block is up-weighted to
# about MARKER_SHARE of the line-pixel weight. They pin down association and heading; lines give precision.
MARKER_SCALE = 1.0 / 3.0
MARKER_SHARE = 0.2


class Problem:
    def __init__(self, frames, chain, field, tree, fit_body=True):
        self.frames, self.chain, self.field, self.tree = frames, chain, field, tree
        self.half_w = field["line_w"] / 2
        self.n_corr = 5 if fit_body else 3
        self.marker_trees = {k: cKDTree(v) for k, v in field_markers(field).items()}
        n_lines = sum(len(f["rays"]) for f in frames)
        n_markers = sum(len(f.get("marker_labels", [])) for f in frames)
        self.marker_weight = np.sqrt(np.clip(MARKER_SHARE * n_lines / n_markers, 1.0, 50.0)) if n_markers else 0.0

    def marker_distances(self, fr, corr, pose):
        """Distance (m) from each detected marker, placed on the field, to the nearest marker of its class."""
        labels = fr.get("marker_labels", [])
        if not len(labels):
            return np.zeros(0)
        xy, ok = rays_to_field({**fr, "rays": fr["marker_rays"]}, self.chain, corr, pose)
        dist = np.full(len(labels), 0.5)
        for label, tree in self.marker_trees.items():
            sel = ok & (np.asarray(labels) == label)
            if sel.any():
                dist[sel] = tree.query(xy[sel])[0]
        return dist

    def residuals(self, corr, pose, frames=None, sub=1):
        out = []
        for fr in (self.frames if frames is None else frames):
            xy, ok = rays_to_field(fr if sub == 1 else {**fr, "rays": fr["rays"][::sub]}, self.chain, corr, pose)
            dist, _ = self.tree.query(np.where(ok[:, None], xy, 1e3))
            dist = np.maximum(dist - self.half_w, 0.0)
            out.append(np.where(ok, dist, 0.5))  # rays that miss the floor get a constant cost
            if self.marker_weight:
                out.append(self.marker_weight * MARKER_SCALE * self.marker_distances(fr, corr, pose))
        return np.concatenate(out)

    # (robust-loss scale in m, pixel subsampling): wide basin on few pixels first, then precise on all pixels
    SCHEDULE = ((0.3, 4), (0.12, 2), (0.05, 1))

    def cost(self, corr, pose, frames, f=0.05):
        r = self.residuals(corr, pose, frames)
        return float(np.sum(f * f * np.log1p((r / f) ** 2)))

    def _solve(self, fun, x0, coarse=True):
        x = np.asarray(x0, float)
        for f, sub in (self.SCHEDULE if coarse else self.SCHEDULE[-1:]):
            x = least_squares(lambda q: fun(q, sub), x, loss="cauchy", f_scale=f, x_scale="jac", diff_step=1e-4).x
        return x

    def fit(self, frames, pose0, cam_fixed=None, init=None):
        """Fit robot pose and floor-model correction; also the camera correction unless cam_fixed is given.

        Returns (corr, pose) with corr = [cam_roll, cam_pitch, cam_dz(, floor_roll, floor_pitch)].
        The point-to-line cost has local minima, so without `init` the camera/floor pitch is started
        from a few values and the lowest-cost solution is kept. With `init` = (corr, pose) of a nearby
        solution, a single refinement from there is done (much faster).
        """
        n = self.n_corr
        nb = n - 3
        cam = np.zeros(3) if cam_fixed is None else np.asarray(cam_fixed, float)[:3]
        if cam_fixed is not None:
            fun = lambda q, sub=1: self.residuals(np.r_[cam, q[:nb]], q[nb:], frames, sub)  # noqa: E731
        else:
            fun = lambda q, sub=1: self.residuals(q[:n], q[n:], frames, sub)  # noqa: E731
        if init is not None:
            c_i, p_i = init
            x0 = np.r_[np.asarray(c_i, float)[3:n], p_i] if cam_fixed is not None else np.r_[np.asarray(c_i, float)[:n], p_i]
            best = self._solve(fun, x0, coarse=False)
        else:
            pose = self._solve(lambda p, sub=1: self.residuals(np.r_[cam, np.zeros(nb)], p, frames, sub), pose0)
            if cam_fixed is not None and nb == 0:
                return cam, pose
            if cam_fixed is not None:
                starts = [np.r_[0.0, b, pose] for b in np.radians([-2.0, 0.0, 2.0])]
            else:
                grid = [(c, b) for c in np.radians([-3.0, 0.0, 3.0]) for b in (np.radians([-2.0, 0.0, 2.0]) if nb else [None])]
                starts = [np.r_[0.0, c, 0.0, ([0.0, b] if nb else []), pose] for c, b in grid]
            best = min((self._solve(fun, x0) for x0 in starts),
                       key=lambda x: float(np.sum(np.log1p((fun(x) / 0.05) ** 2))))
        if cam_fixed is not None:
            return np.r_[cam, best[:nb]], best[nb:]
        return best[:n], best[n:]

    def score(self, corr, pose, frames):
        r = np.concatenate([np.maximum(self.tree.query(np.where(ok[:, None], xy, 1e3))[0] - self.half_w, 0.0)[ok]
                            for xy, ok in (rays_to_field(fr, self.chain, corr, pose) for fr in frames)])
        inl = r[r < 0.3]
        out = {"mean_cm": float(100 * inl.mean()), "median_cm": float(100 * np.median(inl)),
               "inlier_fraction": float(len(inl) / max(len(r), 1))}
        md = np.concatenate([self.marker_distances(fr, corr, pose) for fr in frames])
        md = md[md < 0.5]
        if len(md):
            out["marker_median_cm"] = float(100 * np.median(md))
            out["markers"] = int(len(md))
        return out


# ---------------------------------------------------------------- image processing (robot side)
def line_pixels(bgr, max_points=1500, rng=None):
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, (35, 60, 40), (90, 255, 255))
    green = cv2.morphologyEx(green, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    field = cv2.dilate(green, np.ones((21, 21), np.uint8))
    white = cv2.inRange(hsv, (0, 0, 165), (180, 70, 255))
    mask = cv2.bitwise_and(white, field)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    v, u = np.nonzero(mask)
    if len(u) > max_points:
        idx = (rng or np.random.default_rng(0)).choice(len(u), max_points, replace=False)
        u, v = u[idx], v[idx]
    return np.c_[u, v].astype(np.float64), mask


def pixels_to_rays(pix, K, D):
    import cv2
    if len(pix) == 0:
        return np.zeros((0, 3))
    n = cv2.undistortPoints(pix.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    return np.c_[n, np.ones(len(n))]


def project_field(frame, chain, corr, pose, pts_field, K, D, size):
    """Field model points -> pixel coordinates (for the overlay)."""
    import cv2
    T_G_opt = T_G_optical(frame, chain, corr)
    c, s = np.cos(pose[2]), np.sin(pose[2])
    rel = pts_field - pose[:2]
    g = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1], np.zeros(len(rel))]
    p_opt = (g - T_G_opt[:3, 3]) @ T_G_opt[:3, :3]
    keep = p_opt[:, 2] > 0.2
    if not keep.any():
        return np.zeros((0, 2))
    uv, _ = cv2.projectPoints(p_opt[keep], np.zeros(3), np.zeros(3), K, D)
    uv = uv.reshape(-1, 2)
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < size[0]) & (uv[:, 1] >= 0) & (uv[:, 1] < size[1])
    return uv[inside]


def collect(args, chain, fk, out_dir):
    import booster_robotics_sdk_python as br
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState

    br.ChannelFactory.Instance().Init(0, "")
    client = br.B1LocoClient()
    client.Init()
    time.sleep(1.0)
    mode = getattr(client.GetMode(), "mode", None)
    if mode != br.RobotMode.kWalking:
        sys.exit(f"Robot is in {mode}, not walking mode. Stand the robot on the calibration spot first.")
    guard = SweepGuard(br, client)
    rclpy.init()
    node = rclpy.create_node("camera_field_calibration")
    latest = {}
    node.create_subscription(Image, args.image_topic, lambda m: latest.__setitem__("rgb", m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, args.info_topic, lambda m: latest.__setitem__("info", m), qos_profile_sensor_data)
    node.create_subscription(JointState, "/joint_states", lambda m: latest.__setitem__("js", m), 10)
    try:  # detected field crosses from our vision node, if it runs and its messages are importable
        from perception2lwm_msgs.msg import VisionObservations
        node.create_subscription(VisionObservations, args.observations_topic,
                                 lambda m: latest.__setitem__("obs", m), qos_profile_sensor_data)
    except ImportError:
        print("perception2lwm_msgs not found: using field lines only (source the humanoid workspace to use crosses)")
    t_wait = time.time() + 5.0
    while not all(k in latest for k in ("rgb", "info", "js")) and time.time() < t_wait:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(k in latest for k in ("rgb", "info", "js")):
        sys.exit("No image / camera_info / joint_states received. Is the camera running?")
    info = latest["info"]
    meta = {"K": list(info.k), "D": list(info.d), "size": [info.width, info.height], "frames": []}
    try:
        for k, (yaw_deg, pitch_deg) in enumerate(args.poses):
            guard.check_mode()
            client.RotateHeadWithTime(float(np.radians(pitch_deg)), float(np.radians(yaw_deg)), 800)
            end = time.time() + 0.8 + args.settle
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            yaws, pitches = [], []
            latest.pop("rgb", None)
            latest.pop("obs", None)
            end = time.time() + 0.5
            while time.time() < end or "rgb" not in latest:
                rclpy.spin_once(node, timeout_sec=0.02)
                q = dict(zip(latest["js"].name, latest["js"].position))
                yaws.append(q["aahead_yaw_joint"])
                pitches.append(q["aahead_pitch_joint"])
                if time.time() > end + 2.0:
                    break
            guard.check_head(np.radians(yaw_deg), np.radians(pitch_deg), float(np.mean(yaws)), float(np.mean(pitches)))
            if "rgb" not in latest or np.ptp(yaws) > 0.005 or np.ptp(pitches) > 0.005:
                print(f"pose {k + 1}: no image or head still moving, skipped")
                continue
            m = latest["rgb"]
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else img.copy()
            name = f"img_{k:02d}.png"
            cv2.imwrite(os.path.join(out_dir, name), bgr)
            n, _ = fk.ground_plane(q)
            markers = []
            if "obs" in latest:  # observations captured after the head settled
                markers = [{"label": fm.label, "ray": [fm.pos.x / fm.pos.z, fm.pos.y / fm.pos.z, 1.0], "conf": fm.confidence}
                           for fm in latest["obs"].field_markers
                           if fm.label in MARKER_CLASSES and fm.pos.z > 0.1 and fm.confidence >= args.min_marker_conf]
            meta["frames"].append({"index": k, "image": name, "yaw": float(np.mean(yaws)), "pitch": float(np.mean(pitches)),
                                   "fk_normal": n.tolist(), "feet_mid": fk.feet_midpoint(q).tolist(), "markers": markers})
            print(f"pose {k + 1}/{len(args.poses)}: yaw {yaw_deg:+d} pitch {pitch_deg:+d}, {len(markers)} crosses")
    except SafetyStop as exc:
        sys.exit(f"STOPPED, nothing saved: {exc}")
    finally:
        client.RotateHeadWithTime(0.0, 0.0, 800)
    json.dump(meta, open(os.path.join(out_dir, "frames.json"), "w"), indent=1)
    return meta


def check_lines(args, out_dir):
    """Grab one image at the given head pose and save it with the detected line pixels marked (no fit)."""
    import booster_robotics_sdk_python as br
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    br.ChannelFactory.Instance().Init(0, "")
    client = br.B1LocoClient()
    client.Init()
    time.sleep(1.0)
    if getattr(client.GetMode(), "mode", None) == br.RobotMode.kWalking:
        client.RotateHeadWithTime(float(np.radians(args.check_pitch)), 0.0, 800)
        time.sleep(0.8 + args.settle)
    else:
        print("robot not in walking mode: head not moved, using the current view")
    rclpy.init()
    node = rclpy.create_node("camera_field_check_lines")
    latest = {}
    node.create_subscription(Image, args.image_topic, lambda m: latest.__setitem__("rgb", m), qos_profile_sensor_data)
    end = time.time() + 5.0
    while "rgb" not in latest and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if "rgb" not in latest:
        sys.exit("no image received")
    m = latest["rgb"]
    img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else img.copy()
    _, mask = line_pixels(bgr)
    over = bgr.copy()
    over[mask > 0] = (255, 0, 255)
    n = int(np.count_nonzero(mask))
    cv2.putText(over, f"line pixels: {n} (magenta)", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    path = os.path.join(out_dir, "check_lines.png")
    cv2.imwrite(path, np.vstack([bgr, over]))
    print(f"line pixels: {n}; image with detections: {path}")


def frames_from_meta(meta, data_dir, rng):
    import cv2
    K = np.array(meta["K"]).reshape(3, 3)
    D = np.array(meta["D"])
    frames = []
    for fr in meta["frames"]:
        bgr = cv2.imread(os.path.join(data_dir, fr["image"]))
        pix, _ = line_pixels(bgr, rng=rng)
        mk = fr.get("markers", [])
        frames.append({**fr, "T_trunk_G": ground_frame(np.array(fr["feet_mid"]), np.array(fr["fk_normal"])),
                       "rays": pixels_to_rays(pix, K, D), "n_pix": len(pix),
                       "marker_rays": np.array([m["ray"] for m in mk]).reshape(-1, 3),
                       "marker_labels": [m["label"] for m in mk]})
    return frames, K, D


# ---------------------------------------------------------------- reporting
def run_solver(frames, chain, field, pose0, previous=None, fit_body=True):
    tree = cKDTree(field_line_points(field))
    prob = Problem(frames, chain, field, tree, fit_body=fit_body)
    fit_set, test_set = frames[0::2], frames[1::2]
    corr_all, pose_all = prob.fit(frames, pose0)                      # global search once, on all poses
    nominal = prob.fit(frames, pose0, cam_fixed=np.zeros(3))          # URDF camera mount, global search
    corr_half, _ = prob.fit(fit_set, pose0, init=(corr_all, pose_all))
    corr_other, _ = prob.fit(test_set, pose0, init=(corr_all, pose_all))
    # Held-out comparison: only the camera part differs; pose and floor model are refitted in both cases.
    nom_corr, pose_nom = prob.fit(test_set, pose0, cam_fixed=np.zeros(3), init=nominal)
    cor_corr, pose_cor = prob.fit(test_set, pose0, cam_fixed=corr_half[:3], init=(corr_all, pose_all))
    res = {
        "correction": {"roll_deg": float(np.degrees(corr_all[0])), "pitch_deg": float(np.degrees(corr_all[1])),
                       "height_cm": float(100 * corr_all[2])},
        "robot_pose": {"x": float(pose_all[0]), "y": float(pose_all[1]), "heading_deg": float(np.degrees(pose_all[2]))},
        "robot_pose_expected": {"x": float(pose0[0]), "y": float(pose0[1]), "heading_deg": float(np.degrees(pose0[2]))},
        "half_split_disagreement_deg": float(np.degrees(np.abs(corr_half[:2] - corr_other[:2])).max()),
        "half_split_disagreement_cm": float(100 * abs(corr_half[2] - corr_other[2])),
        "floor_model_correction": ({"roll_deg": float(np.degrees(corr_all[3])), "pitch_deg": float(np.degrees(corr_all[4]))}
                                   if len(corr_all) > 3 else None),
        "test_half_before": prob.score(nom_corr, pose_nom, test_set),
        "test_half_after": prob.score(cor_corr, pose_cor, test_set),
    }
    if previous is not None:
        prev = np.array([np.radians(previous.get("roll_deg", 0.0)), np.radians(previous.get("pitch_deg", 0.0)),
                         previous.get("z_m", 0.0)])
        prev_corr, pose_prev = prob.fit(test_set, pose0, cam_fixed=prev, init=nominal)
        res["test_half_previous_correction"] = prob.score(prev_corr, pose_prev, test_set)
    return res, corr_all, pose_all, nominal


def selftest():
    """Synthetic check: a known camera-mount error, floor-model error and robot pose must be recovered."""
    chain = OurHeadChain(default_urdf())
    field = load_field(default_field("RoboticsLabGeminiNoord"))
    pts = field_line_points(field, step=0.02)
    true_corr = np.array([np.radians(0.6), np.radians(-1.5), 0.02, np.radians(0.8), np.radians(-0.7)])
    true_pose = np.array([0.03, -field["width"] / 2 - 0.02, np.radians(92.0)])
    rng = np.random.default_rng(3)
    T_trunk_G = ground_frame(np.array([0.1, 0.0, -0.676]), np.array([-0.036, -0.003, 0.999]))
    frames = []
    for yaw, pitch in DEFAULT_POSES_DEG:
        fr = {"yaw": np.radians(yaw), "pitch": np.radians(pitch), "T_trunk_G": T_trunk_G}
        T_G_opt = T_G_optical(fr, chain, true_corr)  # truth includes the floor-model error; fr keeps the FK floor
        c, s = np.cos(true_pose[2]), np.sin(true_pose[2])
        rel = pts - true_pose[:2]
        g = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1], np.zeros(len(rel))]
        g[:, :2] += rng.normal(0, field["line_w"] / 4, (len(g), 2))  # pixels spread across the painted line
        p = (g - T_G_opt[:3, 3]) @ T_G_opt[:3, :3]
        uv = p[:, :2] / p[:, 2:3]
        vis = (p[:, 2] > 0.3) & (np.abs(uv[:, 0]) < 0.99) & (np.abs(uv[:, 1]) < 0.56) & (np.linalg.norm(g, axis=1) < MAX_RANGE)
        uv = uv[vis]
        if len(uv) > 800:
            uv = uv[rng.choice(len(uv), 800, replace=False)]
        uv += rng.normal(0, 1.0 / 640, uv.shape)  # ~1 px noise
        out = rng.uniform([-0.99, -0.56], [0.99, 0.56], (len(uv) // 5, 2))  # 20% clutter
        fr["rays"] = np.c_[np.vstack([uv, out]), np.ones(len(uv) + len(out))]
        # Detected crosses: box centres a few cm off the true crossing, plus one wrong-class false positive.
        labels, rays = [], []
        for label, xy in field_markers(field).items():
            for m in xy:
                g = np.r_[c * (m[0] - true_pose[0]) + s * (m[1] - true_pose[1]), -s * (m[0] - true_pose[0]) + c * (m[1] - true_pose[1]), 0.0]
                g[:2] += rng.normal(0, 0.04, 2)
                pm = (g - T_G_opt[:3, 3]) @ T_G_opt[:3, :3]
                if pm[2] > 0.3 and abs(pm[0] / pm[2]) < 0.99 and abs(pm[1] / pm[2]) < 0.56 and np.linalg.norm(g) < MAX_RANGE:
                    labels.append(label)
                    rays.append(pm / pm[2])
        if rays:
            labels.append("XCross")
            rays.append(rays[0] + np.r_[0.1, 0.05, 0.0])
        fr["marker_rays"], fr["marker_labels"] = np.array(rays).reshape(-1, 3), labels
        frames.append(fr)
    pose0 = np.array([0.0, -field["width"] / 2, np.radians(90.0)])
    res, corr, pose, _ = run_solver(frames, chain, field, pose0)
    err = np.degrees(np.abs(corr[[0, 1, 3, 4]] - true_corr[[0, 1, 3, 4]])).max()
    print(json.dumps(res, indent=1))
    print(f"true camera roll/pitch/dz: {np.degrees(true_corr[0]):+.2f} {np.degrees(true_corr[1]):+.2f} {100 * true_corr[2]:+.1f} cm,"
          f" floor roll/pitch: {np.degrees(true_corr[3]):+.2f} {np.degrees(true_corr[4]):+.2f}")
    _, corr_nb, _, _ = run_solver(frames, chain, field, pose0, fit_body=False)
    print(f"without the floor-model terms the camera estimate would be roll {np.degrees(corr_nb[0]):+.2f}"
          f" pitch {np.degrees(corr_nb[1]):+.2f} dz {100 * corr_nb[2]:+.1f} cm (biased)")
    ok = err < 0.2 and abs(corr[2] - true_corr[2]) < 0.01 and np.hypot(*(pose[:2] - true_pose[:2])) < 0.03
    print("SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true", help="run the synthetic solver check and exit")
    ap.add_argument("--check-lines", action="store_true",
                    help="only grab one image and save it with the detected field-line pixels marked")
    ap.add_argument("--check-pitch", type=float, default=28.0, help="head pitch (deg) for --check-lines")
    ap.add_argument("--urdf", help="lwm_tf URDF (default: the installed or source-tree T1_23dof_full_hal.urdf)")
    ap.add_argument("--field-name", help="REQUIRED (or --field): field from config/fields/NAME.yaml, e.g. Incheon2026,"
                                         " or 'active' for the deployed infolib.yaml")
    ap.add_argument("--field", help="path to a field yaml (overrides --field-name)")
    ap.add_argument("--spot", default="halfway-touchline",
                    help="'halfway-touchline' (robot on the halfway/touchline T, facing into the field) or 'x,y,heading_deg'")
    ap.add_argument("--booster-urdf", default=BOOSTER_URDF)
    ap.add_argument("--robot", default=socket.gethostname())
    ap.add_argument("--out", default=os.path.expanduser("~/camera_field_calibration"))
    ap.add_argument("--replay", help="re-analyse a saved run directory instead of moving the robot")
    ap.add_argument("--correction-file", default=DEFAULT_CORRECTION_FILE)
    ap.add_argument("--accept-jump", action="store_true",
                    help="overwrite even if the correction changed by more than 1 deg / 2 cm since the saved one")
    ap.add_argument("--no-save", action="store_true")
    ap.add_argument("--no-floor-model", action="store_true",
                    help="do not fit the floor-model (leg kinematics) roll/pitch correction")
    ap.add_argument("--image-topic", default="/boostercamera/head/rgb")
    ap.add_argument("--info-topic", default="/boostercamera/head/rgb/camera_info")
    ap.add_argument("--settle", type=float, default=1.2)
    ap.add_argument("--observations-topic", default="/perception/observations",
                    help="VisionObservations from our vision node; its field crosses are used when present")
    ap.add_argument("--min-marker-conf", type=float, default=0.5)
    ap.add_argument("--max-pose-error-m", type=float, default=0.25,
                    help="refuse to save if the fitted robot position is further than this from the spot")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    if args.check_lines:
        os.makedirs(args.out, exist_ok=True)
        check_lines(args, args.out)
        return
    args.urdf = args.urdf or default_urdf()
    if not args.field and not args.field_name:
        # A wrong field model biases the result without any error, so never guess the field.
        ap.error("name the field you stand on: --field-name NAME (one of: "
                 + ", ".join(available_fields() + ["active"]) + ") or --field PATH")
    if not args.field:
        args.field = default_field(None if args.field_name == "active" else args.field_name)
    print(f"URDF {args.urdf}\nfield {args.field}")
    args.poses = DEFAULT_POSES_DEG

    import cv2
    import yaml
    field = load_field(args.field)
    if args.spot == "halfway-touchline":
        pose0 = np.array([0.0, -field["width"] / 2, np.radians(90.0)])
    else:
        x, y, h = (float(v) for v in args.spot.split(","))
        pose0 = np.array([x, y, np.radians(h)])
    chain = OurHeadChain(args.urdf)
    rng = np.random.default_rng(0)
    if args.replay:
        out_dir = args.replay
        meta = json.load(open(os.path.join(out_dir, "frames.json")))
    else:
        out_dir = os.path.join(args.out, f"{args.robot}_{datetime.now():%Y%m%d_%H%M%S}")
        os.makedirs(out_dir, exist_ok=True)
        meta = collect(args, chain, LegFK(args.booster_urdf), out_dir)
    frames, K, D = frames_from_meta(meta, out_dir, rng)
    frames = [f for f in frames if f["n_pix"] >= 100]
    if len(frames) < 8:
        sys.exit(f"Only {len(frames)} poses with enough field-line pixels (need 8). Is the robot facing the field?")

    previous = None
    if os.path.isfile(args.correction_file):
        previous = (yaml.safe_load(open(args.correction_file)) or {}).get("camera_link_joint_correction")
    res, corr, pose, (nom_corr, pose_nom) = run_solver(frames, chain, field, pose0, previous, fit_body=not args.no_floor_model)
    pose_err = float(np.hypot(*(pose[:2] - pose0[:2])))
    before, after = res["test_half_before"], res["test_half_after"]
    reliable = (res["half_split_disagreement_deg"] <= 0.5 and res["half_split_disagreement_cm"] <= 2.0
                and after["mean_cm"] <= before["mean_cm"] + 0.2 and pose_err <= args.max_pose_error_m)
    verdict = ("RELIABLE - correction saved" if reliable else
               "UNRELIABLE - not saved (halves disagree, no improvement on held-out poses, or robot not on the spot)")
    res.update({"robot": args.robot, "field": os.path.abspath(args.field), "urdf": os.path.abspath(args.urdf),
                "poses_used": len(frames), "line_pixels": int(sum(f["n_pix"] for f in frames)),
                "crosses": int(sum(len(f["marker_labels"]) for f in frames)),
                "robot_position_error_m": pose_err, "verdict": verdict})
    json.dump(res, open(os.path.join(out_dir, "report.json"), "w"), indent=2)

    # Overlays: field model with the URDF mount (red) and the corrected mount (green) on a few images.
    pts = field_line_points(field, step=0.03)
    size = meta["size"]
    for fr in frames[:: max(1, len(frames) // 4)]:
        img = cv2.imread(os.path.join(out_dir, fr["image"]))
        for c_, p_, col in ((nom_corr, pose_nom, (0, 0, 255)), (corr, pose, (0, 200, 0))):
            for u, v in project_field(fr, chain, c_, p_, pts, K, D, size).astype(int):
                cv2.circle(img, (u, v), 1, col, -1)
        cv2.putText(img, "red: URDF   green: corrected", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        cv2.imwrite(os.path.join(out_dir, "overlay_" + fr["image"]), img)

    c = res["correction"]
    print("\n================ camera field calibration ================")
    print(f"robot {args.robot}, {len(frames)} poses, {res['line_pixels']} line pixels, {res['crosses']} detected crosses,"
          f" field {os.path.basename(args.field)}")
    print(f"robot pose on field: x {pose[0]:+.3f} m, y {pose[1]:+.3f} m, heading {np.degrees(pose[2]):+.1f} deg"
          f"   ({100 * pose_err:.1f} cm from the spot)")
    print(f"measured correction: roll {c['roll_deg']:+.2f} deg, pitch {c['pitch_deg']:+.2f} deg, height {c['height_cm']:+.1f} cm"
          f"   (halves agree within {res['half_split_disagreement_deg']:.2f} deg / {res['half_split_disagreement_cm']:.1f} cm)")
    if res.get("floor_model_correction"):
        fm = res["floor_model_correction"]
        print(f"floor model (leg kinematics) offset: roll {fm['roll_deg']:+.2f} deg, pitch {fm['pitch_deg']:+.2f} deg (not saved)")
    print("held-out poses: field-line pixel distance to the field model")
    def cross_txt(sc):
        return f"   crosses: median {sc['marker_median_cm']:5.1f} cm (n={sc['markers']})" if "marker_median_cm" in sc else ""
    print(f"  URDF mount          mean {before['mean_cm']:5.1f} cm   median {before['median_cm']:5.1f} cm{cross_txt(before)}")
    print(f"  corrected mount     mean {after['mean_cm']:5.1f} cm   median {after['median_cm']:5.1f} cm{cross_txt(after)}")
    if "test_half_previous_correction" in res:
        pv = res["test_half_previous_correction"]
        print(f"  previously saved    mean {pv['mean_cm']:5.1f} cm   median {pv['median_cm']:5.1f} cm")
    print(f"verdict: {verdict}")
    print(f"report and overlays: {out_dir}")
    if reliable and not args.no_save:
        try:
            write_correction(args.correction_file, {
                "robot": args.robot, "method": "field_lines", "measured_at": datetime.now().isoformat(timespec="seconds"),
                "field": os.path.abspath(args.field), "report": os.path.join(out_dir, "report.json"),
                "camera_link_joint_correction": {"roll_deg": round(c["roll_deg"], 3), "pitch_deg": round(c["pitch_deg"], 3),
                                                 "yaw_deg": 0.0, "x_m": 0.0, "y_m": 0.0,
                                                 "z_m": round(c["height_cm"] / 100, 4)}}, source="camera_field_calibration.py", accept_jump=args.accept_jump)
        except ValueError as exc:
            sys.exit(f"NOT SAVED: {exc}")
        print(f"saved correction to {args.correction_file}; restart the robot stack to apply it")
    elif not reliable:
        sys.exit(2)


if __name__ == "__main__":
    main()
