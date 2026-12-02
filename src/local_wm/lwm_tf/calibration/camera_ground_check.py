#!/usr/bin/env python3
"""One-key pre-match camera check for the Booster T1 head camera.

Uses the field itself as the reference. For each head pose:
  * leg forward kinematics (Booster full-body URDF + /joint_states) gives the
    ground plane in the Trunk frame (both soles flat on the floor);
  * the aligned depth image gives the ground plane in the camera frame (RANSAC).
If our URDF camera chain is right, the two planes coincide. Their mismatch over
several head poses determines the camera roll, pitch and height errors.

The head poses are split in two halves: one half fits the correction, the other
half reports the error before and after it. Camera yaw and the lateral offset
cannot be observed from the floor and are not changed.

Runs on the robot with the Booster SDK python while the robot stands in walking
mode on a flat field: `ros2 run lwm_tf camera_calibration ground`.
The measured correction is written to ~/.humanoid/camera_correction.yaml, which
lwm_tf's tf_tree.launch.py applies to camera_link_joint on the next stack start.
The URDF itself is never modified.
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calib_common import (BOOSTER_URDF, DEFAULT_CORRECTION_FILE, LegFK, OurHeadChain,  # noqa: E402
                          SafetyStop, SweepGuard, default_urdf, tf, write_correction)

DEFAULT_POSES_DEG = [(-30, 15), (0, 15), (30, 15), (30, 30), (0, 30), (-30, 30), (-30, 45), (0, 45), (30, 45), (15, 22), (-15, 38), (15, 38)]


def fit_floor_plane(pts: np.ndarray, n_guess: np.ndarray, rng: np.random.Generator,
                    max_angle_deg: float = 20.0, tol: float = 0.02, iters: int = 300):
    """RANSAC plane in the camera frame, restricted to normals near n_guess; refined by least squares."""
    best, best_count = None, 0
    cos_lim = np.cos(np.radians(max_angle_deg))
    for _ in range(iters):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if np.dot(n, n_guess) < 0:
            n = -n
        if np.dot(n, n_guess) < cos_lim:
            continue
        d = -np.dot(n, s[0])
        count = int(np.sum(np.abs(pts @ n + d) < tol))
        if count > best_count:
            best, best_count = (n, d), count
    if best is None:
        return None
    n, d = best
    inl = pts[np.abs(pts @ n + d) < tol]
    c = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - c)
    n = vt[2] if np.dot(vt[2], n_guess) > 0 else -vt[2]
    return n, -float(np.dot(n, c)), len(inl) / len(pts)


def plane_residual(frame: dict, chain: OurHeadChain, delta: np.ndarray) -> np.ndarray:
    """[tilt_x, tilt_y (rad), height (m)] mismatch between FK floor and depth floor, in the camera frame."""
    T = chain.T_trunk_optical(frame["yaw"], frame["pitch"], delta)
    n_t, d_t = frame["fk_plane"]
    n_pred = T[:3, :3].T @ n_t
    d_pred = d_t + float(np.dot(n_t, T[:3, 3]))
    n_obs, d_obs = frame["cam_plane"]
    tilt = np.cross(n_pred, n_obs)
    return np.array([tilt[0], tilt[1], d_obs - d_pred])


def errors(frames, chain, delta):
    r = np.array([plane_residual(f, chain, delta) for f in frames])
    tilt_deg = np.degrees(np.arcsin(np.clip(np.linalg.norm(r[:, :2], axis=1), 0, 1)))
    return tilt_deg, r[:, 2]


def delta_from(p) -> np.ndarray:
    # p = [roll, pitch, dz] applied in the camera_link frame (x forward, y left, z up).
    return tf([0.0, 0.0, p[2]], [p[0], p[1], 0.0])


def summarise(tilt_deg, dz):
    return {"tilt_rms_deg": float(np.sqrt(np.mean(tilt_deg ** 2))), "tilt_max_deg": float(np.max(tilt_deg)),
            "height_rms_cm": float(100 * np.sqrt(np.mean(dz ** 2))), "height_max_cm": float(100 * np.max(np.abs(dz)))}


# ---------------------------------------------------------------- robot I/O
def collect(args, chain: OurHeadChain, fk: LegFK, out_dir: str) -> list[dict]:
    import booster_robotics_sdk_python as br
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState

    br.ChannelFactory.Instance().Init(0, "")
    client = br.B1LocoClient()
    client.Init()
    time.sleep(1.0)
    mode = getattr(client.GetMode(), "mode", None)
    if mode != br.RobotMode.kWalking:
        sys.exit(f"Robot is in {mode}, not walking mode. Stand the robot up on the field first.")
    guard = SweepGuard(br, client)

    rclpy.init()
    node = rclpy.create_node("camera_ground_check")
    latest: dict = {}
    node.create_subscription(Image, args.depth_topic, lambda m: latest.__setitem__("depth", m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, args.info_topic, lambda m: latest.__setitem__("info", m), qos_profile_sensor_data)
    node.create_subscription(JointState, "/joint_states", lambda m: latest.__setitem__("js", m), 10)

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    t_wait = time.time() + 5.0
    while not all(k in latest for k in ("info", "depth", "js")) and time.time() < t_wait:
        rclpy.spin_once(node, timeout_sec=0.05)
    if "info" not in latest or "depth" not in latest or "js" not in latest:
        sys.exit("No camera_info / depth / joint_states received. Is the camera running?")
    info = latest["info"]
    K = np.array(info.k).reshape(3, 3)
    import cv2  # only needed on the robot

    step = 8
    vv, uu = np.mgrid[step // 2:info.height:step, step // 2:info.width:step]
    pix = np.stack([uu.ravel(), vv.ravel()], axis=1).astype(np.float64)
    rays = cv2.undistortPoints(pix.reshape(-1, 1, 2), K, np.array(info.d)).reshape(-1, 2)
    rng = np.random.default_rng(0)

    frames = []
    try:
        for k, (yaw_deg, pitch_deg) in enumerate(args.poses):
            guard.check_mode()
            client.RotateHeadWithTime(float(np.radians(pitch_deg)), float(np.radians(yaw_deg)), 800)
            spin(0.8 + args.settle)
            yaws, pitches, depths = [], [], []
            t_end = time.time() + 0.6
            while time.time() < t_end:
                latest.pop("depth", None)
                while "depth" not in latest and time.time() < t_end + 1.0:
                    rclpy.spin_once(node, timeout_sec=0.02)
                js = latest["js"]
                q = dict(zip(js.name, js.position))
                yaws.append(q["aahead_yaw_joint"])
                pitches.append(q["aahead_pitch_joint"])
                m = latest["depth"]
                depths.append(np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)[vv, uu].ravel().astype(float) / 1000)
            guard.check_head(np.radians(yaw_deg), np.radians(pitch_deg), float(np.mean(yaws)), float(np.mean(pitches)))
            if np.ptp(yaws) > 0.005 or np.ptp(pitches) > 0.005:
                print(f"pose {k + 1}: head still moving, skipped")
                continue
            z = np.median(np.array(depths), axis=0)
            ok = (z > args.min_range) & (z < args.max_range)
            pts = np.c_[rays[ok] * z[ok, None], z[ok]]
            frame = {"index": k, "cmd_deg": [yaw_deg, pitch_deg], "yaw": float(np.mean(yaws)), "pitch": float(np.mean(pitches)),
                     "fk_plane": fk.ground_plane(q)}
            T0 = chain.T_trunk_optical(frame["yaw"], frame["pitch"], np.eye(4))
            n_guess = T0[:3, :3].T @ frame["fk_plane"][0]
            fit = fit_floor_plane(pts, n_guess, rng) if len(pts) > 200 else None
            if fit is None or fit[2] < args.min_floor_fraction:
                print(f"pose {k + 1}: floor not found (fraction {0 if fit is None else fit[2]:.2f}), skipped")
                continue
            frame["cam_plane"] = (fit[0], fit[1])
            frame["floor_fraction"] = fit[2]
            frames.append(frame)
            print(f"pose {k + 1}/{len(args.poses)}: yaw {np.degrees(frame['yaw']):+.1f} pitch {np.degrees(frame['pitch']):+.1f}"
                  f"  floor {100 * fit[2]:.0f}% of points")
    except SafetyStop as exc:
        sys.exit(f"STOPPED, nothing saved: {exc}")
    finally:
        client.RotateHeadWithTime(0.0, 0.0, 800)
    with open(os.path.join(out_dir, "frames.json"), "w") as f:
        json.dump([{**fr, "fk_plane": [fr["fk_plane"][0].tolist(), fr["fk_plane"][1]],
                    "cam_plane": [fr["cam_plane"][0].tolist(), fr["cam_plane"][1]]} for fr in frames], f, indent=1)
    return frames


def load_frames(path):
    frames = json.load(open(path))
    for fr in frames:
        fr["fk_plane"] = (np.array(fr["fk_plane"][0]), fr["fk_plane"][1])
        fr["cam_plane"] = (np.array(fr["cam_plane"][0]), fr["cam_plane"][1])
    return frames


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", help="lwm_tf URDF (default: the installed or source-tree T1_23dof_full_hal.urdf)")
    ap.add_argument("--correction-file", default=DEFAULT_CORRECTION_FILE,
                    help="where lwm_tf reads the camera correction from at launch")
    ap.add_argument("--accept-jump", action="store_true",
                    help="overwrite even if the correction changed by more than 1 deg / 2 cm since the saved one")
    ap.add_argument("--no-save", action="store_true", help="only report, do not write the correction file")
    ap.add_argument("--booster-urdf", default=BOOSTER_URDF, help="Booster full-body URDF for leg kinematics")
    ap.add_argument("--robot", default=socket.gethostname(), help="name used in the output folder")
    ap.add_argument("--out", default=os.path.expanduser("~/camera_ground_check"))
    ap.add_argument("--replay", help="re-analyse a saved frames.json instead of moving the robot")
    ap.add_argument("--depth-topic", default="/boostercamera/head/depth")
    ap.add_argument("--info-topic", default="/boostercamera/head/rgb/camera_info")
    ap.add_argument("--settle", type=float, default=1.2)
    ap.add_argument("--min-range", type=float, default=0.4)
    ap.add_argument("--max-range", type=float, default=4.0)
    ap.add_argument("--min-floor-fraction", type=float, default=0.25)
    ap.add_argument("--compare", action="append", default=[], metavar="NAME:ROLL,PITCH,YAW,X,Y,Z",
                    help="also score another camera_link_joint correction (deg, m) on the same data, "
                         "e.g. a Booster calibration result converted to our chain")
    ap.add_argument("--tilt-limit-deg", type=float, default=0.5)
    ap.add_argument("--height-limit-cm", type=float, default=2.0)
    args = ap.parse_args()
    args.poses = DEFAULT_POSES_DEG

    args.urdf = args.urdf or default_urdf()
    chain = OurHeadChain(args.urdf)
    out_dir = os.path.join(args.out, f"{args.robot}_{datetime.now():%Y%m%d_%H%M%S}")
    os.makedirs(out_dir, exist_ok=True)
    frames = load_frames(args.replay) if args.replay else collect(args, chain, LegFK(args.booster_urdf), out_dir)
    if len(frames) < 6:
        sys.exit(f"Only {len(frames)} usable poses (need 6). Check that the camera sees open field.")

    fit_set, test_set = frames[0::2], frames[1::2]

    def fit(subset):
        res = least_squares(lambda p: np.concatenate([plane_residual(f, chain, delta_from(p)) * [1, 1, 5] for f in subset]),
                            np.zeros(3), loss="soft_l1", f_scale=0.01)
        return res.x

    p_half = fit(fit_set)
    p_all = fit(frames)
    before = summarise(*errors(test_set, chain, np.eye(4)))
    after = summarise(*errors(test_set, chain, delta_from(p_half)))
    p_other = fit(test_set)
    stable = np.degrees(np.abs(p_half[:2] - p_other[:2])).max()

    delta = delta_from(p_all)
    corr = {"roll_deg": float(np.degrees(p_all[0])), "pitch_deg": float(np.degrees(p_all[1])), "height_cm": float(100 * p_all[2])}
    off_limits = (max(abs(corr["roll_deg"]), abs(corr["pitch_deg"])) > args.tilt_limit_deg
                  or abs(corr["height_cm"]) > args.height_limit_cm)
    # A correction is only trusted when both halves agree and it helps on the half it was not fitted on.
    reliable = stable <= 0.5 and after["tilt_rms_deg"] <= before["tilt_rms_deg"] + 0.05
    if not reliable:
        verdict = "UNRELIABLE - not saved; check that the robot stands still on open, flat field and rerun"
    elif off_limits:
        verdict = "CORRECTED - camera mount was off the URDF by more than the limits"
    else:
        verdict = "PASS - camera mount within limits (small correction still applied)"
    correction_yaml = {
        "robot": args.robot,
        "measured_at": datetime.now().isoformat(timespec="seconds"),
        "urdf": os.path.abspath(args.urdf),
        "report": os.path.join(out_dir, "report.json"),
        "camera_link_joint_correction": {
            "roll_deg": round(corr["roll_deg"], 3), "pitch_deg": round(corr["pitch_deg"], 3), "yaw_deg": 0.0,
            "x_m": 0.0, "y_m": 0.0, "z_m": round(corr["height_cm"] / 100, 4),
        },
    }

    report = {"robot": args.robot, "time": datetime.now().isoformat(timespec="seconds"), "urdf": os.path.abspath(args.urdf),
              "poses_used": len(frames), "correction": corr, "half_split_disagreement_deg": float(stable),
              "test_half_before": before, "test_half_after": after, "verdict": verdict}
    with open(os.path.join(out_dir, "report.json"), "w") as f:
        json.dump(report, f, indent=2)

    print("\n================ camera ground check ================")
    print(f"robot {args.robot}, {len(frames)} poses ({len(fit_set)} fit / {len(test_set)} test)")
    print(f"measured correction: roll {corr['roll_deg']:+.2f} deg, pitch {corr['pitch_deg']:+.2f} deg, height {corr['height_cm']:+.1f} cm"
          f"   (halves agree within {stable:.2f} deg)")
    print("held-out poses             before      after")
    print(f"  floor tilt rms (deg)     {before['tilt_rms_deg']:6.2f}     {after['tilt_rms_deg']:6.2f}")
    print(f"  floor height rms (cm)    {before['height_rms_cm']:6.1f}     {after['height_rms_cm']:6.1f}")
    previous = None
    if os.path.isfile(args.correction_file):
        import yaml
        previous = (yaml.safe_load(open(args.correction_file)) or {}).get("camera_link_joint_correction")
    if args.compare or previous:
        print("all poses, alternative calibrations:")
        rows = [("URDF without correction", np.eye(4)), ("this check's correction", delta)]
        if previous:
            v = [previous.get(k, 0.0) for k in ("roll_deg", "pitch_deg", "yaw_deg", "x_m", "y_m", "z_m")]
            rows.append(("previously saved correction", tf(v[3:6], np.radians(v[:3]))))
        for item in args.compare:
            name, vals = item.split(":")
            v = [float(x) for x in vals.split(",")]
            rows.append((name, tf(v[3:6], np.radians(v[:3]))))
        report["comparison_all_poses"] = {}
        for name, D in rows:
            s = summarise(*errors(frames, chain, D))
            report["comparison_all_poses"][name] = s
            print(f"  {name:28s} floor tilt rms {s['tilt_rms_deg']:5.2f} deg, height rms {s['height_rms_cm']:5.1f} cm")
        with open(os.path.join(out_dir, "report.json"), "w") as f:
            json.dump(report, f, indent=2)
    print(f"verdict: {verdict}")
    print(f"report: {out_dir}/report.json")
    if reliable and not args.no_save:
        try:
            write_correction(args.correction_file, correction_yaml, source="camera_ground_check.py", accept_jump=args.accept_jump)
        except ValueError as exc:
            sys.exit(f"NOT SAVED: {exc}")
        print(f"saved correction to {args.correction_file}; restart the robot stack to apply it")
    elif not reliable:
        sys.exit(2)


if __name__ == "__main__":
    main()
