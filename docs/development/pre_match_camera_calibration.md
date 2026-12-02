# Pre-match camera calibration

Run this on every robot before a match. It runs on the robot itself, is
deployed with `lwm_tf`, needs no calibration board, and does not change the
URDF.

```bash
# on the robot (ssh booster@<robot>), standing in walking mode on the halfway/touchline crossing,
# only the vision node running (ros2 launch vision vision_node.launch.py), not the match stack:
ros2 run lwm_tf camera_calibration check  --field-name Incheon2026     # 1. line detection looks right?
ros2 run lwm_tf camera_calibration field  --field-name Incheon2026     # 2. sweep, fit, save
# 3. restart the robot stack; lwm_tf logs "applied camera correction"
```

Modes: `field` (main method, below), `check` (detection preview), `ground` (quick
floor check, no known spot), `selftest` (solver check, no motion). The field
must always be named, with `--field-name NAME`, `--field-name active` for the
deployed `infolib.yaml`, or `--field PATH`; a wrong field model would bias the
result silently. `scripts/match/camera_calibration.sh <robot-ip> <mode> ...`
runs the same command over SSH from a laptop and copies the `check` image back.

## Safety

- **The sweep stops**, returns the head to centre and saves nothing in any of
  these cases:
  - the robot leaves walking mode;
  - the trunk tilts more than 10° from its start attitude;
  - IMU messages stop;
  - the head ends up more than 4° from the commanded pose, for example because
    another node moves it.
- **A correction beyond ±2° or ±5 cm is never written.** The file is written
  atomically, as a temporary file followed by a rename.
- **A large change is not overwritten automatically.** If the result differs
  from the saved correction by more than 1° or 2 cm, it is not saved. The mount
  rarely moves unless the robot was hit, so a person should check it first.
  `--accept-jump` overwrites after that check.
- **A bad correction file never stops the robot.** At launch, a missing,
  unreadable, malformed or out-of-range file falls back to the URDF camera
  mount, with an `[ERROR] lwm_tf: IGNORED camera correction` log line.
- **Switching it off:** start the stack with `camera_correction_file:=none`, or
  delete `~/.humanoid/camera_correction.yaml` and restart the stack. The URDF
  camera mount is then used.

## Floor check (`ground` mode)

What it does:

The head camera mount differs a little between robots and after knocks. Our URDF
(`src/local_wm/lwm_tf/urdf/T1_23dof_full_hal.urdf`) only has the nominal mount.
By geometry, a pitch error of 0.5° shifts a ball at 3 m by about 2.6 cm, and
an error of 5° shifts it by about 26 cm.

The check uses the field as the reference:

1. The robot stands still on the floor. The **leg joint angles** and the Booster
   full-body URDF give where the floor is relative to `Trunk`. This does not use
   the camera.
2. The **depth camera** sees the same floor. A plane is fitted to it with RANSAC.
3. If the camera mount in the URDF is right, both planes coincide for every head
   pose. The mismatch over 12 head poses gives the camera **roll, pitch and
   height** error.

Six poses fit the correction. The other six report the error before and after
it, so the before/after numbers come from data the fit did not see.

The result is saved on the robot in `~/.humanoid/camera_correction.yaml`. At
launch, `lwm_tf/launch/tf_tree.launch.py` composes it onto `camera_link_joint`
before passing the URDF to `robot_state_publisher`. If the file is missing, the
URDF is used unchanged. Simulation (`sim_robot_id != 0`) never applies it. The
launch prints which of the two happened.

Camera **yaw** and the **lateral offset** do not change how the floor looks.
They are not measured and stay as in the URDF.

## Procedure

1. Put the robot on the field in walking mode (standing). Leave open, flat floor
   in front of it and keep people out of the first 3 m.
2. On the robot:

   ```bash
   ros2 run lwm_tf camera_calibration ground
   ```

   The head sweeps yaw ±30° and pitch 15–46°, then returns to centre. The script
   refuses to move the head unless the robot is in walking mode.
3. Read the verdict:
   - `PASS`: the mount is within 0.5° and 2 cm of the URDF. The small correction
     is still saved.
   - `CORRECTED`: the mount was further off. The correction is saved.
   - `UNRELIABLE`: the two halves disagree, or the fit does not help on the
     held-out half. Nothing is saved and the exit code is 2. Check that the
     robot stood still on open floor, then rerun.
4. Restart the robot stack to apply the correction.

Use `--no-save` to only measure. Use `--compare NAME:roll,pitch,yaw,x,y,z`
(degrees and metres, as a `camera_link_joint` correction) to score another
calibration on the same data. A previously saved correction is always scored as
well. The full report is kept under `~/camera_ground_check/` on the robot.

## Field-line calibration from a known spot

This is the more accurate method, and it also gives an error in cm on the
field. Use it when the field is free.

```bash
ros2 run lwm_tf camera_calibration check --field-name RoboticsLabGeminiNoord   # first: check line detection
ros2 run lwm_tf camera_calibration field --field-name RoboticsLabGeminiNoord   # lab field
ros2 run lwm_tf camera_calibration field --field-name Incheon2026              # competition field
```

`check` grabs one image with the head at 28° down and saves it as
`~/camera_field_calibration/check_lines.png`. The laptop wrapper copies it back. The detected line pixels are marked in magenta. Check that the
lines are covered and that nothing else is, such as walls, robots or bright
spots, before running the calibration.

1. Stand the robot in walking mode where the halfway line meets a touchline.
   Centre the feet on the line crossing and face into the field. Use
   `--spot X,Y,HEADING_DEG` for any other known spot, in field coordinates with
   the origin at the centre spot.
2. The head sweeps 21 poses (yaw ±60°, pitch 12–44°). In each image the white
   pixels on the green field are taken as line pixels.
   If our vision node is running (`ros2 launch vision vision_node.launch.py`),
   its detected crosses (L/T/X crossings and penalty points, from
   `/perception/observations`) are used too. Start **only** the vision node,
   not the match stack, because the behaviour would fight the calibration
   over the head. Crosses use the detection box centre, which for L/T shapes
   is a few cm off the true crossing. They therefore get a wider tolerance and
   about 20% of the total weight: they pin down association and heading, and
   the line pixels give the precision. The report adds the median cross error
   (cm) before and after. Without the vision node, lines alone are used.
3. Each line pixel ray is intersected with the floor (from leg kinematics) and
   placed on the field using the robot pose. Its distance to the nearest line
   of `config/fields/<name>.yaml` (outline, halfway line, centre circle, penalty
   and goal areas, corner arcs, marks) is the residual, with a robust loss.
4. The solver fits these together:
   - the camera roll, pitch and height;
   - a floor-model roll and pitch, about the feet, which absorbs errors of the
     leg-kinematics floor;
   - the robot pose (x, y, heading).

   The floor term does not turn with the head and the camera term does, so the
   head sweep separates them. Without the floor term, a 0.8° floor error biases
   the camera pitch by about 1.2° (self-test). Only the camera part is saved.

   Camera yaw cannot be told apart from the robot heading. It stays as in the
   URDF, and the fitted heading is reported.

   The point-to-line cost has local minima. The solver therefore runs coarse to
   fine (robust scale 0.3 → 0.12 → 0.05 m) from 9 camera/floor pitch starts and
   keeps the lowest cost.

The before/after numbers come from held-out poses. Half the poses fit the
correction. On the other half the robot pose and floor term are refitted
with the URDF mount and with the corrected mount, and the mean distance from line pixels to the
field model is compared. This is a field-space error, independent of the
floor check.

The correction is saved only when all of these hold:

- the two halves agree within 0.5° and 2 cm;
- the correction does not worsen the held-out error;
- the fitted robot position is within 25 cm of the spot.

Overlay images, with the field model drawn using the URDF mount in red and the
corrected mount in green, are saved with the report under
`~/camera_field_calibration/` on the robot.

`ros2 run lwm_tf camera_calibration selftest` checks the solver
on synthetic data without a robot. It injects camera roll +0.6°, pitch −1.5°,
height +2 cm, floor roll +0.8°, pitch −0.7°, and a robot offset of 3 cm and 2°.
It also adds crosses with 4 cm box-centre noise and one false detection. It
recovers everything to within 0.04° and 3 mm, in about 40 s on a laptop. The
median cross error drops from 25 cm to 4.7 cm, which is the injected box noise. The image line extraction has **not** been tested on real images yet.

### How this compares with other RoboCup teams

| Team | Method |
| --- | --- |
| B-Human | Goal-area lines. The cost uses only angles and line spacings, so no robot pose is needed. Fits camera roll/tilt and body roll/tilt with Gauss–Newton. |
| Nao Devils | All lines over 14 head poses. Fits the same four angles with a grid search. Accepts the result below 2°. |
| HULKs | Centre circle and goal box. Fits camera and robot rotations with Levenberg–Marquardt. |
| Booster `offset` mode | Detected crosses at a fixed spot. Fits a rotation. |

Like these teams, we fit rotations from field lines over many head poses,
including the body/floor term. Unlike them, we use absolute field positions
and solve for the robot pose. That uses every line and gives an error in cm
on the field, at the cost of standing on a known spot. None of these teams
publishes before/after field-distance errors. B-Human's documentation
verifies the result by checking that projected lines stay aligned while the
head moves.

## Validation on robot .24 (2026-11-24)

Three runs gave roll +0.52 to +0.56°, pitch +0.46 to +0.47° and height +2.6 to
+2.7 cm. Scored on the same 12 poses:

| Camera parameters | Floor tilt RMS | Floor height RMS |
| --- | ---: | ---: |
| URDF without correction | 0.69° | 2.2 cm |
| Ground-check correction | 0.50° | 0.7 cm |
| Booster hand-eye tool result | 4.74° | 7.1 cm |
| Booster URDF default | 7.60° | 2.4 cm |

Both columns measure agreement with the leg-kinematics floor, which is the
method's own reference. They are not measured object-position errors.

On the held-out poses, the correction reduced the floor tilt from 0.62° to
0.43° and the height error from 2.2 cm to 0.6 cm. About 0.4° remains after
correcting.

An independent ball test compared only the URDF with the Booster result. The
ball centre is 0.11 m above the floor. With the URDF it came out at 0.115 m
(ball at 2.1 m) and 0.095 m (ball at 4.0 m). With the Booster result it came
out 0.22 m and 0.44 m below the floor. The ground-check correction would move
these heights by about 1 cm, so this test cannot tell it apart from the URDF.

### What this does and does not show

| Claim | Status | Evidence |
| --- | --- | --- |
| The measurement is repeatable | Shown | 3 runs within 0.05° and 1 mm |
| It detects camera errors of a few degrees | Shown | Booster result: 4.7° floor tilt; the independent ball test puts the ball 22–44 cm under the floor |
| The correction is consistent across head poses | Shown | Fitted on 6 poses, it lowers the error on the other 6 |
| The 0.5° / 2.6 cm correction on .24 is real and improves detection | **Not shown** | It is the same size as the reference error (leg kinematics, sole model): about 0.4° remains after correcting. The ball test cannot resolve 1 cm, and the output of our vision pipeline was not tested |
| Yaw and lateral offset | Not covered | They do not change the floor |

So the check reliably catches mount errors of a few degrees. Before relying on
corrections of about 0.5° in a match, validate them against ground truth. The
best option is lab motion capture of the head-camera pose, which tests the
correction and the leg-kinematics reference at the same time. The alternative
is balls on known field markings with the robot on a known spot, comparing our
vision pipeline output before and after the correction.

The launch-time correction was checked against the model the script measures
with. Both give the same `Trunk → camera_color_optical_frame` transform within
3e-7 over 9 head poses. The launch was also run on the robot in an isolated ROS
domain, once with the correction file and once without.

## Why not the other methods

- **Booster auto hand-eye tool** (`/opt/booster/BoosterAutoHandeyeCalib`): it
  ran fine but made the camera 5° too steep (table above). It fixes the board
  pose from the first frame using its own nominal camera pose, which is already
  8° off in the Booster URDF. Our stack also does not read its output,
  `/opt/booster/vision.yaml`.
- **Board hand-eye with our own solver:** on a 2-DoF head the unknown board pose
  absorbs most of the pitch error. Estimates swung between −4° and +1°.
- **Calibrating on the stand in damping mode, moving the head by hand:** gear
  backlash under gravity shifts the pitch reading by several degrees. Also,
  `RotateHeadWithTime` only works in walking mode.

## Files

All in `src/local_wm/lwm_tf/`, built and deployed with the package:

- `calibration/camera_calibration`: robot entry point (`ros2 run lwm_tf camera_calibration`). It sets up
  ROS, the Booster interfaces and this workspace, then runs the mode with the Booster SDK Python
  (`/opt/booster/BoosterAutoHandeyeCalib/.../handeye_calib/bin/python`).
- `calibration/camera_field_calibration.py`: field-line + cross calibration, `check` and `selftest`.
- `calibration/camera_ground_check.py`: floor check.
- `calibration/calib_common.py`: shared transforms, head-camera chain, leg kinematics, default
  URDF/field lookup, the sweep guard and the atomic correction writer.
- `launch/camera_correction.py` + `launch/tf_tree.launch.py`: apply the correction at launch, or
  fall back to the URDF.
- `test/python/`: unit tests for the launch-side correction and the calibration safety code.

`scripts/match/camera_calibration.sh` is an optional laptop shortcut that runs the robot command over SSH.
