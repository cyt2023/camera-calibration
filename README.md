# camera-calibration

Pre-match calibration of the head camera (Intel RealSense D455) of the Booster T1 humanoid,
developed for the Tech United RoboCup humanoid software.

It answers one question before every match: **is the camera mounted the way our URDF says, and if
not, by how much is it off?** The robot runs it on its own in about two minutes. It needs no
calibration board and no laptop, and it never edits the URDF. The measured correction is applied
on top of the URDF when the robot stack starts.

```bash
# on the robot, standing in walking mode on the halfway-line / touchline crossing:
ros2 run lwm_tf camera_calibration check --field-name Incheon2026   # 1. does line detection look right?
ros2 run lwm_tf camera_calibration field --field-name Incheon2026   # 2. sweep, fit, save
# 3. restart the robot stack: lwm_tf logs "applied camera correction"
```

---

## Contents

1. [Why calibrate](#why-calibrate)
2. [How it works](#how-it-works)
3. [System overview](#system-overview)
4. [Calibration run, step by step](#calibration-run-step-by-step)
5. [What is estimated](#what-is-estimated)
6. [Code structure](#code-structure)
7. [Usage](#usage)
8. [Output](#output)
9. [Safety](#safety)
10. [Status and validation](#status-and-validation)
11. [Comparison with other RoboCup teams](#comparison-with-other-robocup-teams)
12. [Limitations and next steps](#limitations-and-next-steps)
13. [Integration into the humanoid workspace](#integration-into-the-humanoid-workspace)

---

## Why calibrate

Everything the robot sees is converted from camera coordinates into robot coordinates through the
camera mount in the URDF (`camera_link_joint`). That mount is a nominal CAD value. The real mount
differs per robot and can change after falls. A small angle error grows with distance:

| Camera pitch error | Ball position error at 3 m | at 5 m |
| ---: | ---: | ---: |
| 0.5° | 2.6 cm | 4.4 cm |
| 2° | 10 cm | 17 cm |
| 5° | 26 cm | 44 cm |

## How it works

The field itself is the reference. Its line layout is known exactly from `config/fields/<name>.yaml`.

1. The robot stands on a known spot and looks around.
2. Every white line pixel in the image defines a viewing ray. The ray is intersected with the floor
   and placed on the field.
3. **If the camera mount is right, every line pixel lands on a painted line, from every head pose.**
   If the mount is off, the projected lines drift away from the real ones, and differently for each
   head pose.
4. A least-squares solver finds the mount correction that brings all line pixels back onto the field
   lines. The field crosses detected by our vision model (L/T/X crossings, penalty points) are used
   as well.

```mermaid
flowchart LR
    A["Image<br/>white line pixels<br/>+ detected crosses"] --> B["Viewing rays<br/>(camera intrinsics)"]
    B --> C["Intersect with the floor<br/>(head angles + URDF chain<br/>+ leg kinematics)"]
    C --> D["Place on the field<br/>(robot pose x, y, heading)"]
    D --> E{"Distance to the<br/>nearest field line / cross"}
    E -->|"least squares over<br/>21 head poses"| F["Camera correction<br/>roll, pitch, height"]
    F -. "update and repeat" .-> C
```

## System overview

The calibration runs entirely on the robot. Its only output is a small correction file, which the
existing `lwm_tf` launch applies to the TF tree. Every downstream consumer of the camera TF, such as
vision and the local world model, then uses the corrected mount without code changes.

```mermaid
flowchart TB
    subgraph robot["Booster T1 (on the robot)"]
        direction TB
        subgraph calib["ros2 run lwm_tf camera_calibration"]
            entry["camera_calibration<br/>(entry script: env setup, mode select)"]
            field["camera_field_calibration.py<br/>field / check / selftest"]
            ground["camera_ground_check.py<br/>ground"]
            common["calib_common.py<br/>geometry · leg kinematics · SweepGuard · writer"]
            entry --> field & ground
            field --> common
            ground --> common
        end

        sdk["Booster SDK<br/>head motion · mode · IMU"]
        cam["RealSense D455<br/>RGB · depth · camera_info"]
        js["/joint_states<br/>head + leg angles"]
        vis["vision node (optional)<br/>/perception/observations<br/>detected crosses"]

        sdk <--> field
        cam --> field
        js --> field
        vis --> field

        file[("~/.humanoid/<br/>camera_correction.yaml")]
        report[("~/camera_field_calibration/<br/>report · overlays · images")]
        field --> file
        field --> report

        subgraph stack["robot stack start"]
            launch["lwm_tf tf_tree.launch.py<br/>+ camera_correction.py"]
            rsp["robot_state_publisher"]
            tf["/tf: Trunk → camera_color_optical_frame"]
            launch --> rsp --> tf
        end
        urdf["T1_23dof_full_hal.urdf<br/>(never modified)"] --> launch
        file --> launch
        tf --> consumers["vision · local world model · behaviour"]
    end

    laptop["laptop (optional)<br/>scripts/match/camera_calibration.sh"] -. ssh .-> entry
```

## Calibration run, step by step

```mermaid
flowchart TD
    start(["ros2 run lwm_tf camera_calibration field --field-name NAME"]) --> pre{"walking mode?<br/>field named?<br/>camera + joints<br/>publishing?"}
    pre -- no --> stop1(["refuse to start"])
    pre -- yes --> sweep

    subgraph sweep["Head sweep: 21 poses (yaw -60..60°, pitch 12 / 28 / 44°)"]
        direction TB
        g1{"SweepGuard: still walking,<br/>trunk tilt < 10°,<br/>IMU alive?"} -- ok --> move["move head, wait to settle"]
        move --> g2{"head at commanded pose<br/>(within 4°)?"}
        g2 -- ok --> grab["save image + head angles<br/>+ leg-kinematics floor<br/>+ detected crosses"]
        grab --> g1
    end
    g1 -- fail --> abort(["STOP: head to centre,<br/>nothing saved"])
    g2 -- fail --> abort

    sweep --> extract["extract line pixels (≤1500 per image)<br/>→ viewing rays"]
    extract --> solve["solve: global multi-start on all poses<br/>coarse-to-fine robust loss 0.3 → 0.12 → 0.05 m"]
    solve --> holdout["held-out check:<br/>fit on half the poses, compare on the other half<br/>URDF mount vs corrected mount"]
    holdout --> gate{"halves agree (≤0.5°, ≤2 cm)<br/>and error not worse<br/>and robot within 25 cm of the spot<br/>and correction within ±3° / ±5 cm?"}
    gate -- no --> nosave(["UNRELIABLE / NOT SAVED<br/>report and overlays kept"])
    gate -- yes --> save(["write camera_correction.yaml (atomic)<br/>restart the stack to apply"])
```

## What is estimated

The solver works with this chain of transforms. The correction sits right after `camera_link_joint`,
which is the URDF joint that holds the camera mount.

```mermaid
flowchart LR
    subgraph head["camera chain (our URDF)"]
        T["Trunk"] -->|"head_yaw<br/>(measured)"| H1["H1"] -->|"head_pitch<br/>(measured)"| H2["H2"] --> HP["HeadPoint"]
        HP -->|"camera_link_joint<br/><b>+ correction</b>"| CL["camera_link"] -->|"RealSense<br/>factory offset"| OPT["camera_color<br/>optical frame"]
    end
    subgraph floor["floor (Booster full-body URDF)"]
        T -->|"leg joints<br/>(measured)"| S["soles"] -->|"<b>+ floor-model<br/>roll, pitch</b>"| G["floor plane G"]
    end
    G -->|"<b>robot pose<br/>x, y, heading</b>"| F["field frame<br/>(config/fields)"]
```

| Unknown | Saved? | Why |
| --- | --- | --- |
| Camera roll, pitch | **yes** | The mount error this tool is for |
| Camera height (dz) | yes | Part of the mount; it also absorbs small leg-model height errors |
| Floor-model roll, pitch | no | Leg kinematics is imperfect (compliance, sole model). It does not rotate with the head, unlike the camera, so the head sweep separates the two. Without this term a 0.8° floor error would bias the camera pitch by about 1.2°. |
| Robot x, y, heading | no | Placement is never exact; solving for it keeps placement errors out of the camera estimate |
| Camera yaw | not estimated | It cannot be told apart from the robot heading. Other teams leave it out too. |

## Code structure

```mermaid
classDiagram
    direction LR
    class camera_calibration {
        <<bash entry point>>
        modes: field | check | ground | selftest
        sources ROS, Booster interfaces, workspace
        runs Booster SDK Python
    }
    class camera_field_calibration_py {
        load_field() field_line_points() field_markers()
        rays_to_field() T_G_optical()
        Problem: residuals() fit() score()
        run_solver() collect() check_lines()
        selftest() main()
    }
    class camera_ground_check_py {
        fit_floor_plane()  plane_residual()
        collect()  main()
    }
    class calib_common_py {
        OurHeadChain  LegFK
        SweepGuard  SafetyStop
        write_correction()
        default_urdf()  default_field()
    }
    class camera_correction_py {
        <<launch side>>
        load_correction()  limits ±3° / ±5 cm
        apply_camera_correction()
        corrected_robot_description()  fallback to URDF
    }
    class tf_tree_launch_py {
        <<launch>>
        robot_state_publisher
    }
    camera_calibration --> camera_field_calibration_py
    camera_calibration --> camera_ground_check_py
    camera_field_calibration_py --> calib_common_py
    camera_ground_check_py --> calib_common_py
    calib_common_py ..> camera_correction_py : writes the file it reads
    tf_tree_launch_py --> camera_correction_py
```

```
src/local_wm/lwm_tf/
├── calibration/
│   ├── camera_calibration            # robot entry point: ros2 run lwm_tf camera_calibration <mode>
│   ├── camera_field_calibration.py   # main method: field lines + crosses (field / check / selftest)
│   ├── camera_ground_check.py        # quick floor check (ground)
│   └── calib_common.py               # shared geometry, leg kinematics, safety, atomic writer, paths
├── launch/
│   ├── camera_correction.py          # read + validate + apply the correction, fallback to URDF
│   └── tf_tree.launch.py             # applies it before robot_state_publisher (real robot only)
└── test/python/
    ├── test_camera_correction.py     # launch-side correction, limits, fallback
    └── test_calibration_safety.py    # atomic writer, limits, SweepGuard stop conditions
scripts/match/camera_calibration.sh   # optional laptop shortcut over SSH
docs/development/pre_match_camera_calibration.md   # full documentation
```

## Usage

Preconditions:

- The robot stands in **walking mode** on the halfway-line / touchline crossing, feet centred on the
  crossing, facing into the field.
- Only the vision node runs (`ros2 launch vision vision_node.launch.py`), so that the detected crosses
  are used. **Do not run the match stack**: its behaviour would fight the calibration over the head.
- People stay out of the first 3 m of the field in front of the robot.

| Command | What it does | Time |
| --- | --- | --- |
| `camera_calibration check --field-name NAME` | One image with the detected line pixels marked in magenta | ~5 s |
| `camera_calibration field --field-name NAME` | Full calibration: sweep, fit, report, save | ~2 min (to be measured on the robot) |
| `camera_calibration field --field-name NAME --no-save` | Same, without writing the correction | ~2 min |
| `camera_calibration ground` | Floor-only check (roll, pitch, height), no known spot needed | ~1 min |
| `camera_calibration selftest` | Solver check on synthetic data, no robot motion | ~40 s (laptop) |

All commands start with `ros2 run lwm_tf`. `NAME` is a file in `config/fields/` (`Incheon2026`,
`RoboticsLabGeminiNoord`, …) or `active` for the deployed `infolib.yaml`.

Other options for `field`:

| Option | Effect |
| --- | --- |
| `--spot X,Y,HEADING_DEG` | Use a different known spot |
| `--replay DIR` | Re-analyse a saved run |
| `--no-floor-model` | Drop the floor-model term |
| `--min-marker-conf` | Confidence threshold for detected crosses |

From a laptop, the same commands run over SSH:

```bash
scripts/match/camera_calibration.sh 10.0.0.24 check --field-name Incheon2026   # also copies the image back
scripts/match/camera_calibration.sh 10.0.0.24 field --field-name Incheon2026
```

## Output

```
================ camera field calibration ================
robot <host>, 21 poses, 28914 line pixels, 64 detected crosses, field Incheon2026.yaml
robot pose on field: x +0.031 m, y -4.476 m, heading +91.8 deg   (3.2 cm from the spot)
measured correction: roll +0.52 deg, pitch +0.46 deg, height +2.6 cm   (halves agree within 0.15 deg / 0.3 cm)
floor model (leg kinematics) offset: roll +0.40 deg, pitch -0.30 deg (not saved)
held-out poses: field-line pixel distance to the field model
  URDF mount          mean   4.1 cm   median   2.9 cm   crosses: median  12.0 cm (n=30)
  corrected mount     mean   2.2 cm   median   1.4 cm   crosses: median   5.1 cm (n=30)
verdict: RELIABLE - correction saved
```

*(Illustrative layout, not a real run yet.)*

Files:

- `~/.humanoid/camera_correction.yaml`: the correction read by `lwm_tf` at launch.
- `~/camera_field_calibration/<robot>_<time>/`:
  - `report.json`: all numbers;
  - `overlay_*.png`: the field model drawn with the URDF mount in red and the corrected mount in
    green;
  - the raw images and `frames.json`, which `--replay` uses.

## Safety

| Risk | Protection |
| --- | --- |
| Robot falls or is pushed during the sweep | Before each pose the sweep checks for walking mode, trunk tilt within 10° and a live IMU. Otherwise it stops, returns the head to centre and saves nothing. |
| Another node (e.g. match behaviour) moves the head | The head must reach the commanded pose within 4°; otherwise the sweep stops |
| Wrong field model | The field must be named explicitly; the program never guesses |
| Bad fit saved | Saved only if the two halves agree, the held-out error does not get worse, and the robot pose is within 25 cm of the spot |
| Absurd correction | Values beyond ±3° or ±5 cm are refused by the writer and again by the launch |
| Half-written file (power loss) | The file is written atomically: temporary file, fsync, rename |
| Corrupt or invalid file at match time | The launch **falls back to the URDF** and logs `[ERROR] lwm_tf: IGNORED camera correction …`. The robot stack always starts. |
| Simulation | The correction is applied only on the real robot (`sim_robot_id == 0`) |

## Status and validation

| Part | Status |
| --- | --- |
| Launch-side correction and fallback | 9 unit tests pass. Verified on robot .24 in an isolated ROS domain, with and without a correction file. |
| Safety code (writer, limits, SweepGuard) | 4 unit tests pass, with a simulated robot |
| Field-line solver | The self-test injects camera roll +0.6°, pitch −1.5°, height +2 cm, floor roll +0.8°, pitch −0.7°, a robot pose offset of 3 cm / 2°, and biased and false crosses. It recovers everything to within 0.04° and 3 mm. |
| Floor check (`ground`) on a real robot | 3 runs on robot .24 agree within 0.05° and 1 mm (roll +0.5°, pitch +0.5°, height +2.6 cm) |
| Field-line calibration on a real robot | **Not yet run.** Line detection thresholds, runtime on the robot and cross reception are unverified. |
| Effect on real detections | **Not yet shown.** It needs a field test with known ball positions or motion capture. |

Two independent checks already rejected Booster's own hand-eye calibration result:

- **Floor tilt:** 4.7°, against 0.7° for our URDF.
- **Ball on the floor:** with Booster's result the ball's centre came out 22–44 cm under the floor.

## Comparison with other RoboCup teams

| Team | Reference | Estimated | Optimiser |
| --- | --- | --- | --- |
| B-Human | Goal-area lines (angles, spacing) | Camera roll/tilt + body roll/tilt | Gauss-Newton |
| Nao Devils | All lines (should be at 90°), 14 head poses | Camera + body roll/tilt | Grid search; accepts below 2° |
| HULKs | Centre circle, goal box | Camera and robot rotations | Levenberg-Marquardt |
| Bit-Bots, rUNSWift, NUbots | Field lines, visually | Camera + IMU offsets | Manual sliders |
| Booster (`offset` mode) | Detected crosses at a fixed spot | Head rotation | Ceres |
| **This tool** | **All line pixels + detected crosses, absolute field positions** | **Camera roll/pitch/height + floor roll/pitch + robot pose** | **Robust least squares, multi-start, coarse-to-fine** |

The approach is the common one: field lines, many head poses, rotations plus a body/floor term.
This tool differs in two ways. It solves for the robot pose, so it uses absolute field positions,
which gives an error in cm. It also checks the result on held-out poses. None of the teams above
publishes before/after field-distance errors.

## Limitations and next steps

- **Field test.** Validate line detection, runtime and the reliability gates on the real field, and
  measure the effect on ball and cross positions.
- **Drift after falls.** Calibrate, let the robot fall and stand up a few times, then calibrate again.
  This shows whether an online correction is worth building.
- **Fully automatic calibration.** Use the localization estimate as the initial pose instead of a
  fixed spot, so the robot can calibrate wherever it sees enough lines. Then add an STP play that
  walks to a spot and calibrates through our own HAL.
- **Online correction.** Use position-independent line geometry (right angles, line spacing, circle
  shape) during the match, with slow filtering and hard limits.
- **Not covered.** Camera yaw and lateral offset are not measured. Intrinsics come from the RealSense
  factory calibration.

## Integration into the humanoid workspace

This repository mirrors the calibration files of the humanoid workspace, at their original paths
(branch `camera-ground-calibration`). It does not run on its own. These come from the humanoid
workspace:

- the URDF `src/local_wm/lwm_tf/urdf/T1_23dof_full_hal.urdf`;
- the field files `config/fields/*.yaml`;
- the `lwm_tf` package files.

`lwm_tf/CMakeLists.txt` installs the calibration:

```cmake
install(PROGRAMS calibration/camera_calibration DESTINATION lib/${PROJECT_NAME})
install(FILES calibration/calib_common.py calibration/camera_field_calibration.py
              calibration/camera_ground_check.py DESTINATION lib/${PROJECT_NAME})
```

The robot side uses the Booster SDK Python environment that ships with the robot
(`/opt/booster/BoosterAutoHandeyeCalib/.../handeye_calib/bin/python`, with numpy, scipy, OpenCV,
PyYAML). The full documentation is in
[docs/development/pre_match_camera_calibration.md](docs/development/pre_match_camera_calibration.md).
