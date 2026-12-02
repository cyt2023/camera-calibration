# camera-calibration

Pre-match camera calibration for the Booster T1 head camera (RealSense D455), developed for the
Tech United humanoid software. It runs on the robot itself, needs no calibration board, and does not
modify the URDF.

The robot stands in walking mode on a known field spot (default: where the halfway line meets a
touchline) and sweeps its head over 21 poses. The white field-line pixels, and the field crosses
detected by the vision model when available, are matched to the field model. The solver fits these
together:

- the camera mount correction (roll, pitch, height);
- a floor-model correction (roll, pitch), which absorbs leg-kinematics errors;
- the robot pose on the field.

Half the poses fit the correction. The other half compare the line and cross error in cm before and
after it. The result goes to `~/.humanoid/camera_correction.yaml`, and the `lwm_tf` launch composes it
onto `camera_link_joint` at the next stack start.

```bash
ros2 run lwm_tf camera_calibration check  --field-name Incheon2026   # line detection preview
ros2 run lwm_tf camera_calibration field  --field-name Incheon2026   # sweep, fit, save
ros2 run lwm_tf camera_calibration ground                            # quick floor check
ros2 run lwm_tf camera_calibration selftest                          # solver check, no motion
```

The full documentation, including method, safety, validation and comparison with other RoboCup
teams, is in [docs/development/pre_match_camera_calibration.md](docs/development/pre_match_camera_calibration.md).

## Layout

The files keep their paths from the humanoid workspace, so they can be copied back unchanged:

| Path | Purpose |
| --- | --- |
| `src/local_wm/lwm_tf/calibration/` | Robot entry point and calibration code |
| `src/local_wm/lwm_tf/launch/` | Launch-time application of the correction, with fallback to the URDF |
| `src/local_wm/lwm_tf/test/python/` | Unit tests for the correction and the safety code |
| `scripts/match/camera_calibration.sh` | Optional laptop shortcut over SSH |

Not included are the URDF (`src/local_wm/lwm_tf/urdf/T1_23dof_full_hal.urdf`), the field files
(`config/fields/*.yaml`) and the `lwm_tf` build files. They come from the humanoid workspace.
Installing also needs these entries in `lwm_tf/CMakeLists.txt`:

```cmake
install(PROGRAMS calibration/camera_calibration DESTINATION lib/${PROJECT_NAME})
install(FILES calibration/calib_common.py calibration/camera_field_calibration.py
              calibration/camera_ground_check.py DESTINATION lib/${PROJECT_NAME})
```

## Status

- **Unit tests:** 13 tests pass.
- **Solver self-test:** it recovers an injected camera error, floor error and robot offset to within
  0.04° and 3 mm, with biased and false crosses present.
- **Floor check on a real robot:** run three times; the results agree.
- **Field-line calibration on a real robot:** not yet tested. Line detection thresholds and runtime
  on the robot are unverified.

## Safety

- **The sweep stops**, returns the head to centre and saves nothing in any of these cases:
  - the robot leaves walking mode;
  - the trunk tilts more than 10°;
  - IMU messages stop;
  - the head does not follow the commands.
- **Corrections beyond ±3° or ±5 cm are never written.** The file is written atomically.
- **A bad correction file never stops the robot stack.** The launch falls back to the URDF and logs an error.
