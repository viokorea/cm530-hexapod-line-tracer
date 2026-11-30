# Live Pose Viewer & Joint Range Calibration

Status: `lab-cal` read-only monitor and supported manual teach implemented. Host mock I/O and synthetic encoder mapping checks cover the monitor, range guard and export. Physical torque, frame rate and safe range still need bench checks.

## Quick start

With the CM-530 on the `lab-cal` image, start `lab_collect.py` as documented in [LAB_DATA_PROTOCOL.md](LAB_DATA_PROTOCOL.md). Enter `monitor 100 100` for ten seconds of read-only polling. The result includes `pose_stream.csv` and `joint_limits.csv`. `monitor 1 100` captures a single snapshot while the robot is held still. Wait for `monitor done` before entering another command.

```sh
python sim/live_pose.py real_data/lab-01/runs/pose/pose_stream.csv \
  --capture-name neutral --set-neutral --export-calibration joint_calibration.yaml
```

Measure each joint's sign and reference angle and fill `sign` and `q_ref_rad` in the YAML. The viewer leaves unset joints at their model pose and still shows raw ticks. Start a new monitor command and run the viewer in another terminal. On macOS use MuJoCo's `mjpython` for `--view`; on Windows use `python`.

```sh
mjpython sim/live_pose.py real_data/lab-01/runs/pose/pose_stream.csv \
  --calibration joint_calibration.yaml --view --follow --camera top
```

Omit `--follow` to replay. With `--capture-name LF_low`, the tool appends the latest complete 12-joint snapshot to `reference_poses.csv`. Use `--export-calibration` with your input YAML to merge observed min/max ticks. Unapproved soft limits are saved as null.

Manual teaching is opt-in. Support body and limb, start the collector with `--allow-manual-teach`, enter `release 16`, then type `SUPPORTED 16` at the confirmation prompt. Wait for `teach done` and observe torque `0` before touching the joint. Move gently within the known safe envelope. Record a stationary snapshot for each reference. Put the joint back within 30 ticks of the release position, support it, and use `lock 16` with the same confirmation. The firmware checks the live position, writes and verifies a matching goal, sets low speed, and then reenables torque for that joint. If reads or the range guard fail, torque state needs manual inspection and no gait can start. Use the physical switch if control is uncertain. The viewer itself opens only local CSVs and sends no commands.

## Goal
Visualize the actual 12-joint pose in real time on a PC, record neutral ticks and joint directions, identify conservative assembled mechanical operating ranges and capture reference poses for system identification. This is analogous to ROBOTIS RoboPlus Manager's joint monitoring, extended to the entire hexapod.

## Firmware modes
- MONITOR: read-only polling, no goal writes, no automatic homing or gait. Keep existing torque state visible; do not silently change it. Read Present Position (36, 2 bytes), Torque Enable (24), configured CW/CCW limits (6/8), and optionally speed/load/voltage/temperature at lower cadence. Validate IDs and communication status.
- MANUAL_TEACH: explicit operator confirmation only after supporting body and limbs so they cannot fall; selectively disable torque for the joint being calibrated. Keep servo electronics powered; gently move within known safe envelope, never force the gears or mechanical stops. Do not attempt manual movement if torque is enabled or resistance is abnormal. No automatic powered limit sweep.
- CAPTURE: store named neutral, conservative low/high and reference poses; allow operator annotations. Observe coupled leg clearance at multiple hip/knee configurations. Observed extrema are not certified mechanical limits.
- Optional powered test mode is separate, disabled by default; only after verified safe bounds. On torque re-enable, explicitly confirm, read valid current position, set a matching safe goal before torque enable, and use bounded low-speed motion. Abort on invalid feedback; never automatically resume gait after monitoring or reconnect.
- Preserve v16/E2 builds and EEPROM configuration; no automatic writes to angle limits, IDs, baud or wheel-mode registers. Provide physical power-off/abort instructions.

AX-12A uses a 0..1023 position reading, nominal 300 degrees / 1023 ticks. Configured electrical CW/CCW angle limits are distinct from actual assembled collision-free workspace and software safety limits. A torque-off joint can move under gravity; support before release. See [AX-12A manual](https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/) and [RoboPlus Manager](https://emanual.robotis.com/docs/en/software/rplus1/manager/).

## PC viewer
Suggested entry point: sim/live_pose.py (name provisional). Python + pyserial + existing MuJoCo MJCF and passive viewer; Windows/macOS support where viewer backend permits. Use kinematic forward evaluation (mj_forward) with measured joint qpos, not mj_step or motor goals. Default fixed base: true world position and body orientation are unobservable from joint encoders alone. Optional externally calibrated AprilTag pose can set floating base; indicate source clearly.

- 3D orbit/zoom and top/side/front views, current body-relative pose; optional translucent goal pose only when goal data exists.
- 12-joint table: ID, leg, raw ticks, mapped degrees, neutral, configured limits, observed min/max, conservative soft limits, torque state, valid/stale status, sample age.
- Start/stop recording, select joint, capture neutral/low/high/reference poses, export YAML/CSV and replay offline; default UI must not send motion commands.
- Stream position snapshots with individual timestamps and validity; start at 10 Hz full-pose display, increase only after measuring actual bus/serial load. UI interpolates for display only, preserves raw data; missing feedback marked stale, never converted to zero.
- Per-joint mapping: q_rad = q_ref_rad + sign * (ticks - neutral_ticks) * (300*pi/(180*1023)); sign and reference pose must be measured for each mounted joint, not inferred from left/right names. Use actual model joint names/qpos addresses and axis definitions. Validate all 12 mappings and units. No silent clipping of observed positions; highlight outside limits.
- Save raw tick traces and named poses. Model geometry remains a separate calibration input. Encoder pose does not identify absolute base attitude, foot contact force or external collisions; AprilTag/video and direct inspection complement it.

## Joint range measurement workflow
1. Photograph supported robot with ruler; read configured angle limits and torque state without writing.
2. Capture reference neutral pose and manually measure physical angle where feasible; verify direction on one small movement per joint.
3. For each joint, support the leg/body and explicitly release selected torque. Gently explore the already-known safe area, stop before collision/resistance. Capture low/high candidates and visual notes; avoid searching for hard stops.
4. Repeat representative hip/knee combinations; independent intervals alone cannot guarantee no self-collision. Export conservative operating range with margin and review manually before any powered test.
5. Record reference standing pose and tripod phases; compare rendered and real photographs. Replay captured data without hardware.
6. Optional later: use approved safe range in MJCF and firmware action limiter, and test small commanded steps with support. Do not treat observed limits as automatic permission to expand existing bounds.

## Files and schema
- joint_calibration.yaml: joint_id, leg, role, mjcf_joint, sign, neutral_ticks, q_ref_rad, cw_limit_ticks, ccw_limit_ticks, observed_min_ticks, observed_max_ticks, proposed_soft_min_ticks, proposed_soft_max_ticks, approved, notes, firmware_commit.
- pose_stream.csv: run_id, time_ms, snapshot_id, joint_id, present_ticks, torque_enabled, goal_ticks (nullable), valid, error.
- reference_poses.csv: pose_name, joint_id, time_ms, present_ticks, notes.
- Store source photo/video and metadata. Missing/unapproved values are null, never guessed. Keep raw vs mapped data separate.

## Acceptance
Synthetic serial replay, stale and incomplete snapshot tests, all 12 MJCF mappings, sign/offset and YAML roundtrip, and the mock-I/O release/lock guard are covered. The live graphical window and hardware workflow require a lab check. Manual teach changes volatile torque, goal and speed registers only. Preserve the original v16 and E2 files.
