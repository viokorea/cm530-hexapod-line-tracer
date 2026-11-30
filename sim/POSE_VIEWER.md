# Live Pose Viewer & Joint Range Calibration

Status: proposed P0 tool, not implemented or hardware validated. Reuse the existing CM-530 firmware SDK, joint mapping, MuJoCo model and serial collector. No new onboard sensors needed.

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
Synthetic serial replay and stale/dropped-packet tests; joint sign/offset/unit tests; all 12 mappings checked against existing XML and firmware; snapshot recording and YAML roundtrip; viewer does not move hardware by default; manual mode requires explicit support/torque confirmation; no EEPROM writes; existing v16/E2 unaffected. Actual hardware functionality, safe ranges and frame rate require lab verification. Integrate with LAB_DATA_PROTOCOL.md before lab visit.
