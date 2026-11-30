# Lab Data Acquisition Protocol

Purpose: obtain synchronized real data for system identification, IR calibration and asymmetric gait learning without adding onboard sensors. This is a proposed procedure; verify firmware features and safe limits before use. See [RESEARCH_ROADMAP.md](RESEARCH_ROADMAP.md).

## Before visiting
- Preserve v16 release and E2 binaries. Build a separate calibration profile, not a replacement of competition firmware.
- Reuse existing commands (see root README); add selectable raw IR, single-joint step response, bounded open-loop gait, phase profiling, LED sync and abort. Check stop during waits, not just between commands; handle communication/range faults. Use a stable supported pose for joint tests.
- Host collector: run ID, firmware commit, monotonic MCU timestamps, raw serial log, CSV, metadata and missing packet counter. Separate high-detail identification and low-overhead run modes. Check 57600 baud budget, buffering and actual sampling cadence. Never assume all 12 reads happen simultaneously.
- Print genuine tag36h11 ID 0 from https://github.com/AprilRobotics/apriltag-imgs (roughly 5 cm if it fits); retain white margin, measure actual detection border. Bring ruler, scale if available, fixed camera mount, laptop, cable and tape.
- Build and smoke-test without hardware. E2 build: `python build_firmware.py --profile e2-cma --output dist/lab/e2-cma`. Verify upload ByteSum and preserve original v16 binary; no claim of calibration firmware availability until implemented.

## Field sequence (~2–2.5 hours, adjustable)

| Order | Task | Time | Output |
|---|---|---:|---|
| 1 | Geometry and track | 10–15 min | Dimensions and reference photos |
| 2 | Camera and sync | 10 min | Test video + matching timestamps |
| 3 | IR characterization | 15 min | Raw ADC by offset/height |
| 4 | Servo response | 20–30 min | Goal/present ticks and timestamps |
| 5 | Open-loop gait | 20 min | Synchronized video/action logs |
| 6 | Line entry angles | 15–20 min | Initial pose and recovery |
| 7 | v16 baseline | 15 min | Repeated full runs including failures |
| 8 | E2 | 10–15 min | Matched short runs, full runs only if safe |
| 9 | Verify/backup | 10 min | Manifest, raw files, notes |

If time is short, prioritize geometry, IR, servo logs, synchronized short runs and v16 baseline. Skip unready learned-policy deployment.

## Geometry and track
Measure body dimensions, total mass, six hip axes and directions, axis-to-axis link lengths, neutral ticks, foot shape/material, standing clearance, IR spacing, height and forward offset, tag-to-body transform. Top/side/bottom photos with ruler. Track photo with four known ground references, tape width, layout, straight lengths, corners/radii, surface, start/finish. If final course unknown, label measured course as practice. Mark uncertain values.

## Camera and sync
Fixed overhead, 60 fps if feasible; four known coplanar ground points, no zoom/movement. Record camera intrinsics if feasible. Rigid tag attachment, known orientation and height. Ground homography alone is insufficient for an elevated moving tag; account for height and tilt through camera/tag pose calibration. Record MCU timestamp and visible LED event at start/end to estimate offset and clock drift. Inspect detection before long runs. Side slow-motion video for foot clearance/contact. Camera is external, not used in deployable policy.

## IR
Record white/black values, 20+ raw samples per point (100 for reference surfaces if feasible). Each sensor center relative to tape center at 5 mm increments across both edges (e.g. ±30 mm, extend to fit tape). Nominal height and ±5 mm if safely achievable. Record actual height, offset, surface, lighting; sweep separately or record individual sensor positions. Do not assume ADC polarity. Existing commands i/s/x can support baseline IR collection; verify output before use.

## Servo
Current joint mapping (verify before commanding): LF 16/6, LM 12/1, LR 5/9, RF 2/3, RM 11/10, RR 4/14 (hip/knee). Supported robot, verified safe joint range. Start ±15 ticks at proven speed, then ±30 ticks and speeds 300/368/420 only if safe. All 12 at one speed first, representative joints at other speeds. Repeat key conditions three times, with pre/post settling windows; target 10–20 ms only if achievable and timestamp actual reads. Goal/present ticks, speed setting, optional present speed/load/voltage/temp at lower frequency. Present Load is an estimate, not measured torque. Add loaded gait data only after safe single-joint tests. `sim/fit_servo.py --input <log.csv>` expects time_ms,joint,goal_ticks,present_ticks,speed. Keep actual timestamps, sufficient samples and fit quality per joint.

## Open-loop motion
Baseline parameters first. Bounded 3–5 cycles each: forward, backward, left/right arcs, left/right pivot. At fixed stride 30 vary steering 0, ±5, ±10, ±15 ticks within verified limits; at zero steering vary stride 25/30/35 only if safe. Repeat representative conditions three times, change one factor at a time. Include steering reversal if safe. Capture command change timestamps, joint targets, feedback, phase boundaries and IR. Estimate body-frame halfstep Δx, Δy, Δyaw and duration from synchronized video; account for initial phase and heading. Cable-free baseline video helps quantify tether effects.

## Line entry and baseline
At zero lateral error test heading 0°, ±15°, ±30°, ±60°; then at zero heading error test offsets 0, ±20, ±40 mm adjusted to actual tape/sensor dimensions. Record actual initial pose, not just intended angle. Test both 90° corner directions and recovery. Repeat feasible conditions and record failures. v16 runs with low-overhead logs; E2 short safety check before full track. Three matched runs per candidate if possible. PPO shadow mode optional, log without actuating. Do not treat E2/PPO as validated until measured.

## Data layout
```
real_data/<session_id>/
  robot/dimensions.yaml
  robot/{top,side,bottom}.jpg
  track/overview.jpg
  track/dimensions.yaml
  calibration/ir.csv
  calibration/servo_response.csv
  runs/<run_id>/metadata.yaml
  runs/<run_id>/serial_raw.log
  runs/<run_id>/commands.csv
  runs/<run_id>/joint_feedback.csv
  runs/<run_id>/ir.csv
  runs/<run_id>/phase_events.csv
  runs/<run_id>/sync_events.csv
  runs/<run_id>/overhead.mp4
  runs/<run_id>/pose.csv
```

Suggested CSV schemas (adapt to current parser contracts):
- commands: time_ms,action_id,halfstep,phase,joint_id,goal_ticks,speed
- joint_feedback: time_ms,joint_id,present_ticks,present_speed,present_load,voltage,temperature,valid
- servo_response: time_ms,joint,goal_ticks,present_ticks,speed
- ir: time_ms,left_adc,right_adc; calibration: individual offset_mm,height_mm,surface,sample_index
- phase_events: time_ms,halfstep,phase,event,fsm_state; PPO builds log actor observations/actions separately
- sync_events: time_ms,event_id,led_state
- pose (derived): video_time_s,mcu_time_ms,x_m,y_m,yaw_rad,detection_valid

Metadata: commit, firmware profile, run ID, robot ID, battery voltage, surface, controller, parameters, initial pose, sampling cadence, video filename, abort/failure reason, notes. Explicit units/sign conventions, monotonic time and invalid flags; never substitute missing readings with zero. Save raw separately from derived. Verify one complete video+log run before leaving.

## Implementation acceptance before lab
Separate calibration build compiles, v16/E2 still build; parser passes synthetic data and dropped-packet tests; existing fit_servo parser compatibility checked; stop checked during bounded motion; logging overhead measurable; AprilTag and video sync tested on a sample; command cheat sheet and measurement form available. Hardware tests remain pending.
