# Lab Data Acquisition Protocol

Purpose: obtain synchronized real data for system identification, IR calibration and asymmetric gait learning without adding onboard sensors. The P0 tooling builds and passes synthetic tests. Robot, camera, and stop behavior still need a supported bench check. See [RESEARCH_ROADMAP.md](RESEARCH_ROADMAP.md).

## Lab-02 priority (2026-12-03 planned)

Use [LAB02_MOCAP_PROTOCOL.md](LAB02_MOCAP_PROTOCOL.md) for the next session: synchronized body + six hip-link tags, encoder/phase logs, contact characterization, and matched open/closed-loop runs. The existing commands below remain the reference for supported features; the new multi-tag pipeline is a preparation task, not a completed implementation.

## Start here

Use `CM530-lab-readonly-upload.bin` for the first connection. Its firmware accepts encoder monitoring, IR capture and AUX sync. For supported manual teaching or bounded motor tests, flash `CM530-lab-cal-upload.bin` and select `--profile lab-cal`. Both images and the v16/E2 recovery and comparison files are in `File Transfer/project1/lab-p0`. Use `#`, `L`, `Ctrl+A` then `Ctrl+S`, and `GO` to flash. Exit picocom with `Ctrl+A` then `Ctrl+X` before starting the collector. [Upload procedure](../README.md#macos-전송과-주행) · [Handoff](../HANDOFF.md)

```sh
python3 -m venv lab-venv
. lab-venv/bin/activate
python -m pip install pyserial==3.5
python sim/lab_collect.py --port /dev/cu.usbserial-AL00RFXJ \
  --profile lab-readonly --session lab-01 --run readonly-check \
  --firmware-commit "$(awk '/^Commit / {print $2; exit}' FIRMWARE.txt)"
```

On Windows, replace `COM3` with the local port.

```powershell
python -m venv lab-venv
$py = '.\lab-venv\Scripts\python.exe'
& $py -m pip install pyserial==3.5
$fw = ((Get-Content FIRMWARE.txt -TotalCount 1) -split ' ')[1]
& $py sim/lab_collect.py --port COM3 --profile lab-readonly --session lab-01 --run readonly-check --firmware-commit $fw
```

Start a fresh collector run ID for each IR point, servo condition or video run. Keep the original `.mp4` and copy it into the same run folder after recording.

Install `sim/lab-requirements.txt` in a separate analysis environment when you need the pose viewer or video analyzer. The serial collector uses PySerial alone.

| At the `lab>` prompt | Expected action |
|---|---|
| `?`, `i`, `p` | Show commands, read IR in port order I/IV, or print saved home and joint directions |
| `home` | Move to saved neutral pose. Support the robot and wait for `home done` |
| `monitor 100 100` | Read-only encoder/torque snapshots and configured limits. `monitor 1 100` takes one stationary snapshot |
| `sync 1`, `sync 2` | Three visible AUX flashes before and after the same video run. Use each ID once per collector run |
| `ir 100 20` | 100 raw pairs, nominal 20ms interval. Start a new run with `--sensor`, `--offset-mm`, `--height-mm`, `--surface` each time |
| `servo 16 15 300` | One supported LF hip step and return, 15 ticks at speed setting 300. Repeat with negative delta when safe |
| `v` | With the current lab-cal profile, run the supported LF hip video step after a countdown. See [Hip step measurement](JOINT_STEP_CAPTURE.md). |
| `gait 30 30 1 0` | One bounded forward cycle. `0` reads two relevant joints per phase. Use `1` for all 12 per phase after the first safe run |
| `gait 35 25 3 0` | Three-cycle arc. Limits are signed goals ±45 and 1–5 cycles. Start with one cycle per direction |
| `track 15` | v16 line-following in the lab image with buffered phase and IR telemetry, capped at 15 seconds |
| `q` then Enter | Abort current command. First verify abort on a supported one-cycle test. Keep the physical power switch accessible |
| `mark finish`, `quit` | Store a host event or close files. `quit` sends `q` and allows the telemetry buffer to drain |

First run `sync 1` while filming, then `ir 20 20`. Check both CSVs and visible AUX before any motion. Perform `home` and one joint test on a stable support. If the robot moves unexpectedly, use `q` or the power switch. A bus fault can prevent the controller from holding a joint. Return to the supported `home` check after an abort or fault. Open-loop and line-track structured data are buffered until the job ends. Servo and raw IR samples stream. `metadata.yaml` records counts, job duration and serial wire-time estimates under 57600 8N1. Check actual sample timestamps and missing packets before leaving.

Record actual v16 and E2 runs by flashing their existing files and setting `--profile v16` or `--profile e2-cma`. The collector supports `s`, `g`, `q`, `x` in these profiles and saves raw serial plus `legacy_ir.csv` with host reception timestamps. The synchronized `track` command is available in `lab-cal`. Competition-profile videos can use independent visible start and finish marks.

## Video setup and extraction

Print `AprilTag-ID0-50mm.pdf` at actual size or use `tag36h11-id0-50mm.svg`. Measure the **black** outer square after printing. Start recording before `sync 1`. Keep the camera fixed until after `sync 2`. Mark four spread-out ground points with known XY positions in meters, with +X along the start direction, +Y left and +Z up. Briefly record a ruler and the 4 points. Measure the tag-to-body offset and orientation using [the measurement form](LAB_MEASUREMENTS.md).

Acquire 8 or more varied checkerboard views at the same resolution, zoom, and focus. The checkerboard dimensions are inner corners and measured square size. Copy [the camera example](lab-camera.example.json) to a session file and replace example values with measured intrinsics, ground points and pixels, tag transform, and two stationary flash windows with tight AUX LED pixel boxes. Use the same image geometry for every input.

```sh
python sim/lab_video.py intrinsics calibration-views/*.jpg \
  --columns 9 --rows 6 --square-m 0.025 --output camera-intrinsics.json
python sim/lab_video.py pose real_data/lab-01/runs/gait01/overhead.mp4 \
  --calibration camera.json --sync real_data/lab-01/runs/gait01/sync_events.csv \
  --phases real_data/lab-01/runs/gait01/phase_events.csv \
  --output real_data/lab-01/runs/gait01/pose.csv
```

Inspect `pose.json` for detection count, calibration error, and LED timing error. Video alignment uses six observed rising edges. `pose-halfsteps.csv` reports body-frame motion between lift start and land end. Failed detections and long gaps leave derived motion fields blank. Keep test footage even if calibration must be completed later. The camera remains external to the competition controller.

## Before visiting
- Preserve v16 release and E2 binaries. Build the separate calibration profile with `python build_firmware.py --profile lab-cal --output dist/lab/lab-cal`.
- Reuse existing commands (see root README); add selectable raw IR, single-joint step response, bounded open-loop gait, phase profiling, LED sync and abort. Check stop during waits, not just between commands; handle communication/range faults. Use a stable supported pose for joint tests.
- Host collector: run ID, firmware commit, monotonic MCU timestamps, raw serial log, CSV, metadata and missing packet counter. Separate high-detail identification and low-overhead run modes. Check 57600 baud budget, buffering and actual sampling cadence. Never assume all 12 reads happen simultaneously.
- Print genuine tag36h11 ID 0 from https://github.com/AprilRobotics/apriltag-imgs (roughly 5 cm if it fits); retain white margin, measure actual detection border. Bring ruler, scale if available, fixed camera mount, laptop, cable and tape.
- Run `python -m unittest discover -s sim -p test_lab.py` after installing the lab tools. With a host C compiler, `cc -std=c99 sim/test_lab_firmware.c -o /tmp/test_lab_firmware && /tmp/test_lab_firmware` runs the actual lab routines against simulated I/O. E2 build: `python build_firmware.py --profile e2-cma --output dist/lab/e2-cma`.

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

## P0 live pose and joint range measurement

See [POSE_VIEWER.md](POSE_VIEWER.md). Before servo response and walking tests, verify joint mapping, capture neutral poses and conservative observed operating ranges using supported, torque-off manual teaching. Save per-joint calibration YAML and raw pose stream. Do not explore hard stops or automatically expand powered limits.
