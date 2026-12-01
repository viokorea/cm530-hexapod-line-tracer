# Lab-02 Implementation Handoff — Dynamic Digital Twin

2026-12-02. **Implementation specification for Codex, not an implementation or hardware validation report.** Follow [LAB02_MOCAP_PROTOCOL.md](LAB02_MOCAP_PROTOCOL.md) for field acquisition, [RESEARCH_METHOD.md](RESEARCH_METHOD.md) for research gates and [PHYSICS_STUDY.md](PHYSICS_STUDY.md) for S0–S3 candidate models. Preserve v16, E2, Lab-01 and all prior results. Work on the research branch.

Implemented commands, current verification and outstanding hardware checks are recorded in [LAB02_FIELD_MANUAL.md](LAB02_FIELD_MANUAL.md).

## Goal and architecture

Build a measurement firmware + host capture + multi-tag vision + reconstruction + simulation replay + system identification pipeline. After a video and a run's telemetry are available, one documented host command should produce synchronized data, skeletal overlays, diagnostic plots and a machine-readable real/sim comparison. The camera is external instrumentation, not a competition-policy input.

```
CM-530 commands / encoder / IR / phase / AUX sync
                   + fixed-camera AprilTag video
                   -> validated timestamp alignment
                   -> measured body and link poses + estimated skeleton
                   -> A: measured-state kinematic replay
                   -> B: command-driven free dynamics replay
                   -> residuals / parameter identification
                   -> independent real-run validation
```

A is visualization and geometric verification, not evidence that the physics predicts motion. B must predict motion from commands and initial conditions without continuously overwriting qpos with measured positions.

## A. Measurement firmware and capture

Audit existing `lab_calibration.inc`, `main_joint_test.c`, `build_firmware.py`, `sim/lab_collect.py`, `sim/test_lab_firmware.c`. Reuse lab-cal/read-only first; add a separate Lab-02 profile only where necessary. Treat the user's term OS as CM-530 measurement firmware (not a new general-purpose OS).

- Preserve v16 motion, safety stops, verified joint ranges, torque checks and existing fallback. No EEPROM writes or unvalidated range expansion. Check stop during reads/waits, one supported cycle before loaded motion, accessible physical power switch.
- Audit the actual code: existing lab-cal open-loop lab_phase checks the selected phase joints against 35 ticks; v16 walking uses 10 ticks and up to three total checks with 20 ms recheck waits in the standard profile. Do not present these as identical. For comparable open/closed-loop experiments use equivalent verified walking parameters and safety checks where feasible; record any remaining differences. Fixed pivot behavior may have different speed/lift/check paths; log actual parameters rather than assume equality.
- Existing collector supports C (commands), J (joint feedback), P (phase), A (travel), I (IR), Y (sync), S (single-joint response), M (pose snapshots). Existing lab_track_event records phase/action but does not automatically provide complete C/J for closed-loop. Audit exact timestamps and log coverage. Extend the separate measurement profile and parser only as needed; retain compatibility.
- Collect actual sent goal ticks, speed settings, per-read encoder timestamps, validity, selected joint Present Speed(38), Load(40), Voltage(42), optional Temperature(43), phase/halfstep/tripod, gate attempts/errors, abort/failure cause, IR and steering. Present Load is a relative internal estimate, not calibrated torque. Missing channels remain missing.
- Separate detailed identification from low-overhead reference runs. Existing gait/track buffering has finite capacity (900 rows in inspected version); quantify capacity and expose overflow/truncation. Budget the 57600 baud link, AX bus read latency and RAM. Prefer bounded short runs, selective high-rate reads, and buffered export; do not add blocking diagnostics that silently change motion. Record actual command send and read completion times, not a synthetic simultaneous snapshot.
- Preserve start/end AUX flash commands and MCU time. Use one boot and run ID; reject or explicitly segment resets. Add mid-run sync only if it can be implemented without altering gait. Use existing safe bounded gait, track, monitor and servo commands as starting points. Document exact supported commands after build and host tests.
- Build a separate uploadable image on the supported Windows WinARM toolchain using the repository build script; verify ByteSum, reset vector, profile/commit identity and existing v16/E2 builds. Provide recovery binaries and host tests. Real hardware smoke test remains required.

## B. Multi-AprilTag vision

Use tag36h11 IDs 0 (body), 1–4 (ground), 5–10 (LF, LM, LR, RR, RM, RF moving thigh links). Hip motor IDs 16,12,5,4,11,2; knee IDs 6,1,9,14,10,3. Follow measured black border sizes in the manifest, not one global tag size. Print kit Lab02_AprilTag_Print_Kit.pdf was prepared separately; regenerate a reproducible equivalent in the repo if needed. Body 40/50/60 mm, ground 80 mm, thigh 12/15/16 mm (15 default). Include quiet zone and print scale check. Do not claim physical fit or detection in walking footage until verified.

Extend `sim/lab_video.py` or implement a separate compatible analyzer. Use fixed camera, calibrated intrinsics/distortion and surveyed ground coordinates. Estimate full tag poses with correct dimensions; transform to world and body coordinates. Resolve planar PnP ambiguity using positive depth, physically plausible normals and temporal continuity; retain uncertainty and quality flags. Ground homography alone is not adequate for elevated tags.

Align actual video PTS with AUX event timestamps (affine clock fit, start/end pulses, residual and drift). Report frame resolution, stationary angle noise, tag coverage, reprojection error and ambiguous/missing poses. Do not force interpolation through long gaps or use a common read timestamp for all joints. If sync fails, preserve vision-only outputs and label the run unsuitable for synchronized fitting.

## C. Motion reconstruction

- HOME supported snapshot and safe single-Hip bidirectional steps: estimate tag-to-link mounting transform, reference angle, sign, projected hip rotation center/axis using body-relative tag poses. Fit multi-angle trajectories with residuals and conditioning; tiny arcs may not identify the center. Keep existing photo/CAD as prior, not exact truth.
- For each frame compute body-relative transform T_BTi = inverse(T_WB) * T_WTi, and relative rotation from HOME about the fitted axis. Handle angle wrapping and avoid naive Euler subtraction for tilted body.
- Generate synchronized skeleton overlay on original video, top-down body path and a 3D playback using measured body pose and encoder angles where available. Mark observed hip links, estimated knee/foot positions and missing regions separately. Thigh tags do not directly observe knee angle, foot contact or contact force. Use side video or separate foot markers to measure slip/contact; FK estimates remain estimates.
- Compare goal, encoder and visual angles; report timing alignment uncertainty. Encoder–vision residual may reflect mount offset, mechanical compliance/backlash or measurement error, not proof of a specific mechanical defect.
- Produce A/B halfstep body-frame dx, dy, dyaw, duration; separate net drift from periodic weaving. Report OFF/ON paired contrasts, IR/steering timing, and phase-specific joint error. Do not equate limb optical flow frequency with body yaw frequency.

## D. Staged Twin identification

### D1: Kinematic identification

Freeze dynamics. Map actual encoder ticks to model radians with per-joint HOME, sign, scale and limits. Use measured body pose and joint states to compute FK and virtual tag poses with matching mounting transforms. Minimize position/orientation residuals in a consistent coordinate frame. Fit only identifiable axes, offsets and link dimensions; constrain with direct measurements. Use stationary and supported motion calibration; validate on separate postures. Do not adjust friction/mass to hide geometry errors.

### D2: Actuator identification

With kinematics fixed, compare goal-to-encoder time response under identical actual command timestamps, speed settings, initial joint state and supported versus loaded conditions. Fit delay, target-rate/lag, damping and a physically constrained torque-speed proxy only where observations support them. Inspect direction-dependent response, backlash and voltage variation. Supported steps do not establish loaded torque. Preserve competing parameter sets when lag/delay/rate are not separately identifiable. Compare held-out joint response and phase boundary errors; never use Present Load as measured torque without calibration.

### D3: Free dynamics and contact identification

Start with frozen S3 models: existing v10, low-grip edge, pad, high-torsion edge. Replay actual command sequence and timing from measured initial state, free body, using fitted actuator parameters. Do not inject measured body trajectory or encoder values after initialization when claiming predictive accuracy. First compare teacher-forced commands (open-loop replay, including recorded closed-loop actions); then run autonomous v16 in simulation with the same track, IR model and initial conditions to test closed-loop prediction. Separate the two evaluation modes.

Fit bounded friction/contact parameters, mass/COM/inertia and actuator load response using physical measurements as constraints. Measure mass directly if possible. S0 audit: verify runtime contact friction/dim and avoid redundant torsional resistance with pad geometry. Evaluate slip and contact only when independently observed. Include repeated straight, pivots, OFF/ON and safe stride variation to distinguish mechanisms. Do not fit solely to body speed.

A possible objective:
```
L(theta) = sum_over_runs_and_observed_channels(
    robust_residual(measured, simulated, scale=measurement_uncertainty)
) + prior_or_physical_constraint_penalty(theta)
```
Channels: joint trajectory, tag/link position and orientation, body x/y/yaw, phase timing, A/B displacement, weaving RMS, measured foot slip. Normalize units and uncertainty; mask missing data. Avoid double counting the same observation through derived metrics. Freeze fitting objective and parameter bounds before running. CMA-ES or other bounded optimization is appropriate; use sensitivity screening, independent starting points and retain fit tradeoffs. Report identifiability and residuals rather than a single magic coefficient.

### D4: Independent validation and acceptance

Before fitting, label entire real runs calibration/development/validation; reserve independent real runs for final validation. Frames from one recording do not count as independent runs. Hold out a safe stride or command condition where feasible. Use repeated baseline measurements to establish noise and acceptable thresholds before fitting. Compare prediction error to measurement uncertainty and repeat variability; report absolute trajectory/angle error, trend/sensitivity, phase/stop/line-loss behavior, and rank stability. No new measurements -> provisional candidates only. If no candidate fits, diagnose missing physics rather than force a fit. Advance to S4 only when the model's relevant predictive scope is justified; hardware candidate deployment still requires independent safety/real tests.

## E. Unified analysis contract

Create a documented CLI that accepts a run directory, camera calibration, actual tag manifest, HOME/axis calibration, model candidate and analysis settings. Proposed interface (not yet implemented):
```
python sim/lab02_analyze.py --run real_data/lab-02/runs/<run_id> --calibration <camera.json> --tags <tags.yaml> --model <candidate.xml> --output <derived_dir>
```
Allow vision-only, synchronized reconstruction, kinematic replay, command-driven replay and fitting as explicit modes or subcommands. Do not automatically refit on every validation run. A new run can be analyzed immediately once its required calibration/inputs exist; invalid inputs produce actionable diagnostics instead of invented results.

Keep raw inputs immutable. Save metadata, source checksums, firmware/model/analysis commits, parameter settings, time alignment, valid sample masks, and output versions. Suggested outputs:
- acquisition QC and sync_quality.json
- visual_tags.csv, link_pose.csv, pose.csv, skeleton overlay video
- encoder/goal/visual joined traces and per-joint residual summaries
- halfstep/phase metrics and OFF/ON comparison plots
- real/sim trajectory and virtual-tag overlays with replay mode stated
- identification candidate parameter sets, fit/validation results and uncertainty
- hypothesis report for H01–H05, missing evidence and next discriminating experiment

For field use prioritize fast per-run QC (tags, sync, missing packets, time coverage) over lengthy fitting. Archive raw videos/CSV and input models to the existing NAS Lab-02 location; keep derived reports and reproducibility references in Git. Do not commit secrets or large raw footage by default.

## Pre-visit deliverables and tests

- Actual firmware build and upload instructions, separate read-only and bounded movement profiles where needed, v16 fallback; exact cheat sheet for supported commands.
- Tag print assets and measured-size manifest template, camera calibration worksheet, capture script, unified analysis/replay CLI and local visualization.
- Synthetic mixed-size tags with known poses, occlusion, wrong size, clock offset/drift, angle wrap, short arcs/degenerate axis fit, missing or out-of-order rows, reset/overflow; old parser regression and timebase tests. Compare synthetic FK and virtual tag ground truth. Test command replay without forcing measured qpos.
- Host C tests and Windows firmware build; verify real hardware stop/telemetry overhead only in the lab. Preserve raw test logs and explicit pass/fail.
- Write current implementation status, reproducible commands, untested items, and field checklist. Commit/push the resulting source and docs after verification.

This task prepares acquisition and analysis infrastructure. Do not run new PPO training or manufacture Lab-02 measurements. Update the roadmap after actual data acquisition and validation.
