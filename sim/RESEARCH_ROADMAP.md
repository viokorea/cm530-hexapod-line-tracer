# Hexapod Line Tracer — Research Roadmap

Goal: minimize real-world completion time while maintaining reliability with the existing CM-530, 12 AX-12A servos and two IR sensors. The camera is external measurement equipment. P0 tools and tests are in the [lab protocol](LAB_DATA_PROTOCOL.md). Completed simulation pilots and hardware validation gaps are in [P2 results](P2_RESULTS.md).

## Baseline
Preserve main/v16, E0–E8 and checkpoints. See [STUDY.md](STUDY.md) for measured simulation results. E0 audit: 17/24, 71.57 s; E2+E4: 22/24, 47.53 s (success-conditioned median). E4 seed sensitivity and the motor-disturbance result remain limitations. These are not hardware results. E2 firmware is available as a separate build; validate it before deploying learned policies.

## Experiments
IDs are provisional; reconcile with the branch before implementation.

| ID | Hypothesis / implementation | Where |
|---|---|---|
| E9 | FSM-free navigation: learn signed forward and turn commands including recovery; retain existing gait and independent safety supervisor | Home, lab validation |
| E10 | Free per-leg phase offsets, duty factors, amplitudes and timing; continuous phase trajectory generator, CMA-ES | Home, lab validation |
| E11 | Combine FSM-free navigation and adaptive gait; compare E9/E10 separately | Home, lab validation |
| E12 | Direct joint position policy; curriculum standing → forward → velocity tracking → line tracking → disturbance; optional imitation warm start | Home, longer-term lab validation |
| E13 | Asymmetric gait CMA-ES: per-leg stride, lift, neutral offset and timing; first front/mid/rear groups, then remove left/right tying | Home, lab validation |
| E14 | Learned per-leg gait modulation, bounded phase transitions and joint targets | Home, lab validation |
| E15 | Asymmetric actor-critic: deployable actor observations, privileged critic state | Home |
| E16 | GPU batched simulation/training infrastructure, not a distinct control algorithm | Home |
| E17 | Real-data calibration, asymmetric actuator/IR model, rerun and retrain shortlisted policies | Lab collection + home fitting |

Distinguish physical asymmetry, control asymmetry and asymmetric actor-critic. Keep hard joint/speed limits, emergency stop and fallback independent of navigation policy. Removing navigation FSM does not remove safety logic. A phase schedule is not proof of contact or stability; evaluate clearance, collision, support geometry, slip and tracking. Use measured joint limits and bounded rates; do not deploy unvalidated direct control.

## GPU infrastructure
Keep CPU MuJoCo + SB3 as the reference. Prototype [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) or MJX separately using current MJCF; check feature/contact parity before training. Batch physics, IR/track geometry, observation history, gait generation, rewards and resets; avoid per-env Python loops and per-step host copies. Benchmark 64/128/256/512/1024 environments where feasible on RTX 5060 Ti 16 GB; record env steps/s, simulated seconds/s, wall time, VRAM, compile/startup cost, learning curves and CPU/GPU parity. CUDA inference alone is not GPU physics. See [MuJoCo Playground](https://github.com/google-deepmind/mujoco_playground). Use matched budgets and multiple seeds.

## Asymmetric actor-critic and deployment
Actor inputs: IR history, previous actions and commanded gait phase; actual joint positions only if available at the same cadence and latency on hardware. Critic/reward may access true pose, velocity, track error, curvature, contacts, slip and randomized dynamics. Prevent privileged-state leakage via normalization, hidden state initialization and action postprocessing. Compare matched actor capacity and training budget. Export only actor plus normalization to C; verify Python/C output fixtures, flash/RAM, worst-case latency and safe fallback. Shadow mode before actuating learned outputs.

## Sim-to-real
Collect synchronized commands, goal/present ticks, IR and external video pose; see [LAB_DATA_PROTOCOL.md](LAB_DATA_PROTOCOL.md). Fit geometry, offsets/directions, actuator delay/speed/tracking, IR response/noise, effective friction/slip and per-leg differences. Preserve raw data and uncertainty. Fit on selected runs, validate against held-out commands, trajectories and battery conditions. Do not infer all physical parameters from a single trajectory. Prefer physical calibration; residual dynamics learning only if held-out prediction improves.

## Evaluation
- Separate development, validation and final held-out tracks/seeds; paired starts and disturbances.
- Report completion count, success-conditioned time, paired successful-run time, predefined timeout/failure-penalized metric, progress, lateral error, recoveries, falls, slip, control timing.
- Test straight/left/right corners, S-curves, line loss, noise, actuator asymmetry, battery/friction variations; repeat independent training seeds and retain failures.
- Compare E0, E2, E4, E2+E4 and new variants. Simulation speed is not hardware safety or performance.
- On hardware start with supported joint tests and short runs; known-good backup and accessible stop. Select by reliable real completion.

## Priority
- P0 before lab: separate calibration firmware, serial collector, schemas, AprilTag print, video sync, instructions; build and synthetic smoke tests.
- P1 lab: geometry, track, IR, servo response, open-loop motion, baseline synchronized logs/video.
- P2 home: fit/validate model; GPU parity benchmark; E9/E10/E13/E15.
- P3 lab: compare shortlisted candidates against v16. E11/E12/E14 are exploratory, not competition requirements.

## Live pose calibration prerequisite

P0 also includes a read-only digital twin viewer and explicit supported manual-teach mode; see [POSE_VIEWER.md](POSE_VIEWER.md). Use measured joint reference offsets, directions and conservative approved bounds for E10–E14 and E17. Encoder-only visualization is body-relative; external video provides base pose when calibrated.

The [lab handoff](../HANDOFF.md) closes the offline P0 checks. Collect physical dimensions, joint ranges, actuator response and sensor calibration before further gait tuning or model fitting.
