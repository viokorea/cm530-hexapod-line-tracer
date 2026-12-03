# Residual PPO gait timing screen

The screen holds the actor, home, sensor geometry and recovery controller constant. It changes follow stride, lift and land waits, sweep settle time, and corner pivot amplitude. The hypothesis is that a faster half-step reduces false turns without sacrificing recovery. Straight-course corner commands measure false pivots in the simulated course. Falls, feedback stops, completion, and forced-loss reacquisition are separate metrics.

Eleven settings ran on 16 development trials each. The current setting and three selected candidates ran on 24 independent validation trials each. All model variants retain the frozen Twin's 29 mm IR center spacing. The reported physical 0 mm housing gap does not give the optical center spacing.

| Setting | Validation finishes | Forced-loss reacquisitions | Straight pivots per 100 half-steps | Mean half-step | Failure-penalized time |
|---|---:|---:|---:|---:|---:|
| Current, 70 ms lift and land, 56 tick pivot | 10/24 | 3/6 | 1.34 | 384 ms | 59.4 s |
| 60 ms lift and land | 11/24 | 0/6 | 0.72 | 365 ms | 59.8 s |
| 48 tick pivot | 9/24 | 3/6 | 0.75 | 382 ms | 60.7 s |
| 40 tick pivot | 8/24 | 0/6 | 0.60 | 386 ms | 62.3 s |

All four used the 32 tick stride. None had a feedback stop or fall. On the eight trials finished by both the current setting and 60 ms variant, the shorter waits averaged 1.61 seconds faster. The 60 ms variant lost all three recoveries seen in the current setting. Neither smaller pivot improved validation completion. Keep the current firmware as the physical baseline.

In separate eight-half-step open-loop probes, pivot commands at 40, 48, and 56 ticks turned about 12°, 15°, and 17° per half-step in nominal contact. The pad model yielded about 10°, 12°, and 15°. These are model estimates of yaw per step, and the maneuver is predominantly in-place. No physical radius is inferred.

Reproduce with `.sim-venv/Scripts/python.exe sim/screen_gait_timing.py --source dist/lab02/frozen-ppo-20261203 --output dist/lab02/gait-timing-screen`. Use a new output directory. Raw results and open-loop probes are under `dist/lab02/gait-timing-screen`.
