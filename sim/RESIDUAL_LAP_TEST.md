# CM-530 residual PPO lap test

The trial firmware boots with residual PPO seed 43 enabled and the follow stride at 32 ticks. It uses the existing home positions and v16-land-retry motion checks. Inference uses Q20 and matches the Python tick output on all 44,641 checked inputs. The actor is gated off during cornering, line recovery and reacquisition, weak readings, or large left/right IR differences. The selected settings have been compiled for CM-530. A physical lap is pending.

## Picked in simulation

Each row used the same 24 trials covering straight, corner, mixed, and four contact or disturbance conditions on the frozen Twin. Selection prioritized completions. These values describe that simulation screen.

| PPO | Follow stride | Finishes | Mean time with 75 s per failure |
|---|---:|---:|---:|
| Off | 30 | 13/24 | 58.32 s |
| On | 26 | 13/24 | 56.22 s |
| On | 28 | 11/24 | 59.62 s |
| On | 30 | 15/24 | 55.24 s |
| On | 32 | 19/24 | 51.63 s |
| On | 34 | 14/24 | 53.90 s |

## Physical laps

Upload `CM530-v16-residual-43-stride32-upload.bin`. After boot, use `o` for home, `g` for line follow and `q` to stop. Between runs, `[` lowers the stride two ticks, `]` raises it two ticks, and `z` toggles PPO. The starting settings print each time you press `g`.

1. PPO on at 32 ticks, existing home.
2. Press `[` once, then repeat at PPO on and 30 ticks. This isolates stride.
3. Press `z` once, then repeat at PPO off and 30 ticks. This isolates PPO.
4. Compare a different known home only after fixing PPO and stride. `p` prints the current home, `b` imports the twelve ticks, and `o` moves to the chosen home. No home offsets were optimized in this screen.

Use the same start/finish marker and record `configuration / lap time / finished or stopped`. The rollback file is `CM530-v16-land-retry-upload.bin`.

The `CM530-v16-residual-43-ir-cal-upload.bin` revision adds per-port calibration at the current mounting height. After `o`, put both IR sensors on white and press `j`. Put both over the actual black tape and press `m`. If the tape is narrow, turn the robot so the sensor pair lies along it. The calibration requires at least 24 ADC counts of white-to-black separation on each port and is applied to both follow and sweep-corner detection until the next reset. The console prints the samples and whether it accepted them.

Build with `python build_firmware.py --profile v16-residual-43 --output dist/lab02/v16-residual-43-stride32`. The screened data and fixed-point parity record are in `dist/lab02/v16-residual-43`.
