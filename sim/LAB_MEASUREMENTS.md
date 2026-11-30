# Lab measurement form

Copy this form once per session. Record measured values, units and uncertainty. Use `unknown` where a value cannot be measured.

## Session

- Session ID, date, operators, robot ID
- Board firmware hash and profile, battery voltage at start/end, surface, ambient light
- Start/finish definitions, test order, photos and video filenames
- Camera resolution/FPS, zoom and focus, checkerboard dimensions and square size

## Geometry

| Item | Measurement | Units / uncertainty |
|---|---|---|
| Total mass including battery | | g |
| Chassis length, width, height | | mm |
| Hip axes LF, LM, LR, RR, RM, RF relative to body origin | | XY/Z mm and angle |
| Hip-to-knee and knee-to-foot axis lengths by leg | | mm |
| Neutral ticks and motion direction | | `p` serial capture |
| Foot material, radius and loaded clearance | | mm |
| IR left/right height, spacing and forward offset | | mm |
| Tag black border, body origin in tag axes, tag/body yaw | | mm and degrees |

## Track and run

- Four visible references with XY meters and pixel coordinates. Take an overhead photo with ruler.
- Tape width, surface, straight lengths, corner angle/radius, start/finish and practice/competition label.
- IR rows with sensor, offset, height, surface and lighting. Capture white/black references first.
- Per-run initial pose or placement marks, controller/command, actual sample cadence, battery and outcome.
- For gait video, capture one side view for clearance/contact and one fixed overhead view for pose.
- Before leaving, open one `serial_raw.log`, `servo_response.csv`, `sync_events.csv`, `overhead.mp4`, and `metadata.yaml`. Confirm both flashes are visible and copy the raw session to a second location.
