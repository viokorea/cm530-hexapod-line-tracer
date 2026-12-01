# Hip step measurement

Use the saved overhead HOME photo for the reference pose. This experiment measures the signed angle change and response to a commanded step. The encoder reports shaft ticks. The camera checks how much the assembled link actually rotates. The IR sensors measure floor reflectance.

## Capture one step

1. Use the `lab-cal-video-step` firmware and the collector with `--profile lab-cal`. Use a fresh run ID for each step. Securely support the body so the tested foot clears the floor. Start with ID 16 and a small step.
2. Put AprilTag ID 0 on the rigid chassis and a different tag on the first rotating link between the hip and knee. The link tag must rotate with that link and stay clear of moving parts. Keep both tags near the same horizontal plane. Use ID 5 or another existing tag, passing its ID to `--link-tag`.
3. Fix the camera overhead. Include both tags and the AUX LED, preferably at 60 fps. Move the chassis tag to a rigid spot beside the controller if it covers AUX. Keep hands clear while a powered command runs. Record in one uninterrupted take.
4. With `CM530-lab-cal-video-step-upload.bin` and the `lab-cal` collector profile, enter `home` and wait for `home done`. Enter `v` and start the camera within 10 seconds. The firmware runs `sync 1`, one supported ID 16 +15 tick step at speed setting 300 with return, and `sync 2`. Keep filming for two seconds after the last flash. Use `q` to cancel and `quit` after the run. Save original video beside the CSV files.
5. If the tag cannot be mounted, put two visible tape dots on the rotating link and film the same sequence. The encoder CSV is still usable, and video rotation can be measured by hand.

## Analyze

Use the scene's actual flash windows and LED rectangles in the `led_windows` section of `lab-camera.example.json`. The body tag fixes the relative frame, so this experiment needs no ground-point calibration. A close camera, tilted link or tag at a different height introduces perspective error. The result measures a change, while the absolute model zero still comes from the HOME reference geometry.

```sh
python sim/lab_joint_angle.py overhead.mp4 --calibration flash-windows.json \
  --servo servo_response.csv --sync sync_events.csv --joint 16 --link-tag 5 \
  --output joint-angle.csv
```

The CSV compares measured tick change, the nominal conversion from ticks, and video angle change. The JSON reports the signed fitted degrees per tick and the residual. Inspect the footage before treating the sign or slope as calibrated. Keep all raw files.
