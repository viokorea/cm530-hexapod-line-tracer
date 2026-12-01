# Lab-01 OpenCV geometry and training pilot

## HOME skeleton and CAD revision

OpenCV Hough circles locate all six hip pivots in the powered HOME top photo from run home-173814. The six black knee-case centers come from connected-component masks near manually seeded regions. A separate estimate uses the observed fork openings to infer projected direction. Scale is approximate from the 16 mm pitch circle on the two visible middle horns. The method assumes a near-overhead view and does not recover depth.

| Left-side leg directions relative to body front | Front | Middle | Rear |
|---|---:|---:|---:|
| CAD v9 | 56° | 90° | 124° |
| Camera case-center estimate, averaged with mirrored side | 39.4° | 90.7° | 143.2° |
| v10 symmetric candidate | 39° | 90° | 143° |

Relative to the case-center directions in this photo, RMS residual is 14.7° for v9 and 1.0° for v10. This is an in-photo fit. The separate fork-opening estimate on the same photo trends the same way. Estimated hip axes span roughly 108–112 mm between the left and right end cases, 155 mm between the middle pair, and 59–62 mm forward/rearward from the center row. These estimates are recorded. CAD fixture anchors stay at the v9 layout so the 32 mm mounts and gap assumptions remain consistent until confirmed by a scaled view at joint height. Dark case center-to-hip distances span 38–40 mm projected. The case centroid is not a shaft anchor, and the provisional 60 mm joint-spacing constraint is retained.

V10 STEP reload passed. The model has six HOME edge contacts, twelve independently moving joints, and zero overlaps greater than 1 mm³ in the 151 sampled v16 gait poses. V10 retains the 17° symmetric HOME knee tilt and v9 fastener clearances. The inspection model is fixed-base. The dynamic training model reuses its joint positions and adds a free base, gravity and thin capsule ground contacts along the six toe edges. Mass properties, friction and sensor edge response are approximate.

## Video motion

The v16 autonomous video is 30 fps. Body pose uses AprilTag ID 0 and the four provisional floor references. Video position tracks the tag center. Median floor reprojection error was about 15 pixels in the compared windows. Robust speed uses coordinatewise Theil–Sen slope. A separate optical-flow analysis warps each frame around ID 0 and estimates limb motion periodicity.

| Quantity | Video estimate | CAD v9 open-loop | CAD v10 open-loop |
|---|---:|---:|---:|
| Straight speed | 13.7 and 31.6 mm/s | 86.4 mm/s | 73.9 mm/s |
| Corner / pivot rotation rate | 13.5°/s, about 87° net | 41.4°/s | 40.5°/s |
| Period | Dominant image-motion peaks at 2.00 and 2.18 Hz | 0.316 s straight halfstep | 0.316 s straight halfstep |

The video used closed-loop line tracking. Simulation used open-loop straight steps and pure pivots. The timing axes are not MCU-synchronized. Each optical peak could be a gait harmonic, so it is not assigned to a specific halfstep without synchronized phase data. V10 narrows the straight-speed gap but is still about 2.3–5.4 times the two video speed estimates. The data do not isolate friction, servo loading or controller corrections. No actuator or friction parameter was fitted to these aggregate speeds.

## Residual PPO pilot

Each E4 seed ran 4,096 CPU decisions with the existing bounded steering/stride/timing actions. Paired holdout has 12 trials over six courses. Failure counts as 90 s in the penalized mean.

| Dynamics | Controller | Finishes | Median successful s | Penalized mean s |
|---|---|---:|---:|---:|
| v9 | E0 | 12/12 | 38.94 | 41.62 |
| v9 | E2 | 9/12 | 35.66 | 49.83 |
| v9 | E4 seed 42 | 9/12 | 35.29 | 50.91 |
| v9 | E4 seed 43 | 12/12 | 31.37 | 35.97 |
| v10 | E0 | 11/12 | 34.08 | 41.40 |
| v10 | E2 | 12/12 | 44.99 | 48.46 |
| v10 | E4 seed 42 | 11/12 | 36.66 | 44.68 |
| v10 | E4 seed 43 | 12/12 | 35.59 | 39.31 |

E4 seed 43 led v10 on the timeout-penalized metric. Seed 42 trailed E0. E2 completed all twelve with a slower aggregate time. The simulation still overestimates video body speeds, and these pilots do not establish a hardware ranking.

## Reproduce

Run from the repository root. Use \`20261201_173858.jpg\` (powered HOME), \`v16_auto.mp4\` and the accompanying OpenCV pose CSV from the lab session. To generate the illustrated outputs, install \`sim/requirements.txt\`, \`sim/lab-requirements.txt\`, SciPy and Matplotlib in the simulation environment, and CadQuery 2.7 in the separate CAD environment. Obtain the AX-12A reference STEP from [Xem Studio](https://xemstudio.com/objects/robotis-dynamixel-ax-12a/). In the commands below, replace each \`REPLACE_WITH_\` value with the corresponding file. Omit \`--gait-report\` if running without E2, or generate that prior CMA-ES report using [STUDY.md](STUDY.md). The archived photo measurements in [lab01-home-skeleton.json](lab01-home-skeleton.json) reproduce the trained geometry. Re-extracting from the full-resolution original can move a rounded direction by about one degree because of image resizing.

```powershell
$py = '.\.sim-venv\Scripts\python.exe'
$cad = 'dist/cad-venv/Scripts/python.exe'
& $py sim/lab_home_skeleton.py "REPLACE_WITH_HOME_PHOTO" dist/cad/lab01/opencv-home
& $cad sim/lab_cad_mjcf.py "REPLACE_WITH_AX12A_STEP" dist/cad/lab01/opencv-home/inspection --home-knee-deg -17 --home-skeleton sim/lab01-home-skeleton.json
& $py sim/lab_twin.py --cad-reference dist/cad/lab01/opencv-home/inspection/lab01-articulated.xml --steps 4096 --seed 42 --output dist/sim/e17/cad-v10-reproduction --gait-report dist/sim/optimization-validated.json
& $py sim/lab_video_motion.py "REPLACE_WITH_V16_VIDEO" "REPLACE_WITH_VIDEO_POSE_CSV" dist/sim/e17/cad-v9-review
```
