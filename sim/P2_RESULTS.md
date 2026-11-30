# P2 simulation pilots

The baseline E0–E8 results and checkpoints remain in the [study record](STUDY.md). This round covered E9/E10/E13/E15/E16 and an E11 combination pilot. Hardware runs, measured system identification, and deployment validation follow the [roadmap](RESEARCH_ROADMAP.md).

## FSM-free navigation and asymmetric actor-critic

E9 and E15 use the same bounded signed forward/turn commands and staged tripod gait. The line FSM is absent from navigation. Falls, elapsed time, and joint-command bounds remain independent of policy inference. The actor consumes eight frames of left/right darkness, previous commands, and phase. E15's critic also sees pose-derived error, route progress, heading, velocity and curvature. The critic receives no data on the actor inference path. Both policies use the same actor architecture and 16,384 CPU PPO decisions per training seed. Comparison uses the same 24 audit starts as E0.

| Controller | Training seed | Audit finishes | Complete-run median | Mean with failures at 90 s |
|---|---:|---:|---:|---:|
| E0 v16 approximation | — | 17/24 | 71.57 s | 78.92 s |
| E9 | 42 | 5/24 | 15.69 s | 74.86 s |
| E9 | 43 | 1/24 | 14.49 s | 86.85 s |
| E15 | 42 | 2/24 | 79.90 s | 89.16 s |
| E15 | 43 | 0/24 | — | 90.00 s |

E9 sometimes reached the gate quickly, while missing most finishes. The timeout-penalized mean is sensitive to these fast successes. Completion reliability is the competition selection criterion. E15 showed no benefit at this budget. Replacing privileged features with random values left actor outputs identical in the export test. NumPy actor outputs agreed with SB3 within `1.2e-7` across 128 fixtures. The generated host C actor agreed within `1.8e-7` on the seed-42 E9/E15 fixtures. CM-530 timing, memory headroom and the hardware fallback still need verification before any deployment.

## Continuous and asymmetric gait

E10 searches six phase offsets, stance duty factors, stride scales, and lift scales. E13 adds neutral offsets. E13 first ties front, middle, and rear pairs, then searches separate legs in a synthetic model with the left servo target rates reduced to 73%. Each stage evaluated 12 CMA-ES candidates and selected among validation finalists before holdout. E10 and E13 run the v16 line FSM and use its staged gait in corners and recovery. The symmetric comparison uses the same parameterized phase generator with equal phase adjustments and scales.

| Phase gait | Holdout nominal | Audit nominal | Audit with slow left |
|---|---:|---:|---:|
| Symmetric phase baseline | 7/12 | 11/24 | 14/24 |
| E10 selected | 10/12 | 18/24 | 17/24 |
| E13 paired | 10/12 | 16/24 | 18/24 |
| E13 selected per-leg | 9/12 | 20/24 | 19/24 |

For E13, the audit complete-run median was 64.64 s nominal and 63.32 s with slower left servos. The mean with failures scored at 90 s was 68.67 s and 67.51 s. The median difference versus E0 among 17 paired nominal finishes was −10.20 s. The nominal holdout favored the paired variant by one finish. Different selection budgets and the synthetic actuator disturbance limit attribution to control asymmetry alone.

For E13 selected on nominal audit, the run-averaged fraction of phase samples with fewer than three contact feet was 19.2%, versus 17.7% for the symmetric phase baseline. Mean mid-swing clearance was 9.67 mm, the mean horizontal contact-foot movement was 0.218 mm per paired sample, and the mean per-step maximum hip error was 4.17 ticks. Foot contact count is a diagnostic. The MJCF's collision treatment approximates feet and ground and needs a measured geometry, support polygon, and link-interference check before hardware use.

E11 combined the selected E10 continuous gait with the FSM-free controller. Transferring the E9 seed-42 policy completed 1/24 audit trials. Retraining the combined controller for 8,192 decisions at the same seed completed 0/24. The new gait changes the effect of the forward and turn commands. This pilot provides no evidence that the two improvements compose without additional training and validation.

## RTX 5060 Ti batch benchmark

MuJoCo Warp 3.17.0 with Warp 1.19.0 kept physics, rate-limited command replay, polyline IR, history, simple reward, and masked resets on CUDA. A single CPU reference trajectory matched GPU pose, contact count, joints and IR at 160 physics steps. Maximum observed IR difference was `3.8e-7` of normalized darkness. All batch sizes passed the masked reset smoke test. The timed paths use cached kernels and a CUDA graph.

| Parallel worlds | Physics steps/s | Aggregate simulated seconds/s |
|---:|---:|---:|
| 64 | 247,448 | 990 |
| 128 | 474,164 | 1,897 |
| 256 | 916,672 | 3,667 |
| 512 | 1,657,308 | 6,629 |
| 1,024 | 2,673,285 | 10,693 |

The 64-world cold-cache first step took 25.61 s, including kernel compilation. A second parity run at 960 physics steps measured a final chassis-position difference below 0.07 mm, with 3 contacts on both backends at the sampled endpoint. Device-wide free-memory changes are logged. Windows memory pooling makes those deltas unsuitable as per-process peak VRAM. This is open-loop physics throughput with a prototype observation path. PPO training used CPU. Curved-course closed-loop parity remains to be measured. [MuJoCo Warp API](https://mujoco.readthedocs.io/en/stable/mjwarp/api.html)

## Reproduce on Windows

```powershell
$py = '.\.sim-venv\Scripts\python.exe'
& $py -m pip install -r sim/requirements.txt -r sim/gpu-requirements.txt
& $py sim/gpu_benchmark.py
& $py sim/asymmetric_gait.py e10 --generations 2 --population 6 --workers 3
& $py sim/asymmetric_gait.py e13 --generations 2 --population 6 --workers 3
foreach ($seed in @(42, 43)) {
    foreach ($method in @('e9', 'e15')) {
        & $py sim/navigation.py $method --seed $seed --steps 16384 --suite audit --output "dist/sim/navigation/$seed"
    }
}
& $py sim/navigation.py e11 --phase-report dist/sim/asymmetric/e10.json --steps 8192 --suite audit --output dist/sim/navigation/e11-trained
& $py sim/navigation.py e11 --phase-report dist/sim/asymmetric/e10.json --checkpoint dist/sim/navigation/42/e9.zip --suite audit --output dist/sim/navigation/e11-transfer
```

All generated reports and checkpoints use `dist/sim/`. To test one exported actor on a host C compiler:

```sh
cc -std=c99 -O2 -DNAVIGATION_ACTOR_SELF_TEST dist/sim/navigation/42/e15-actor.c -lm -o /tmp/nav-actor
/tmp/nav-actor
```

E12 and E14 remain exploratory. E17 needs the planned real measurements. Compare the matched v16/E2 lab runs and fit the measured actuator and IR traces before choosing a learned-policy shadow run.
