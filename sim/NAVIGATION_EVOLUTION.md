# FSM-free navigation evolution

The December 3 Frozen-Twin PPO comparison left E9 and E15 below v16 on course completion. This experiment tests whether selecting policy weights by whole-course performance can improve those actors without introducing a navigation FSM.

- Hypothesis: CMA-ES can improve completion on independently seeded and scaled courses by adjusting the forward and turn readout of an existing actor.
- Controls: same frozen Twin variants, IR and action history, actuator command limits, tripod motion, and phase checks as the prior study. Parent and evolved actors use the same float32 inference path. The E15 critic is absent during inference and evolution.
- Intervention: independently evolve the 66 output-layer weights and biases of E9 seed 43 and E15 seed 42. Five generations of eight candidates per parent, with CMA-ES seeds 101 and 102 and initial standard deviation 0.022. The two hidden layers stay fixed.
- Selection: minimize feedback stops and falls, then maximize finishes, then maximum progress, then minimize finish time with a 75-second penalty for unsuccessful trials.
- Refutation: higher development scores alone are insufficient. Check for additional completions, including hairpin and mixed courses, without extra feedback stops or falls on the separate 48-case evaluation. Compare parents and finalists on the same cases as v16.
- Scope: this is a local output-layer search from two chosen checkpoints. The validation cases are independent of the search here, and two prior PPO checkpoints seed the search. Contact and actuator stress settings remain simulation hypotheses.

## Reproduction

From the repository root with the existing simulation environment and the archived Frozen-Twin PPO artifacts:

```powershell
.sim-venv/Scripts/python.exe sim/evolve_navigation.py --source dist/lab02/frozen-ppo-20261203 --output dist/lab02/navigation-evolution-20261203
```

The output directory must be new. It contains every evaluated candidate's delta and per-trial outcomes, the selected actor JSONs, and the paired validation records. The parent actors and frozen model variants come from the [Frozen-Twin PPO study](FROZEN_PPO_REPORT.md).

## Results

Each parent produced 40 candidates. This yielded 984 development trials including the parents, and 240 independent validation trials including v16. Hairpin and mixed courses each account for 12 of the 48 validation cases.

| Policy | Development finishes | Validation finishes | Hairpin and mixed finishes | Forced-loss reacquisitions | Mean max progress |
|---|---:|---:|---:|---:|---:|
| v16-land-retry | — | 28/48 | 13/24 | 12/16 | 87.0% |
| E9 parent | 3/12 | 10/48 | 0/24 | 4/16 | 73.9% |
| E9 evolved | 4/12 | 9/48 | 0/24 | 4/16 | 75.9% |
| E15 parent | 4/12 | 5/48 | 0/24 | 10/16 | 80.9% |
| E15 evolved | 4/12 | 5/48 | 0/24 | 10/16 | 80.7% |

No validation trial ended in a fall or feedback stop under these conditions. Among the FSM-free runs, each unsuccessful trial timed out. The E9 development gain did not generalize to more finishes. The E15 family reacquired the line more often after an injected disturbance on this set, but the evolved policy matched its parent and neither E15 actor completed a hairpin or mixed course. The readout search provided no basis to promote either finalist. A single optimization seed per parent limits claims about CMA-ES as a method.

In the prior v16 evaluation, 37/96 trials timed out and 24/96 exhausted line recovery. All recovery exhaustion occurred in cases with a synthetic 65 mm lateral offset and roughly 10° heading perturbation. Nominal conditions finished 11/16 under 75 seconds. Rerunning the five nominal misses with only the time limit doubled yielded two additional completions, at 87.68 and 112.20 seconds. The other three still timed out. These routes and perturbations are simulator test cases. The bench timeouts and recovery limits do not quantify the real robot's finish rate.

A follow-up can explore recovery and curve completion directly. CEM can compare an elite-resampling optimizer against CMA-ES. Guided learning can use simulated heading and line position in a teacher, then distill to the same IR-history inputs and include examples of reacquisition followed by completing the course. Each needs fresh evaluation cases.

Run artifacts, including `validation.json` and `v16-timeout-probe.json`, are in `dist/lab02/navigation-evolution-20261203`.
