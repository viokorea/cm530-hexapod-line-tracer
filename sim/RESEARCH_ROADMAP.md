# Hexapod Line Tracer — Research Roadmap

Goal: minimize real-world completion time while maintaining reliability with the existing CM-530, 12 AX-12A servos and two IR sensors. The camera is external measurement equipment. P0 tools and tests are in the [lab protocol](LAB_DATA_PROTOCOL.md). Completed simulation pilots and hardware validation gaps are in [P2 results](P2_RESULTS.md).

## Baseline
Preserve main/v16, E0–E8 and checkpoints. See [STUDY.md](STUDY.md) for measured simulation results. E0 audit: 17/24, 71.57 s; E2+E4: 22/24, 47.53 s (success-conditioned median). E4 seed sensitivity and the motor-disturbance result remain limitations. These are not hardware results. E2 firmware is available as a separate build; validate it before deploying learned policies.

## 현재 연구 우선순위 (2026-12-02)

[가설 검증 중심 연구 방법론 및 현실 변수 레지스트리](RESEARCH_METHOD.md)를 현재 실행 계획으로 적용한다. 아래 기존 계획과 E0~E17의 기록은 보존하되, 충돌하는 우선순위는 이 절을 따른다.

1. S0: 런타임 contact friction/condim, 모터와 펌웨어 타이밍 감사.
2. S1: 사포 접촉 및 마찰 × 토크·속도 민감도 분석(H01/H03/H05).
3. S2: CV 골격 v9/v10/비대칭 후보와 개루프·폐루프 위빙 분석(H02/H04).
4. S3: 실측과 양립 가능한 물리 모델 ensemble 탐색, 다음 실측으로 가설 판별. 동일 명령으로 독립 반복 검증.
5. S4: 검증된 범위에서 병목/Oracle/Ablation 분석과 제어 최적화. 대규모 PPO는 물리 모델의 목적별 검증과 평가 기준 확정 후 재개.

다음 실측 전에는 S0~S3의 오프라인 분석에 계산 자원을 우선 배정한다. 기존 v16 및 안전 제약을 유지하며, 실측 전의 외란 범위나 모델 후보를 확정값으로 해석하지 않는다.

## Lab-02: 동적 Digital Twin 실측 (2026-12-03 예정)

[S0–S3 물리 연구](PHYSICS_STUDY.md)의 시뮬레이션 단계가 완료되었고 실물 후보 판별이 남았다. 다음 방문은 [Lab-02 다중 태그 계측 계획](LAB02_MOCAP_PROTOCOL.md)에 따라 차체·6개 허벅지의 실제 움직임과 12관절 엔코더, IR, phase, 부하를 동기화해 수집한다. 사포 마찰 및 개루프/폐루프 위빙 비교를 우선하고, 별도 반복으로 물리 모델 보정과 독립 검증을 진행한다. S4 진입 전 실측 데이터의 품질과 모델의 목적별 재현성을 확인한다.

방문 전 소프트웨어·계측 펌웨어의 상세 구현은 [Lab-02 Implementation Handoff](LAB02_IMPLEMENTATION.md)를 따른다. 실측 이후 measured-state 기구학 재생과 command-driven 자유 동역학 재생을 구분하여, 기구학 → 액추에이터 → 접촉 동역학 보정 → 독립 run 검증 순으로 진행한다. 구현 및 실물 검증은 아직 완료되지 않았다.

## 지금부터의 순서

2026-12-01 기준으로 HOME 형상 초안, OpenCV 골격, v9/v10 간섭 검사, v16 실물 영상 비교와 두 시드 PPO 파일럿을 완료했다. CAD v10은 앞뒤 다리 방향을 상부 사진에 맞췄으며, 다리 방향을 바꾼 뒤에도 v16의 151개 샘플 자세에서 1mm³를 넘는 형상 겹침이 없었다. 실물 직선 영상은 약 14–32mm/s였고 v10의 개방루프 직진은 74mm/s였다. 비교 조건이 다르며 현재 모델의 시간과 속도를 실물 성능으로 환산하기 어렵다. 수집 상태와 실험 수치는 [Lab-01 점검](LAB01_E17.md)과 [OpenCV·학습 결과](LAB01_OPENCV.md)에 있다.

| 우선순위 | 다음에 할 작업 | 확인할 결과 |
|---|---|---|
| 1. 동역학 보정 | v16 명령과 반걸음 경계, 목표·실제 엔코더 값, AUX 동기 영상으로 짧은 직진·좌우 피벗을 기록한다. 같은 명령을 v10에서 재생한다. 서보 지연·추종과 발 미끄러짐을 가능한 한 별개로 보정한다. | 분리해 둔 반복에서 반걸음 이동량, 회전량, 소요시간과 접지·미끄러짐 추세가 개선되는지 비교한다. |
| 2. IR 모델과 기존 제어기 | 렌즈 중심 간격과 높이를 확인하고 라인 양쪽 경계의 ADC를 잰다. v16과 PD를 먼저 비교하고, 직선 위빙·90° 코너·이탈 후 복귀를 분석한다. | 같은 출발 조건에서 좌우 반전 수, 반걸음 횟수, 이탈·복귀 성공률을 보고한다. |
| 3. 빠른 보행 탐색 | 실제 반걸음의 센서·통신·대기 시간을 프로파일링한다. CMA-ES에서 보폭·발 들기·속도·단계 대기를 탐색한다. 좌우 비대칭은 반복 측정에서 같은 편향이 나올 때 탐색한다. | 같은 E0와 비교해서 완주율, 시간, 접지 상태와 최대 관절 오차를 기록한다. |
| 4. 학습 정책 재비교 | 보정한 환경에서 E0·E2·E4와 필요시 E2+E4를 여러 시드로 재평가한다. v10의 E4는 11/12와 12/12였고, E2는 이 파일럿에서 12/12였다. | 미사용 코스에서 실패를 포함한 완주 성능을 비교한다. 실물에서는 CM-530이 v16으로 동작하는 동안 새 출력을 로그로 비교한 뒤 같은 조건에서 반복 시험한다. |

**별도 탐색**은 IR 이력 기반 정책, Teacher–Student 또는 asymmetric actor-critic, CPG와 FSM-free 정책이다. GPU 병렬화는 동역학과 관측의 CPU/GPU 일치가 확인된 뒤 학습 처리량을 비교한다. VLA와 외부 연산 추론은 센서와 대회 제약이 바뀌는 장기 실험이다.

See [the offline robustness study](OFFLINE_ROBUST_STUDY.md) for the v10 domain ranges, 10-tick phase checks, recovery protection, and multi-seed CMA-ES/PPO comparisons prepared before the next hardware session.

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
- P2 home: S0–S3 simulator audit, contact/actuator sensitivity, geometry/weaving diagnosis and provisional system identification; GPU parity and E9/E10/E13/E15 follow S4 gates in RESEARCH_METHOD.md.
- P3 lab: compare shortlisted candidates against v16. E11/E12/E14 are exploratory, not competition requirements.

## Live pose calibration prerequisite

P0 also includes a read-only digital twin viewer and explicit supported manual-teach mode; see [POSE_VIEWER.md](POSE_VIEWER.md). Use measured joint reference offsets, directions and conservative approved bounds for E10–E14 and E17. Encoder-only visualization is body-relative; external video provides base pose when calibrated.

The [lab handoff](../HANDOFF.md) closes the offline P0 checks. Collect physical dimensions, joint ranges, actuator response and sensor calibration before further gait tuning or model fitting.
