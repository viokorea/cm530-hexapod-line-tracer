# Offline Robustness Study — final archive

**2026-12-02 종료 기록.** 이 문서는 Lab-01 v10 오프라인 실험의 최종 아카이브다. 후속 가설 등록과 판별 계획은 [RESEARCH_METHOD.md](RESEARCH_METHOD.md)에 있다. 이 단계에서는 기존 보고서로 표와 그림을 다시 생성하고 테스트를 실행했다. 새 실험이나 학습은 시작하지 않았다.

## 아카이브 범위

- **공통 평가** — 32개 실행 보고서, 6개 환경에 걸친 164개 실행·환경 조합, 1,968회 주행. 완주 1,106회, 타임아웃 399회, 복귀 탐색 소진 307회, 관절 추종 정지 156회. 여러 평가 모드를 합한 기록 수이며 단일 제어기의 성능 지표는 아니다.
- **CMA-ES** — 피드백 검사 적용 여부가 다른 두 탐색의 후보·분할 기록 34건과 주행 204회. 완주 139회, 추종 정지 34회, 복귀 탐색 소진 29회, 타임아웃 2회. 개발·검증 데이터와 별도의 공통 평가를 구분해 보관했다.
- **PPO** — 신규 학습을 했던 12개 체크포인트와 이전 v10 E4 체크포인트 1개. 불러온 체크포인트를 다시 평가한 실행은 새 학습과 구분한다. 운영 로그 파일을 남긴 실행은 모두 보존했다. 공통 평가의 종료 원인은 보고서의 주행 행을 기준으로 검산했다.
- **진단** — 개방루프 속도 프로브 30행과 마찰·목표 속도 민감도 21개 조합. 민감도 파일은 조합별 3시드 중앙값을 보존한다. 시드별 원시 물리 궤적은 이 실험에서 저장하지 않았다.

| 읽을 자료 | 내용 |
|---|---|
| [평가 비교 그림](results/offline-robustness/holdout-comparison.png) · [평가 요약 CSV](results/offline-robustness/holdout-summary.csv) | 동일한 코스·시드 조합의 완주 수와 실패를 90초로 환산한 평균 시간, 회복·접지·추종 지표. 회색 셀은 평가를 실행하지 않은 조합이다. |
| [평가 전체 주행 CSV](results/offline-robustness/holdout-trials.csv) | 종료 사유, 추종 정지 단계·재시도, 진행률, 관절 오차, 이탈·재검출. 초기 보고서에 없는 필드는 빈칸으로 둔다. |
| [CMA-ES 비교 그림](results/offline-robustness/cma-comparison.png) · [후보 요약](results/offline-robustness/cma-candidates.csv) · [후보 전체 주행](results/offline-robustness/cma-trials.csv) | 각 탐색의 기준·개발 후보와 검증 최종 후보. 선택 점수와 완주·시간·종료 원인. |
| [속도 민감도 그림](results/offline-robustness/speed-sensitivity.png) · [민감도 CSV](results/offline-robustness/speed-sensitivity.csv) · [개방루프 프로브](results/offline-robustness/open-loop-probes.csv) | 추가 실험 없이 기존 JSON의 속도·관절 추종 결과를 표준 형식으로 변환한 자료. |
| [실행별 재현 명령](results/offline-robustness/reproduce.json) · [원본 목록·해시](results/offline-robustness/inventory.json) · [입력 해시](results/offline-robustness/inputs.json) | 32개 평가와 2개 탐색의 인자, 체크포인트 참조, 원본 80개와 입력 3개의 식별 정보. |

## 무엇을 알게 됐고 무엇을 모르는가

| 확인한 사실 | 잠정 해석 | 아직 검증할 것 |
|---|---|---|
| 가상 저마찰 조건에서 속도가 실물 영상 범위 일부와 겹쳤다. 관절 목표 속도를 줄였을 때 전진 속도가 오르는 조합도 있었다. | 속도 하나로 접촉·서보 부하를 식별하기 어렵다. | 사포와 실물 표면의 정지·동마찰, 접촉 형상·힘, 동일 명령의 부하별 궤적. |
| 강제 이탈 시나리오에서 완주 수는 기존 v16 12/12, 기존 E4 0/12였다. 저마찰 학습과 복귀 보호를 같이 적용한 E4 두 시드는 10/12·12/12를 완주했고, 두 시드에서 이탈 복귀는 각각 12/12였다. | 학습 보정을 멈추는 조건과 복귀 이력 처리에 개선 여지가 있다. 공동 변경 두 가지의 효과는 구분할 수 없다. | 타이밍 검사까지 적용한 실물이나 독립 코스에서 같은 효과가 유지되는지. |
| 10틱·두 번 재시도에서 느린 서보 시나리오의 세 비교 후보가 모두 들기에서 정지했다. 적응 대기에서 8–9/12가 완주했으나 복합 외란에서는 세 후보 모두 스윕에서 정지했다. | 이 외란 모델에서는 대기 시간과 추종 요구가 함께 성능을 좌우한다. | 실제 부하 상태의 관절별 오차와 단계 시간. 시뮬레이션 정지율을 실물 정지율로 환산할 수 없다. |
| E9/E15는 4,096스텝과 두 시드에서 일관된 우위를 보이지 않았다. CMA-ES 검증 개선도 공통 평가의 일부 조건에서 사라졌다. | 이번 모델·예산에서는 복귀와 추종을 유지하는 기존 제어기가 강한 비교 기준이다. | 다른 학습량과 검증된 물리·센서 모델에서 정책 순위가 유지되는지. |

공통 평가 세트는 각 학습 실행의 학습 입력에 들어가지 않았다. 초기 평가를 읽은 뒤 복귀 보호와 적응 대기를 비교했으므로, 이 아카이브 전체에서 고른 최종 후보의 성능을 평가하려면 아직 사용하지 않은 코스·시드가 필요하다. 기존 영상은 이동 카메라로 얻은 폐루프 관측이고 이 연구의 속도 검사는 개방루프다. 지금 수치로 실물 성능이나 원인을 확정하지 않는다.

## 저장 위치

- 로컬 원본은 `dist/sim/robust-offline`이다. 보고서는 각 실행의 `report.json`, 신규 체크포인트는 같은 폴더의 `policy.zip`, CMA-ES 전체 이력과 선택값은 `cma-search`와 `cma-feedback-search`의 `search.json` 및 `gait.json`에 있다.
- 시놀로지 스냅샷은 `File Transfer/project1/lab-p0/real_data/lab-01/analysis-20261201/offline-robustness-study`다. `raw/`에 원본 시뮬레이션 파일 80개, `inputs/`에 동역학 MJCF, 기존 E2 탐색 보고서, 기존 E4 체크포인트, `derived/`에 Git에 실은 파생 자료가 있다. 원본 80개와 입력 3개는 복사 후 SHA-256을 대조했다.
- 실물 원본은 `File Transfer/project1/video/v16_auto.mp4` 및 `lab-p0/real_data/lab-01/runs/`다. 특히 `home-173814`, `lf-hip-video-175350`, `lf-hip-video-repeat-180700`, `rf-hip-step-181354`, `lf-knee-step-181540`과 세션의 `ir_calibration.json`이 근거다. 기존 OpenCV 판독은 `analysis-20261201/opencv-v10`에 있다. Git에는 파생 수치와 비교 그림을 보관했다.

집계만 다시 생성하려면 다음 명령을 실행한다. 학습이나 환경 실행은 일어나지 않는다.

```powershell
$py = '.\.sim-venv\Scripts\python.exe'
& $py sim/archive_robust_study.py dist/sim/robust-offline dist/sim/robust-archive-check
```

재실험용 [실행별 명령](results/offline-robustness/reproduce.json)의 `ARCHIVE`는 시놀로지 스냅샷, `NEW_OUTPUT`은 별도 출력 디렉터리로 바꾼다. 당시 환경은 Python 3.10.6, MuJoCo 3.17.0, SB3 2.7.1, PyTorch 2.11.0 CPU, NumPy 2.2.6, CMA 4.4.4였다. 아래 세부 명령도 참고용이며 아카이브 생성 중 실행하지 않았다.

Use the v10 dynamic model and treat uncertain transfer parameters as hypotheses. The v16 firmware and the archived E0–E17 results remain available as references. The comparison is on CPU MuJoCo/SB3 with two downward IR channels, half-step commands and the v10 geometry in [LAB01_OPENCV.md](LAB01_OPENCV.md).

## Constraints and uncertainties

| Item | Used here |
|---|---|
| Direct lab observations | HOME encoders and photo-derived joint directions, IR white/dark IV 475/276 and I 465/183, paired +15-tick ID 16 step and a few supported responses. The two ID 16 fits gave 16–24 ms delay and rate scales 0.4–0.5 for a speed-300 supported step. |
| Policy limits | Relative to HOME, hip commands are capped at ±56 ticks and knee commands at 0 to 50 ticks of lift. The residual policy keeps the v16 FSM available and uses the existing ±8-tick steering, ±5-tick stride and ±12% timing adjustment. FSM-free pilots use their existing signed travel limit of 42 ticks. |
| Main domain randomization | Sample command delay 12–40 ms, common target-rate multiplier 0.42–0.90 with a further side multiplier 0.78–1, contact friction 0.23–0.92, torque-cap multiplier 0.58–1, IR spacing 22–36 mm and blur width 8–18 mm. Inject up to 12 ADC noise and up to 7% sample dropout. One fifth of episodes use the nominal case and other episodes may include synthetic line loss. These ranges broaden sparse supported measurements. They are stress assumptions for loaded gait. |
| Stress suite | Nominal, slower asymmetric actuator, low grip + IR noise, injected loss at 0.42 m and a combined stress case. The combined case uses 48 ms delay and 0.34/0.60 extra rate multipliers. Holdout uses six courses and two mirrored starts per scenario (seeds 310 and 311, no training starts reused). |
| Video-speed sensitivity | In a one-factor sweep at the default target rate, friction values 0.06, 0.10 and 0.14 gave 21.6, 27.0 and 32.6 mm/s. The v16 line-following video was 13.7–31.6 mm/s. This identifies a candidate speed envelope, with different control conditions and parameters that are not identifiable from the video. Do not infer a real material coefficient. Slower motor commands sometimes increased displacement in this altered contact model. |
| Phase feedback | Optional staged gait simulation uses v16's monitored joint pairs. At each lift, sweep and land, require errors ≤10 ticks with a 20 ms interval between checks. The v16-like case allows two retries. The adaptive experiment allows up to eight. Lift/sweep failures still command the knees down. The model abstracts UART and does not exercise hardware. The continuous CPG skips these stages and is evaluated separately. |

The second training mixture assigns approximately 25% of episodes to a very-low-grip speed hypothesis. The corresponding holdout uses two fixed frictions (0.08 and 0.125) and light optical noise. Residual recovery protection stops learned adjustments on ambiguous readings, turns and searches, and remembers the controller's own travel for its backtracking decision. It changes the input distribution and is compared both with and without retraining.

## Short-run policy comparison

This table uses ungated evaluation, with joint lag diagnosed separately. Each learned seed received 4,096 decisions. Cells are finishes out of 12 in each condition. An em dash indicates that this particular policy was not run in the extra speed-envelope set.

| Policy | Nominal | Slow servo | Low grip + IR | Forced loss | Combined | Speed envelope |
|---|---:|---:|---:|---:|---:|---:|
| v16 | 11 | 10 | 11 | 12 | 0 | 7 |
| PD | 12 | 9 | 10 | 5 | 0 | — |
| Prior E2 CMA-ES | 11 | 12 | 11 | 11 | 5 | 10 |
| Heuristic | 11 | 12 | 12 | 0 | 12 | — |
| Previous E4 (v10 seed 43) | 10 | 12 | 12 | 0 | 0 | — |
| E4 seed 42 / 43 | 10 / 9 | 11 / 10 | 12 / 9 | 0 / 0 | 12 / 0 | — |
| E5 IR history seed 42 / 43 | 10 / 9 | 12 / 12 | 12 / 12 | 5 / 0 | 6 / 0 | — |
| E7 continuous gait seed 42 / 43 | 12 / 12 | 12 / 11 | 12 / 12 | 6 / 6 | 0 / 6 | — |
| E9 FSM-free seed 42 / 43 | 0 / 0 | 1 / 0 | 0 / 1 | 0 / 0 | 0 / 0 | — |
| E15 asymmetric critic seed 42 / 43 | 1 / 0 | 2 / 0 | 1 / 0 | 1 / 0 | 0 / 1 | — |
| E5 seed 42 with recovery protection | 11 | 12 | 11 | 5 | 11 | 8 |
| Protected E4 + speed mixture seed 42 / 43 | 11 / 11 | 12 / 12 | 11 / 10 | 10 / 12 | 6 / 6 | 6 / 7 |

Recovery protection plus extra speed variation made E4 less brittle at forced loss in this suite, with seed-dependent effects elsewhere. The guarded E5 reached 11/12 under combined stress and recovered all 12 injected disturbances there. Typical combined-domain landed hip errors still exceeded 10 ticks in most half-steps. E9/E15 showed no consistent advantage within this budget. E7 had more landed samples with fewer than three tracked supporting feet even when it finished.

## Gait search and phase feedback

CMA-ES used two generations of six candidates, a separate six-run validation set, and the 72-run scenario suite for a held-out check. Its secondary score includes time, joint tracking, support and progress. One additional finish outranks the secondary score in the search objective. The first ungated search improved its six-run validation result from 4/6 to 6/6. Its held-out forced-loss and combined results were 0/12 each. The two-retry search raised validation from 3/6 to 4/6, with no held-out finish under either the slow-servo or combined setting with that gate.

The phase gate stopped baseline v16, prior E2 and guarded E4 seed 43 on the lift in all 12 slow-actuation runs and all 12 combined runs with two retries. Ungated finish counts conceal this simulated tracking issue. The adaptive gate restored several slow-actuation finishes within a maximum extra 160 ms per phase and preserved the same 10-tick tolerance. With eight retries, all three candidates stopped at sweep in the combined domain. Added wait changes the recovery timing and sometimes reduces completion compared with the ungated run.

| Adaptive phase gate | Nominal | Slow servo | Low grip + IR | Forced loss | Combined | Speed envelope |
|---|---:|---:|---:|---:|---:|---:|
| v16 timing | 11 | 8 | 12 | 6 | 0 | 3 |
| CMA candidate selected with the two-retry gate | 10 | 9 | 12 | 5 | 0 | 8 |
| Protected E4 seed 43 | 10 | 9 | 10 | 6 | 0 | 4 |

In the slow-actuation scenario, the adaptive rows had zero tracking stops. Timeouts and recovery failures still count. The baseline, selected CMA gait and guarded E4 remain experiment candidates. Their physical ranking requires synchronized loaded measurements.

## Example reproduction commands and next evidence

```powershell
$py = '.\.sim-venv\Scripts\python.exe'
$model = 'dist/sim/e17/cad-v10-seed42/cm530_lab01.xml'
& $py sim/robust_study.py v16 --model $model --output dist/sim/robust-v16
& $py sim/robust_study.py e4 --guarded-recovery --training-domain train-speed-envelope --steps 4096 --seed 43 --model $model --output dist/sim/robust-e4
& $py sim/robust_study.py v16 --feedback-gate --max-feedback-retries 8 --model $model --output dist/sim/robust-v16-adaptive
& $py sim/robust_gait_search.py --model $model --feedback-gate --output dist/sim/robust-cma
```

Start the next lab comparison by timing the real v16 lift/sweep/land phases and measuring encoder error at those boundaries in identical straight and pivot commands. That distinguishes the simulated gate's pessimism from a real need for adaptive waits. Record synchronized displacement and recovery before selecting learned control. Use v16 as the hardware comparator. Preserve candidate checkpoints for offline or firmware shadow replay.
