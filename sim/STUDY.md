# 두 IR 센서로 보행과 조향 최적화

CM-530과 하향 IR 두 개를 기준으로 한 MuJoCo 실험입니다. E2는 고정된 보행 설정만 바꾸고, E3~E7은 일반 라인 추종 구간에서 한정된 조향·보행 명령을 더합니다. 코너, 이탈 복귀, 정지는 v16 근사 FSM에서 판단합니다. 직접 관절 목표를 출력하는 E8은 시뮬레이션 전용 비교입니다.

## 비교 결과

탐색·학습 코스와 별도로 **평가 12회**는 코스의 X/Y 축척을 `0.91/1.13`으로 바꾸고 시드 `110~111`을 사용했습니다. **추가 감사 24회**에서는 축척 `1.08/0.89`, 시드 `120~123`을 사용했습니다. 두 평가 모두 각 코스의 좌우 방향을 포함합니다. 시간은 추가 감사에서 완주한 주행의 중앙값입니다.

| 실험 | 평가 완주 | 추가 감사 완주 | 완주 중앙값 |
|---|---:|---:|---:|
| E0 v16 근사 | 8/12 | 17/24 | 71.57초 |
| E1 PD + FSM | 9/12 | 17/24 | 74.21초 |
| E2 CMA-ES 보행 설정 + FSM | 11/12 | 19/24 | 60.61초 |
| E3 기존 직선 PPO 조향 보정 | 9/12 | 18/24 | 72.25초 |
| E4 가변 보폭·주기 PPO, 학습 시드 42 | 11/12 | 22/24 | 61.78초 |
| E4 가변 보폭·주기 PPO, 학습 시드 43 | — | 16/24 | 67.11초 |
| E2 보행 + E4 시드 42 정책 | — | 22/24 | 47.53초 |
| E5 최근 8개 입력 PPO | 8/12 | — | — |
| E6 교사-학생 경량 정책 | 10/12 | 17/24 | 73.26초 |
| 코스·차체 자세를 쓰는 E6 교사 | 8/12 | — | — |
| E7 연속 위상 보행 + PPO | 9/12 | — | — |
| 연속 위상 보행 + FSM | 7/12 | — | — |
| E8 직접 관절 제어 PPO | 0/12 | — | — |

E2는 시작점 v16과 CMA-ES 후보 32개를 개발 코스에서 비교했습니다. 상위 후보 8개와 v16을 시드 `60~61` 및 축척 `1.04/0.96`의 검증 코스에서 다시 평가해 한 설정을 골랐습니다. 선택값은 **보폭 35틱, 발 올림 45틱, Moving Speed 368, 들어 올림 91.74ms, 착지 78.45ms, 스윕 고정 대기 11.77ms, 이동당 추가 대기 1.449ms/틱**입니다. 검증 코스에서 11/12를 완주했고 v16은 8/12였습니다. 실물 적용 전에는 발 끌림과 실제 목표 도달 시간을 확인해야 합니다.

E4는 최근 두 반걸음의 좌우 IR, 직전 행동, tripod 위상과 스윕 중 확인한 방향을 입력받습니다. 일반 추종 중 조향 ±8틱, 기준 보폭 ±5틱, 단계 대기 ±12%를 조절합니다. E5는 같은 동작을 최근 여덟 반걸음의 기록으로 학습합니다. E6은 코스와 차체 위치를 아는 교사의 행동을 모방하고, 평가에서는 E5와 같은 관측만 씁니다. E7은 좌우 보폭을 출력하는 정책에 연속 위상 tripod를 결합합니다. PPO와 교사-학생 실험의 초기 예산은 각각 8,192회입니다. 학습 시드 42와 43은 E4에서 완주율 차이가 커서 실물 검증 순서는 **v16 → E2 → E4**로 잡습니다. E2+E4의 감사 결과는 학습된 정책의 기준 보행을 나중에 바꿔 시험한 값입니다.

## 외란 시험

각 조건에서 추가 시드 `130~131`과 코스 축척 `0.96/1.07`을 사용했습니다. IR 조건은 표준편차 12 ADC 잡음과 8%의 흰색 읽기, 구동 조건은 왼쪽 목표 이동 속도 35% 감소와 바닥 마찰 0.60을 가정합니다. 강제 이탈은 시작 후 42cm 지점에서 차체를 좌우 6.5cm와 약 9.7도로 순간 이동시킵니다. 이 가정값들은 실물 로그로 맞추기 전의 민감도 시험입니다.

| 제어기 | 기본 완주 | IR 잡음 완주 | 구동 외란 완주 | 강제 이탈 후 완주 | 라인 재검출 |
|---|---:|---:|---:|---:|---:|
| E0 v16 근사 | 10/12 | 9/12 | 10/12 | 4/12 | 6/12 |
| 센서값에 따른 고정 가감속 규칙 | 5/12 | 6/12 | 2/12 | 4/12 | 12/12 |
| E2 CMA-ES 보행 설정 | 8/12 | 10/12 | 11/12 | 6/12 | 12/12 |
| E4 PPO, 학습 시드 42 | 8/12 | 10/12 | 9/12 | 11/12 | 12/12 |
| E2 보행 + E4 시드 42 정책 | 11/12 | 11/12 | 9/12 | 10/12 | 12/12 |

재검출은 이동 이후 FSM이 복귀 상태에서 라인 추종 또는 코너 판단으로 돌아온 횟수입니다. 실제 센서 읽기, UART 출력과 DYNAMIXEL 피드백은 보드에서 시간을 재야 합니다. MuJoCo 시드 100의 v16 직선·코너 주행에서는 스윕이 약 40%, IR 읽기가 약 19%였습니다. `--contacts`를 켜면 스윕 중 연속 샘플에서 바닥에 닿은 발의 수평 이동도 기록합니다. 시드 100에서 접촉 발·샘플당 약 0.17mm였습니다. 이 값은 모델의 접촉 마찰에 의존하는 지표이며 CMA-ES 순위에는 사용하지 않았습니다.

## Windows에서 재현

저장소 루트에서 가상환경을 만든 뒤 실행합니다. 새 CMA-ES 의존성을 받으려면 기존 가상환경에도 `requirements.txt`를 설치합니다.

```powershell
$py = '.\.sim-venv\Scripts\python.exe'
& $py -m pip install -r .\sim\requirements.txt
& $py .\sim\optimize.py --generations 4 --population 8 --finalists 8 --output dist/sim/optimization-validated.json
& $py .\sim\train.py --steps 4096 --seed 16
foreach ($method in @('e1', 'e3', 'e4', 'e5', 'e6', 'e7', 'e8', 'cpg', 'teacher')) {
    & $py .\sim\learning.py $method --steps 8192
}
& $py .\sim\learning.py e0 --suite audit --output dist/sim/audit
& $py .\sim\learning.py e1 --suite audit --output dist/sim/audit
& $py .\sim\learning.py e2 --suite audit --gait-report dist/sim/optimization-validated.json --output dist/sim/audit
& $py .\sim\learning.py e3 --suite audit --output dist/sim/audit
& $py .\sim\learning.py e4 --suite audit --checkpoint dist/sim/study/e4.zip --output dist/sim/audit
& $py .\sim\learning.py e4 --suite audit --seed 43 --output dist/sim/study-seed43
& $py .\sim\learning.py e6 --suite audit --checkpoint dist/sim/study/e6.pt --output dist/sim/audit
& $py .\sim\learning.py e4 --suite audit --checkpoint dist/sim/study/e4.zip --gait-report dist/sim/optimization-validated.json --output dist/sim/audit-combined
& $py .\sim\stress.py --controllers v16 heuristic e2 e4 combined --gait-report dist/sim/optimization-validated.json
& $py .\sim\benchmark.py --tracks straight corner --controllers v16 --seeds 100 --contacts --output dist/sim/profile.json
& $py .\sim\fit_servo.py --synthetic
```

실물 서보 보정용 `fit_servo.py --input <로그.csv>`는 `time_ms,joint,goal_ticks,present_ticks,speed` 열을 읽습니다. 각 관절에서 목표 변화 시각과 실제 위치를 함께 기록하면 명령 지연, 응답 속도 배율과 위치 지연을 추정할 수 있습니다. 인공 잡음을 넣은 합성 응답에서 두 관절의 입력 파라미터를 복원했고, 위치 오차 RMSE는 0.70틱과 0.86틱이었습니다. 실물 모델을 보정하려면 공중과 지면 접촉 조건의 측정 로그가 필요합니다.

## 실험실 A/B용 펌웨어

기준 파일은 v16 릴리스의 `CM530-track-v16-upload.bin`입니다. E2 후보는 다음 명령으로 빌드하고 생성된 `dist/lab/e2-cma/CM530-upload.bin`을 `CM530-track-e2-cma-upload.bin`으로 복사합니다. 보드에 전송할 파일은 ByteSum이 붙은 `*-upload.bin`입니다. [v16 기준 파일](https://github.com/viokorea/cm530-hexapod-line-tracer/releases/tag/v16)

```powershell
python .\build_firmware.py --profile e2-cma --output dist/lab/e2-cma
```

E2는 `g` 추종 시 기준 보폭 35틱을 사용하며 발 올림 45틱, 속도 368, 들어 올림·착지 대기 92/78ms, 스윕 고정 대기 12ms와 1,449µs/틱을 적용합니다. 터미널 배너는 `CM530 tripod track demo E2 CMA-ES`입니다. 보행 명령 `w`는 보폭 36틱의 한 주기 동작 점검용입니다. 기본 빌드의 v16 바이너리가 기존 릴리스와 일치하고 E2의 ByteSum이 맞는 것을 확인했습니다.

[macOS 전송 절차](../README.md#macos-전송과-주행)에 따라 v16에서 출발점과 기준 기록을 잡습니다. E2를 올린 뒤 `o`로 초기 자세를 맞추고 `i`로 센서(왼쪽 IV, 오른쪽 I)를 확인합니다. `w`로 한 주기 동작을 확인한 뒤 `g`로 짧은 직선, 90도 코너, 전체 트랙 순서로 시험합니다. 두 버전의 정식 비교는 같은 출발선·배터리 조건에서 3회씩 시행하고, `s`로 기록을 시작한 뒤 `g`로 출발하고 종료 시 `q`, `x` 순서로 입력합니다. 완주 시간, 이탈·복귀, 도달 시간 초과와 수동 정지 시점을 버전별 로그와 함께 남깁니다.
