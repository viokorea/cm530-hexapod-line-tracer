# Lab-02 — Multi-AprilTag Digital Twin Identification

2026-12-02 계획 / 다음 실측 세션 2026-12-03 예정. **설계 및 구현 요청이며 계측 기능 완료 또는 실물 검증 결과가 아니다.** [Lab-01 데이터 프로토콜](LAB_DATA_PROTOCOL.md), [가설 중심 연구 방법](RESEARCH_METHOD.md), [S0–S3 물리 연구](PHYSICS_STUDY.md), [사전등록](PHYSICS_PROTOCOL.md)을 따른다. 기존 Lab-01 원본과 v16 펌웨어는 보존한다.

현장에서 실제로 사용하는 명령과 빌드 확인 결과는 [목요일 실측 매뉴얼](LAB02_FIELD_MANUAL.md)에 있다.

## 목적

이번 실측의 목적은 새 제어기의 최고 성능 경쟁이 아니라 실제 골격의 동적 움직임, 액추에이터 부하와 접촉, 조향 위빙을 동시에 관측하여 Digital Twin을 보정하고 독립적으로 검증하는 것이다. S3의 기존 v10, 저마찰 edge, pad, 강한 비틀림 edge는 고정 비교 모델이며 어느 것도 검증된 실제 물성으로 취급하지 않는다.

명령 → AX-12A goal/present → 실제 허벅지 자세 → 차체/발 움직임 → IR/조향을 공통 시간축에서 비교한다. 카메라와 태그는 외부 계측 장치일 뿐 대회용 정책 입력은 아니다.

## 1. 태그 배치 및 준비

태그 가족: AprilTag tag36h11. 기존 ID 0–4 배정을 유지한다.

| 위치 | Tag ID | Hip / Knee AX-12A ID | Tripod |
|---|---:|---|---|
| 몸체 중앙의 고정 평면 | 0 | — | — |
| 바닥 기준점 | 1–4 | — | — |
| LF 허벅지 | 5 | 16 / 6 | A |
| LM 허벅지 | 6 | 12 / 1 | B |
| LR 허벅지 | 7 | 5 / 9 | A |
| RR 허벅지 | 8 | 4 / 14 | B |
| RM 허벅지 | 9 | 11 / 10 | A |
| RF 허벅지 | 10 | 2 / 3 | B |

- 실제 부착면을 확인하고 허벅지의 회전하는 링크에 강체로 고정한다. 몸체에 고정된 서보 케이스에 잘못 붙이지 않는다. 관절, 배선, IR, 환기, 발 접촉을 방해하지 않는다. 방향을 가급적 일정하게 하고 사진과 부착 오프셋을 기록한다.
- 태그 크기는 Lab-01 실측과 [사진 기반 CAD](lab_cad.py)를 기준으로 재설계한다. Hip–Knee 약 60 mm, Knee–접촉점 약 120 mm는 실측 추정이며, 차체 116 × 80 mm 및 허벅지의 흰색 connector 21 × 25 × 4 mm는 CAD 근사값이다. connector의 실제 연속 평탄면은 나사, 구멍, 배선 등으로 더 작을 수 있다. 현장에서 확인 전 부착 가능을 확정하지 않는다.
- tag36h11의 검은 검출 외곽 8 module에 흰 여백 각 1 module을 확보하면 최소 종이 폭은 검은 한 변의 1.25배다. 다음 표의 크기는 검은 외곽 기준이며 종이 크기와 구분한다.

| ID | 검은 한 변(mm) | 흰 여백 포함 최소 한 변(mm) | 용도 |
|---|---:|---:|---|
| 0 | 50 | 62.5 | 차체 기본 |
| 0 | 40 / 60 | 50 / 75 | 차체 대체 |
| 1–4 | 80 | 100 | 기존 바닥 태그 재사용 가능 |
| 5–10 | 15 | 18.75 | 허벅지 기본, 21 × 25 mm CAD 면 기준 |
| 5–10 | 12 | 15 | 나사·공간 간섭 시 대체 |
| 5–10 | 16 | 20 | 실제 평탄면이 충분할 때만 |

- 허벅지의 20–30 mm 검은 태그는 기본 인쇄 목록에서 제외한다. 15 mm 검은 태그는 여백 포함 18.75 mm로 명목 21 mm 폭에 2.25 mm 총 여유만 남는다. 나사나 구멍에 걸치지 않는 위치를 확인하고 평탄하게 부착한다. 회전축 피팅을 위해 축에서 가능한 멀리 두되 링크 외부로 돌출시키지 않는다. 여백을 잘라 크기를 억지로 맞추지 않는다.
- 모든 크기는 100% 인쇄하고 검은 외곽을 자로 재서 manifest에 실제 사용 크기를 mm 또는 m 명시 단위로 기록한다. 각 허벅지 ID별 크기 대체본은 별도로 출력하되 같은 ID 두 개를 동시에 붙이지 않는다. 인쇄용 자료에 크기/ID 라벨과 스케일 확인선을 태그 여백 외부에 배치한다.
- 이전 50 mm 몸체 태그의 영상 크기 약 59–72 px를 단순 비례 적용하면 15 mm 태그는 약 18–22 px에 불과할 수 있다(높이/거리 차이는 별도). 작은 태그의 유효 각도 정밀도가 부족하면 카메라를 가까이 하거나 4K 촬영 및 짧은 구간/정지 캘리브레이션을 사용한다. 실제 프레임의 tag pixel width, 검출률, 정지각 변동, reprojection error로 판단한다.
- 고정 상단 카메라, 가능하면 4K 및 60 fps(둘 다 불가능하면 해상도와 프레임률을 검출률/동기 정밀도로 선택), 빠른 셔터와 충분한 조명. 초점·줌 고정. 실제 영상에서 작은 태그의 검출률/픽셀 크기/각도 오차를 확인하고, 불충분하면 촬영 범위를 좁혀 짧은 구간을 반복한다. 4K/60fps를 장비가 지원한다고 가정하지 않는다.
- 바닥 태그의 실제 꼭짓점 XY, 방향, 크기를 기록하고 넓게 분산한다. 트랙 중심선 및 스케일을 기록한다. 카메라 내부 파라미터/왜곡과 외부 자세를 보정한다. 바닥 homography를 높이가 다른 몸체·허벅지에 그대로 적용하지 않는다. 평면 PnP의 모호성, 태그 기울기/가려짐을 고려한다.
- 사포의 접촉 면적·위치·마모를 근접 촬영한다. 발끝 slip과 knee 움직임은 보조 측면 영상 또는 별도 가시 마커로 관찰한다. 허벅지 태그만으로 knee 각도, 발 접촉 여부/힘, 실제 3D 발끝을 직접 측정했다고 주장하지 않는다.

## 2. HOME과 동적 골격 캘리브레이션

1. 안정된 지지대에서 read-only로 HOME의 12관절 encoder snapshot을 저장한다. 모든 태그와 실제 회전축이 보이도록 정지 영상/사진을 수집한다. 각 태그의 크기, 링크 상대 위치/방향, HOME 높이, 관절 방향과 기준 tick을 기록한다.
2. 검증된 안전 범위 안에서 Hip을 하나씩 양방향으로 움직이고 나머지는 고정한다. 우선 기존 지원되는 ±15 tick / speed 300, 정지 구간과 반복을 포함한다. 충분한 각도 범위가 안전하게 확보될 때만 축 위치 피팅에 사용한다. 실물 부호를 검증하며 하드 스톱이나 무리한 변위를 시도하지 않는다.
3. 차체 자세 T_WB와 태그 자세 T_WTi로 T_BTi = inverse(T_WB) * T_WTi를 계산한다. HOME의 상대 자세와 회전축 기준으로 link angle을 추정한다. 평면 yaw 차이는 축이 수직이라는 가정에서만 유효하며 angle wrapping을 처리한다.
4. 차체 좌표계의 tag center trajectory에 원/축 모델을 피팅해 hip 중심, 방향, tag-to-link transform을 추정한다. 작은 원호, 투영 오차, 프레임 탄성 및 태그 부착 오차가 있으면 신뢰구간/잔차를 보고한다. 한 장의 HOME 사진이나 소각도 원호만으로 회전축을 확정하지 않는다.
5. encoder tick → angle 변환은 per-joint HOME/sign 및 300°/1023 명목 스케일을 사용하되 영상으로 검증한다. 목표각−encoder와 encoder−visual angle을 별도로 기록한다. 후자의 차이는 백래시/프레임 유격뿐 아니라 시각 계측 및 타임싱크 오차도 포함한다.

## 3. 동기화 및 로그 계약

기존 lab-readonly/lab-cal 및 lab_collect/lab_video를 우선 재사용한다. 실제 지원 명령은 [LAB_DATA_PROTOCOL.md](LAB_DATA_PROTOCOL.md)와 빌드/도움말에서 확인한다. 기능이 없는 명령을 있다고 가정하지 않는다.

- 매 run은 고유 ID, MCU monotonic time, 실제 video frame PTS, phase/halfstep ID 및 start/end AUX flash를 보존한다. 중간 sync가 안전하게 구현 가능한 경우 추가한다. LED edge를 검출하여 t_mcu = a*t_video + b를 적합하고 잔차/드리프트/프레임 해상도를 보고한다. 이미 동작하는 sync 1/2를 우선 사용한다.
- commands/phase_events: goal ticks, 실제 left/right travel, stride/lift/speed, Lift/Sweep/Land 시작·끝, gate 검사·재시도·abort, FSM/IR 판단. 기존 raw serial은 보존한다.
- joint_feedback: joint ID, read 시작/완료 timestamp 또는 실제 기록 시각, present position, goal, speed setting, 가능하면 Present Speed(38), Load(40), Voltage(42), Temperature(43), valid. Load는 직접 토크가 아닌 내부 추정 지표다. 12개 순차 읽기를 동시 샘플로 간주하지 않는다.
- IR: 좌 IV / 우 I raw ADC 및 실제 sample timestamp. 케이블/전압/조명/표면/초기 자세 및 firmware commit 기록.
- visual: tag ID, frame index, video PTS, mapped MCU time, 검출 코너, camera/world pose, body-relative pose, reprojection error, valid 및 실패 사유. 지원되는 detector quality만 기록하며 존재하지 않는 confidence를 만들지 않는다.
- missing/occluded sample은 null/blank 및 invalid로 기록. 긴 gap을 보간해 실제 관측으로 둔갑시키지 않는다. 순차 읽기와 sync 오차가 분석하려는 10–20 ms 현상보다 크면 해당 지연은 미식별로 보고한다.
- 상세 telemetry와 저부하 performance run을 분리하고 실제 주기/통신 오버헤드를 비교한다. 안전 검사와 stop을 유지한다. 57600 baud 및 AX bus 읽기 시간을 고려해 필요시 소수 관절을 고속 기록하고 반복으로 보완한다.

제안 저장 구조 (기존 스키마 호환 유지):
```
real_data/lab-02/
  calibration/{camera.json,tags.yaml,home_snapshot.csv,axis_fit.json}
  robot/{dimensions.yaml,foot_photos/,tag_mount_photos/}
  track/{dimensions.yaml,overview.jpg}
  friction/{samples.csv,photos/}
  runs/<run_id>/
    metadata.yaml
    serial_raw.log
    commands.csv
    joint_feedback.csv
    ir.csv
    phase_events.csv
    sync_events.csv
    overhead.mp4
    side.mp4                 # optional
    visual_tags.csv          # derived
    link_pose.csv            # derived
    pose.csv                 # derived; retain old parser compatibility
    sync_quality.json        # derived
```

태그 manifest는 family, id, leg/link, motor_id, actual_black_size_m, mount_transform/uncertainty, calibration source를 포함한다. fit/validation 역할을 run 전에 지정한다.

## 4. 실험 순서 (~150분, 장비/시간에 따라 조정)

| 순서 | 분 | 작업 | 산출물 |
|---|---:|---|---|
| 1 | 20 | 태그 부착, 고정 카메라, 바닥/몸체 보정, HOME, sync/stop smoke test | 검출률·정지 노이즈·sync 잔차 |
| 2 | 20 | 사포 샘플 마찰, 발 사진, 질량/IR 치수 | 접촉 물성/기구 제약 |
| 3 | 25 | 받침 상태 hip별 양방향 step 및 knee/encoder 보충 | 축/중립각, 영상-encoder 관계 |
| 4 | 20 | v16 파라미터 고정 개루프 직진 3회 이상 | A/B Δx, Δy, Δyaw, joint trace |
| 5 | 15 | 좌우 고정 pivot 각각 3회 목표 | 접촉·회전 차이 |
| 6 | 20 | 바닥 부하 상세 telemetry 및 phase timing | 추종 오차, Load/voltage, slip |
| 7 | 20 | 동일 시작 조건 조향 ON 직선 3회 이상, IR 경계 측정 | 기계적 위빙 대비 제어 위빙 |
| 8 | 10 | 자료 검증/백업 | manifest, 누락/실패 로그 |

실제 장비와 중복 측정 여부에 맞춰 조정한다. 최우선은 usable synchronized data (body + hips + phase/encoder), 조향 OFF/ON 및 좌우 피벗의 matched runs, 사포·부하 데이터다. 카메라가 불안정하면 먼저 이를 해결한다. 미완료 항목을 임의값으로 채우지 않는다.

- 개루프는 기존 lab-cal의 bounded gait 명령을 사용해 한 cycle부터 안전 확인, 이후 3–5 cycles. 폐루프는 lab-cal track의 기존 제한을 지킨다. v16 release와 계측 프로파일의 타이밍/검사 차이를 기록하며 실제 v16 저부하 기준 주행을 별도로 보존한다. 보폭 30 / lift 42 / speed 420은 기존 기준값이며 실물 허용범위 확인 후 사용한다.
- 사포와 동일 재료/바닥 시험편으로 정지 마찰 경사각 또는 수평 견인, 동마찰 일정속도 수평 견인. 하중, 방향, 반복, 바닥/테이프를 기록한다. 로봇 전체를 기울이지 않는다. 샘플이 없으면 사진과 실제 지지발 slip을 기록하고 마찰계수는 미측정으로 남긴다.
- 시간 여유 시 동일 lift/speed에서 안전 확인된 보폭 25/30/35 비교로 물리 모델 민감도 검증. 초기각/배터리/조명/표면을 통제하고 OFF/ON 비교 순서를 교차한다. 정책 배포보다 데이터 질을 우선한다.

## 5. 분석 및 판정

- H01: 같은 command의 직진/회전과 발 slip을 함께 비교. S3 후보의 속도만 아니라 실제 사포 마찰 범위와 모터 추종이 양립하는지 확인.
- H02: HOME 및 실제 링크 궤적과 MuJoCo Jacobian/축을 비교. 개루프 A/B별 횡변위·yaw와 drift 제거 RMS를 비교하며 영상 측정 불확실성을 반영.
- H03/H05: goal→encoder→visual 응답, 부하/무부하 및 좌우 차이, phase별 10 tick 도달 시각, 재시도와 정지. encoder 정상/visual 불일치가 구조적 결함이라고 단정하지 않는다.
- H04: OFF/ON matched contrast, IR 오차→조향 명령→body yaw/횡오차의 시간 관계. IR 조향이 위빙을 억제하는 경우도 보고한다.
- MuJoCo에서 실제 command sequence를 동일 timing과 초기조건으로 재생. body 및 link pose를 같은 좌표계·타임스탬프·측정가능 지표로 비교한다. 필요시 virtual tags를 동일 link transform에 배치하여 관측 파이프라인도 테스트한다.
- 먼저 고정 후보를 비교하고 보정용 run으로 물리 파라미터 추정. 분리된 run의 궤적/위빙/추종/실패 및 보폭 민감도에서 검증한다. 반복 변동/계측 정밀도 기반 판정 기준을 fitting 전에 정한다. 단일 최적 물성 대신 필요시 ensemble 유지.

## 구현 및 분석 상세 지침

[LAB02_IMPLEMENTATION.md](LAB02_IMPLEMENTATION.md)를 방문 전 구현의 상세 실행 명세로 사용한다. 기존 lab-cal과 v16 검사 차이, 실제 측정 상태 재생과 자유 동역학 명령 재생의 구분, 기구학 → 액추에이터 → 접촉 동역학 → 독립 검증 순서, 영상과 로그의 통합 CLI 요구사항을 정의한다. 아래 기존 준비 항목과 함께 적용한다.

## 6. Codex 방문 전 구현 및 검증 요청

1. 기존 collector/video/firmware 기능을 감사하고 사용 가능한 명령과 missing fields를 기록한다.
2. 실제 tag36h11 0–10 인쇄용 자료 및 per-tag calibration manifest template 생성. 실제 크기 및 ID를 프로그램으로 검출 검증한다.
3. lab_video 확장 또는 별도 multi-tag analyzer: 6DoF body/link pose, body-relative orientation, axis fit, 검출 quality, LED sync, telemetry join, 누락 처리. 기존 ID0 분석을 깨뜨리지 않는다.
4. 기존 phase/encoder read를 우선 활용하고 필요한 경우 별도 계측 프로파일/collector에 Speed/Load/Voltage 및 실제 읽기 시각을 추가한다. v16/E2/main 및 안전 검사 유지. 지원하지 않는 telemetry는 결측으로 둔다.
5. 동일 시간축의 goal/encoder/visual angle, relative load, IR/steering, phase, body trajectory/yaw와 real-vs-sim overlay 생성.
6. Synthetic known-transform/angle, mixed-size tag, occlusion, clock offset/drift, angle wrap, dropped/out-of-order reads, old parser compatibility 테스트. 기존 firmware build/host tests, 안전 stop 검사, 측정 오버헤드 확인. 장비 없는 테스트는 실물 검증으로 표시하지 않는다.
7. 실험별 명령 cheat sheet, 기록 양식, 유효성 점검 및 NAS 백업 계획 생성. 실제 현장 명령과 준비물은 구현 확인 후 확정한다.

이번 세션은 S3의 실측 기반 보정/독립 검증을 위한 데이터 획득이다. 현재의 CAD와 S0–S3 결과는 보존하며 S4 대규모 제어 최적화는 검증 가능한 범위가 확보된 이후 진행한다.
