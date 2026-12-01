# Lab-02 목요일 실측 매뉴얼

2026-12-03 예정. [실험 프로토콜](LAB02_MOCAP_PROTOCOL.md) · [구현 명세](LAB02_IMPLEMENTATION.md)

## 1. 파일과 환경

시놀로지 `File Transfer/project1/lab-02`의 업로드 바이너리와 `FIRMWARE.txt`를 사용한다. Mac에서 해당 공유 볼륨을 열어 로컬 작업 폴더로 복사한다.

| 파일 | 용도 |
|---|---|
| `CM530-lab-readonly-upload.bin` | 연결, HOME encoder, 설정 범위, IR, AUX 점검 |
| `CM530-lab02-upload.bin` | 제한된 고정 보행, v16 IR 추종, 지원 상태 단일 관절 계측 |
| `CM530-v16-recovery-upload.bin` | 표준 v16 복구 및 별도의 저부하 기준 주행 |
| `CM530-v16-sweep-recovery-upload.bin` | 기존 스윕 재검사 변형 복구용 |
| `CM530-e2-cma-upload.bin` | 기존 E2 비교용 |
| `cm530-v10.xml` | S3 후보 재생용 원본 MJCF |
| `Lab02_AprilTag_Print_Kit.pdf` | ID 0–10, 100% 크기로 출력 |
| `lab02-source.zip` | 소스, 호스트 도구, 매뉴얼 |

수집만 할 때는 Python과 pyserial만 필요하다. 분석은 별도의 로컬 Python 3.10–3.12 가상환경을 쓰고 FFmpeg의 `ffprobe`가 PATH에 있어야 한다.

```sh
python3 -m venv ~/.venvs/cm530-lab02
source ~/.venvs/cm530-lab02/bin/activate
python -m pip install --upgrade pip
python -m pip install pyserial==3.5
# 분석도 이 환경에서 할 때
python -m pip install --only-binary=:all: -r sim/requirements.txt -r sim/lab-requirements.txt scipy matplotlib
ffprobe -version
```

Windows에서 소스를 직접 빌드하는 명령이다. 각 프로파일은 별도 출력 경로에 둔다.

```powershell
python build_firmware.py --profile lab02 --output dist/lab02/lab02
python build_firmware.py --profile lab-readonly --output dist/lab02/lab-readonly
python build_firmware.py --profile v16 --output dist/lab02/v16
python build_firmware.py --profile e2-cma --output dist/lab02/e2
python -m unittest discover -s sim -p 'test_*.py'
```

## 2. 업로드와 첫 부팅

로봇을 받침에 올리고 스위치에 손이 닿게 둔다. collector나 다른 터미널이 포트를 사용 중이면 닫는다. 아래에서 `Ctrl+A`, `Ctrl+S` 순으로 누르면 파일 경로를 입력할 수 있다.

```sh
picocom -b 57600 --logfile lab02-upload.log --send-cmd /bin/cat /dev/cu.usbserial-AL00RFXJ
```

1. `#`를 누른 채 리셋하고 부트로더에서 `L`을 입력한다. `Ready..`에서 선택한 **-upload.bin**을 전송한다.
2. `Success`를 확인하고 `GO`를 입력한다. Lab-02에서는 부팅 표식 `CM530 LAB02 BOOT`과 `?` 도움말의 `CM530 lab02 protocol 1+`를 확인한다.
3. `Ctrl+A`, `Ctrl+X`로 picocom을 닫고 collector를 실행한다. 첫 관찰은 read-only 이미지의 `monitor 1 100`과 `sync 1`로 확인한다. Lab-02 이미지를 올린 뒤 받침에서 한 번의 짧은 움직임을 `q`로 멈춰 착지 경로를 확인한다. 이상이 있으면 전원을 차단한다.

## 3. Run별 수집

새 run ID를 쓴다. 아래 `FIRMWARE.txt`는 패키지 경로로 바꾼다. v16 기준 주행은 `--profile v16 --role reference`와 기존 `g`, `q`를 사용한다. 비교에서는 배터리·표면·시작 위치·상세 로그 설정을 기록하고 맞춘다.

```sh
python sim/lab_collect.py --port /dev/cu.usbserial-AL00RFXJ \
  --profile lab02 --session lab-02 --run straight-off-01 \
  --role development --condition fixed \
  --firmware-commit "$(awk '/^Commit / {print $2; exit}' FIRMWARE.txt)" \
  --surface 'track mat' --notes 'supported stop checked; detail=0'
```

collector 프롬프트에는 다음 표의 앞에 `!`를 붙이지 않는다. picocom에서 명령을 직접 입력할 때만 `!monitor 1 100`처럼 `!`와 Enter를 쓴다.

| 입력 | 용도 |
|---|---|
| `?` / `home` | 프로파일 확인 / 지지된 상태에서 기준 자세. `HOME READY` 대기 |
| `monitor 1 100` | 12 AX ID 위치·토크·기기 설정 범위. 자유 재생용 초기 snapshot |
| `sync 1`, `sync 2` | 각각 3회 AUX 상승 펄스. 고정 카메라 ROI 안에 들어오게 배치 |
| `servo 16 15 300`, `servo 16 -15 300` | 받침에서 LF hip 방향별 1run씩. +15/-15는 기본 권장 측정 |
| `fixed 30 30 1 0` → `fixed 30 30 3 0` | 직진 OFF. 첫 1주기 통과 후 반복 수집 |
| `fixed -45 45 1 0`, `fixed 45 -45 1 0` | 좌우 고정 피벗, 부호와 실제 회전 방향을 기록 |
| `follow 1 0` → `follow 3 0` | IR ON 비교. 같은 시작 조건 |
| `fixed 30 30 3 1` / `follow 3 1` | 상세 AX 피드백. detail=0과 별도 run으로 저장 |
| `ir 100 20` / `q` / `quit` | IR 단독 샘플 / 동작 중지 / 로그 종료 |

- 각 보행 run은 `home` → **녹화 시작** → `sync 1` 완료 → `monitor 1 100` 완료 → **5초 이내** 보행 명령 → job 종료 메시지(버퍼가 나오는 동안 기다림) → `sync 2` 완료 → 녹화 종료 → `quit`. 몸체가 관절 스냅샷부터 첫 명령까지 정지해 있고 첫 명령 직전 영상에 보여야 한다. 생성된 run의 `overhead.mp4`로 복사한다. mov를 사용할 때 collector의 `--video overhead.mov`를 설정한다.
- 한번에 한 동작만 수집한다. 오랜 원인이 안 보이는 경우 `q`와 전원 스위치를 사용한다. time/limit/overflow나 움직임 실패 run도 원본과 종료 사유를 보존한다.
- 각 run을 시작 전에 calibration/development/validation/reference로 지정한다. 직진 OFF/ON과 양쪽 피벗은 같은 조건에서 세 번씩 목표로 한다. 센서 I/IV, 배터리, 사포 근접 사진과 견인/경사 측정은 [측정 순서](LAB02_MOCAP_PROTOCOL.md#4-실험-순서-150분-장비시간에-따라-조정)를 따른다.

### 타이밍과 로그

Lab-02 fixed/follow는 같은 v16 걷기 함수를 사용한다. Lift 42틱, Moving Speed 420, Lift/Land 각 70 ms, Sweep 25 ms + 1.6 ms/tick(정수 ms 올림)과 ±10틱·최대 3검사·검사 간 20 ms다. fixed 피벗은 이 동일한 빠른 경로이며 v16의 수동 `t`/`r` 저속 피벗과 차이가 있다. follow는 IR 샘플·FSM·텍스트 출력만큼 시간이 더 든다. 기존 lab-cal `gait`는 ±35틱 검사이며 별도 비교다.

`C`는 AX Sync Write 송신 완료, `J`는 선택 관절별 읽기 완료, `Q`는 게이트 시도·오차, `U`는 원시 IV/I ADC, `I`는 track의 기존 필터 결과다. `D`는 detail=1에서 Position/Speed/Load/Voltage를 한 번에 읽고 읽기 소요 시간을 기록한다. Speed/Load는 원시 방향 비트를 포함하고, Voltage는 0.1 V 단위다. Load는 상대 출력 지표다. `E` 코드 1=추종 지연, 2=읽기 실패, 3=라인 결정 중단, 4=버퍼 여유 부족, 5=IR 변환 실패, 6=HOME/범위 사전 검사 실패. `O`는 사용/드롭/900행 용량, `R`은 job의 최종 done/abort/fault/limit이다. `CM530 LAB02 BOOT`를 중간에 감지한 run은 동기 적합에서 제외한다.

900행 × 24 B = 21,600 B 정적 버퍼, SDK RAM 64 KiB. 새 반걸음 시작 전 200행을 예비로 남기며, `O`가 드롭과 실제 사용량을 알린다. 57600 8N1에서 5,760 B/s이고 전송은 보행 종료 뒤 한다. detail=1은 AX 응답 길이와 실패 시 재읽기를 바꿀 수 있으므로 실제 overhead는 `D` 소요시간과 phase 길이로 측정한다. 게이트는 지정된 관절만 순차 읽는다. 연속 12관절 고속 관측은 이 장비 설정의 계측 범위 밖이다.

## 4. 영상 보정과 분석

1. [인쇄 키트](Lab02_AprilTag_Print_Kit.pdf)를 100%로 출력한다. 50 mm 스케일 바 및 실제 검은 변을 재서 [태그 manifest](lab02-tags.example.yaml)에 m 단위로 적는다. 허벅지에는 15 mm 기본을 사용하고 나사에 걸리면 12 mm로 바꾼다. 카메라를 움직이지 않고 치수 및 방향을 잰 바닥 태그가 최소 두 개 보이는 기준 사진을 찍는다. 태그 꼭짓점은 **인쇄 기준 좌상·우상·우하·좌하** 순이다.
2. 영상과 동일한 해상도·초점의 체크보드 사진 8장 이상으로 기존 도구 `python sim/lab_video.py intrinsics board1.jpg board2.jpg ... --columns COLS --rows ROWS --square-m METRES --output intrinsics.json`를 실행한다. 실제 내부 코너 수와 칸 간격을 넣는다. [카메라 템플릿](lab02-camera.example.json)에 출력의 `camera_matrix`, `distortion`, `image_size_px`와 ground reference 파일을 넣는다. 각 영상의 실제 AUX 펄스 두 범위와 사각 ROI `[x,y,width,height]`를 기입한다. `ground_reference_image` 대신 기존 형식의 `ground_xy_m` 및 `ground_pixels`를 사용할 수 있다.
3. `tag_from_body`는 차체 기준 원점과 축을 태그 좌표계로 옮기는 강체 4×4 행렬이다. 확인된 치수·방향을 적고 모르면 비워서 vision-only로 먼저 검사한다. 허벅지 태그 법선은 실제 부착 평면과 평행성을 확인한 경우에만 입력한다. 애매한 PnP와 가림은 QC에 남긴다. 짧은 영상이라도 15 mm 태그가 12 px 미만이거나 모호한 프레임이 많으면 가깝게 재촬영한다.
4. HOME encoder 파일은 `python sim/live_pose.py HOME_RUN/pose_stream.csv --capture-name home --set-neutral --export-calibration joints.yaml`으로 생성할 수 있다. `sign`, `q_ref_rad`, 모델 매핑 및 설정 범위를 검토·기입한다. HOME 영상은 role=calibration으로 찍고, 분석 시 `--home-window START END`로 `home-axis.json`을 만든다. 별도의 동기된 지원 step에는 `--home-axis home-axis.json --fit-axis TAG_ID --fit-servo`를 사용한다. 이 결과로 장착 방향과 encoder 부호를 검토한다. 가동 범위나 동역학을 자동 적용하는 기능은 없다.

**QC 먼저**

```sh
python sim/lab02_analyze.py --run real_data/lab-02/runs/straight-off-01 \
  --calibration camera-off01.json --tags tags.yaml --mode qc --output derived/off01-qc
```

`sync_quality.json`에서 clock·잔차·drift, `report.json`에서 coverage 및 reset/drop, `visual_tags.csv`에서 작은 태그와 모호성을 확인한다. 동기 실패 시 영상 자세를 보존하고 동기 재생은 보류한다. 10–20 ms를 비교하려면 프레임 주기·동기 오차·순차 읽기 공백을 먼저 확인한다.

**동기화·골격·Twin 비교 한 번에**

```sh
python sim/lab02_analyze.py --run real_data/lab-02/runs/straight-off-01 \
  --calibration camera-off01.json --tags tags.yaml --joints joints.yaml \
  --home-axis home-axis.json --model cm530-v10.xml \
  --candidate v10 low-grip-edge pad high-torsion-edge --output derived/off01
```

- `skeleton-overlay.mp4`와 `skeleton-3d.html`에서 태그 관측(초록)과 FK 추정(황색)을 확인한다. 허벅지 태그만으로 무릎 자세·발 접촉·slip을 관측할 수 없다. 발 위치는 필요한 엔코더가 있는 시간만 표시한다. MP4는 CFR 보기용이고 CSV와 3D 플레이어는 원본 PTS를 사용한다.
- `joined_joints.csv`·`joint_residuals.csv`는 목표/encoder/영상과 가상 태그 잔차, `halfsteps.csv`는 A/B dx/dy/yaw/duration, `ir-steering-gate.png`는 공통 MCU 시각의 IR/조향/게이트 비교다.
- `command-replay-*.csv`·`command-tags-*.csv`는 초기 상태를 한 번만 쓴 자유 동역학 예측이다. 선택적 `--actuator`는 미리 정한 delay/rate/lag JSON을 읽으며 기본은 지연·추가 lag 0, rate 배율 1이다. `--track track.json`의 `{"xy_m":[[0,0],[1,0]]}`는 조사된 세계 좌표의 예시 형식이며 선택 시 자율 v16 결과를 별도로 생성한다. 자율 비교에는 명목 IR 광학과 별도의 actuator 근사가 적용된다.
- `python sim/lab02_compare.py derived/off01 derived/on01 --output derived/off-on`으로 쌍을 비교한다. `--objective objective.json`은 사전 등록한 `roles`, `measurement_scales`의 `xy_rms_m` / `yaw_rms_deg`로 동결 후보를 비교한다. 검증 run은 다른 역할과 분리한다. 동의한 측정 불확실성 없이 실측 물성 최적화를 시작할 근거는 아직 없다.
- ROBOTIS 도면·STEP을 반영한 [별도 Twin 후보](ROBOTIS_TWIN.md)는 기존 v10과 따로 분석한다.
- MCU 상태와 영상 관측으로 설정한 기구학 재생과 자유 예측은 해석이 다르다. 현재 보정 지원은 HOME·축과 받침 서보 응답, 동결 물리 후보 평가까지다. 부하별 토크–속도·마찰·COM 역추정, 발 slip 모델 적합과 독립 실물 검증은 대응 측정 후 수행한다.

## 5. 검증과 백업

- Windows WinARM으로 Lab-02와 기존 프로파일을 빌드했다. 기존 5개 프로파일은 병합 직전 소스에서 새로 빌드한 이미지와 바이트 단위로 일치했다. Python 테스트 28개, C mock 3종, 합성 MP4/LED·AX 로그 파싱·자유 재생을 확인했다.
- 실물 부트로더 업로드, 정지/착지, 통신 오버헤드, 태그 검출률, 실제 트랙 좌표와 축 정밀도는 목요일에 확인한다. 먼저 짧은 안전 검사와 QC를 마친다.
- `real_data/lab-02` 원본을 시놀로지에 복사하고 로그·동영상 해시와 run ID를 확인한다. raw 영상과 기기 로그는 공개 Git에 올리기 전에 별도 검토한다.
