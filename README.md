# CM-530 Hexapod Line Tracer

ROBOTIS CM-530과 AX-12A 모터 12개를 사용하는 육족 라인 트레이서 펌웨어입니다. v16은 tripod 보행, 포트 I·IV의 IR 데이터 수집, 급커브 회전, 라인 이탈 후 되짚기·회전·곡선 탐색을 지원합니다. 학교 예제에서 사용한 CM-530 초기화 코드와 ROBOTIS Embedded C SDK를 기반으로 합니다.

## Windows 빌드

Python 3, WinARM 2008, ROBOTIS Embedded C (CM-530) SDK의 `01 LED` 예제가 필요합니다. WinARM의 MSYS 호환성 설정은 [ROBOTIS CM-530 SDK 문서](https://emanual.robotis.com/docs/en/software/embedded_sdk/embedded_c_cm530/#getting-started)를 참고하세요.

```powershell
python .\build_firmware.py --sdk "C:\path\to\sdk\01 LED" --winarm "C:\path\to\WinARM"
```

빌드 스크립트는 임시 작업 폴더를 사용하고 `dist/CM530.bin`과 `dist/CM530-upload.bin`을 생성합니다. `CM530-upload.bin`에는 CM-530 부트로더 전송용 ByteSum 1바이트가 포함됩니다.

## macOS 전송과 주행

전송 파일을 맥으로 복사하고, 파일이 있는 폴더에서 USB 시리얼 장치에 연결합니다. `/dev/cu.usbserial-XXXX`를 실제 포트 이름으로 바꾸세요.

```sh
picocom -b 57600 --logfile ir-track-v16.log --send-cmd /bin/cat /dev/cu.usbserial-XXXX
```

1. `#`을 누른 채 CM-530을 리셋해 부트로더에 진입합니다. `L`을 입력하면 기존 프로그램 영역을 지우고 입력을 기다립니다.
2. `Ready..`가 뜨면 `Ctrl+A` 다음 `Ctrl+S`를 눌러 `CM530-upload.bin`을 전송합니다. `Success` 후에 `GO`를 입력합니다.
3. `o`를 눌러 초기 자세로 이동합니다. `HOME READY` 후 `g`를 누르면 라인을 추종하고, `q`를 누르면 발을 내려놓고 멈춥니다.
4. `s`와 `x`는 IR 기록 시작과 종료입니다. `w`는 직진 한 주기, `t`는 시계 방향, `r`은 반시계 방향의 제자리 회전입니다.

현재 프로젝트는 왼쪽 IR 센서를 포트 IV, 오른쪽 센서를 포트 I에 연결합니다. `i`로 각 포트의 원시값을 확인할 수 있습니다. USB 업로드는 [CM-530 부트로더 문서](https://emanual.robotis.com/docs/en/software/embedded_sdk/embedded_c_cm530/#boot-loader)와 [ROBOTIS ByteSum 문서](https://emanual.robotis.com/docs/en/software/rplus1/terminal/#bytesum)를 참고하세요.

## 현재 기준선

v16은 직진 보폭 설정 30틱과 AX-12A Moving Speed 설정 420을 사용합니다. 보행 중에는 좌우 앞 허벅지의 실제 위치와 목표 위치를 같은 반걸음에서 비교합니다. IR CSV는 `sample,position,motion,phase,ir_I,ir_IV` 순서이고, 조향 판단은 `TRACK ADC` 줄에 따로 출력됩니다.

## MuJoCo 보행 및 강화학습 실험

`sim/cm530_hexapod.xml`은 모터 12개의 순서와 좌우 관절 방향을 펌웨어에 맞춘 MuJoCo 모델입니다. 링크 치수, 질량, 마찰, 서보 응답과 IR 반사 모델은 첫 시뮬레이션을 위한 추정값입니다. 실측 CAD나 조립 치수가 확보되면 해당 값을 교체하세요. [MuJoCo 모델링 문서](https://mujoco.readthedocs.io/en/stable/modeling.html)

```powershell
python -m venv .sim-venv
.\.sim-venv\Scripts\python.exe -m pip install -r .\sim\requirements.txt
.\.sim-venv\Scripts\python.exe .\sim\train.py --viewer
.\.sim-venv\Scripts\python.exe .\sim\train.py --steps 4096
```

학습 정책은 현재와 이전의 왼쪽·오른쪽 IR 반사값을 입력받아 보행 한 주기마다 조향을 보정합니다. 관절 목표값은 tripod 제어기가 계산합니다. 시뮬레이터의 실제 위치는 보상과 평가에 사용하고 정책 입력은 IR로 구성했습니다. 기준 제어기와 PPO는 동일한 여덟 초기 조건에서 전진 거리와 평균 횡오차로 비교합니다.

`dist/sim/ppo_steering.zip`은 Python에서 실행하는 정책 체크포인트이고 `dist/sim/evaluation.json`은 평가 결과입니다. 실물 적용에는 IR 보정과 링크·서보 모델 검증, 외부 조향 명령을 받는 CM-530 펌웨어가 필요합니다.
