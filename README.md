# CM-530 Hexapod Line Tracer

ROBOTIS CM-530과 AX-12A 모터 12개를 사용하는 육족 라인 트레이서 펌웨어입니다. v16은 tripod 보행, 포트 I·IV의 IR 데이터 수집, 급커브 회전, 라인 이탈 후 되짚기·회전·곡선 탐색을 지원합니다. 학교 예제에서 사용한 CM-530 초기화 코드와 ROBOTIS Embedded C SDK를 기반으로 합니다.

## Windows에서 소스 빌드

저장소를 Clone하거나 GitHub의 **Code → Download ZIP**으로 받은 뒤, 압축을 푼 폴더에서 실행합니다. Windows x64와 Python 3.10 이상을 사용합니다.

```powershell
python .\build_firmware.py
```

최초 빌드에서는 ROBOTIS CM-530 SDK와 WinARM, MSYS 호환 파일을 내려받아 SHA-256을 검증합니다. 검증된 다운로드는 `.deps`에 캐시됩니다. 빌드는 임시 작업 폴더에서 실행되므로 Eclipse, Java와 시스템 PATH 설정 없이 사용할 수 있습니다. [ROBOTIS 빌드 환경 문서](https://emanual.robotis.com/docs/en/software/embedded_sdk/embedded_c_cm530/#getting-started)

결과물은 `dist/CM530.bin`과 `dist/CM530-upload.bin`입니다. USB 전송에는 ByteSum 1바이트가 포함된 **`CM530-upload.bin`**을 사용하세요. Mac에서 바로 테스트하려면 [v16 릴리스](https://github.com/viokorea/cm530-hexapod-line-tracer/releases/tag/v16)의 **`CM530-track-v16-upload.bin`**을 받을 수 있습니다.

이미 풀어 둔 SDK·WinARM으로 빌드하려면 두 경로를 지정합니다. 이 경로를 쓸 때는 WinARM에 ROBOTIS 문서의 MSYS 호환 파일이 적용되어 있어야 합니다.

```powershell
python .\build_firmware.py --sdk "C:\path\to\sdk\01 LED" --winarm "C:\path\to\WinARM"
```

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

[버전 기록](CHANGELOG.md)에 현재 조향·코너·복귀 정책, 버전별 변경점과 실물 테스트 결과를 정리했습니다. 팀원은 v16에서 각자 브랜치를 만들어 실험하고, 빌드 버전과 사용한 트랙·설정을 결과에 함께 기록하면 비교할 수 있습니다.

## 강화학습 실험 브랜치

[시뮬레이션 실험 기록](sim/README.md)에 12관절 MuJoCo 모델, PPO 조향 정책, 재현 명령과 실측 검증에 필요한 정보를 정리했습니다.

[12월 4일 실물 주행 기록](sim/FIELD_20261204.md)에 프리뷰 랩타임, IR 보정, 직진·코너 시험판과 영상 복원 방법을 정리했습니다.

[대회 준비 계획](sim/README.md#다음-주-라인-트레이싱-대회-준비)에는 기존 IR 두 개로 v16을 튜닝하는 순서, 실물 비교 기준과 PPO 배포 방식을 정리했습니다.
