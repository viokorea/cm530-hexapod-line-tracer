# CM-530 트랙 랩타임 후보 3종

## 리셋 자동 시작 최종 3종

세 자동 시작 파일은 공유폴더 `project1/lab-02` 바로 아래에 있다.

| 후보 | USB 전송 파일 | HOME | 보폭 | 들기 / 착지 |
|---|---|---|---:|---:|
| A | `CM530-lap-base-auto-upload.bin` | 기존 | 32틱 | 70/70ms |
| B | `CM530-lap-low-home-auto-upload.bin` | 무릎 −12틱 | 32틱 | 70/70ms |
| C | `CM530-lap-fast-auto-upload.bin` | 기존 | 30틱 | 60/65ms |

전송 뒤 출발선에 두고 리셋하면 10초 대기, HOME 이동 및 확인, 라인 추종 순으로 진행한다. HOME 확인이 실패하면 주행을 시작하지 않는다. 대기와 주행 중 CM-530의 START 버튼으로 중지할 수 있다. 랩타임은 리셋 시점 대신 로봇이 움직여 출발선을 통과할 때부터 잰다. B는 흰색 I/IV 323/309, 검정 217/180을 저장한다. A와 C는 기존 HOME에서 측정한 흰색 329/308, 검정 219/167을 사용한다.

## B 최종판

`CM530-lap-low-home-final-upload.bin`은 B의 HOME · 32틱 · 70/70ms를 유지하고 흰색 I/IV 323/309, 검정 I/IV 217/180을 부팅 기본값으로 사용한다. `?`를 눌러 `Lap candidate lap-low-home-final`과 `IR active WHITE I/IV=323/309 BLACK I/IV=217/180`을 확인한다. 이 값은 전원을 껐다 켜도 적용된다. 배터리 장착 여부 비교는 같은 바이너리를 사용한다.

## 초기 후보

| 이름 | USB 전송 파일 | HOME 무릎 변화 | 직진 보폭 | 들기 / 착지 대기 |
|---|---|---:|---:|---:|
| A / lap-base | `CM530-lap-base-upload.bin` | 0틱 | 32틱 | 70 / 70ms |
| B / lap-low-home | `CM530-lap-low-home-upload.bin` | −12틱 | 32틱 | 70 / 70ms |
| C / lap-fast | `CM530-lap-fast-upload.bin` | 0틱 | 30틱 | 60 / 65ms |

세 후보 모두 PPO 시드 43, 피벗 56틱, 착지 재시도 대기 70ms를 사용한다. IR 기본값은 설치 변경 뒤 측정한 흰색 I/IV 329/308, 검정 219/167이다. B는 무릎 여섯 개만 12틱씩 낮추므로 `o`로 자세를 잡은 뒤 차체와 발 움직임의 간격을 확인하고 그 높이에서 `j`·`m`으로 IR을 보정한다.

B의 HOME은 `661,458,515,452,379,458,645,458,509,452,363,458`이다. A와 C는 `661,470,515,464,379,470,645,470,509,464,363,470`이다.

## Windows SSH 창에서 실행

맥에 USB가 연결된 상태에서 다음 명령을 맥 셸에서 실행한다.

```sh
cd "/Volumes/home/File Transfer/project1/lab-02/lap-candidates" &&
picocom -b 57600 --send-cmd /bin/cat /dev/cu.usbserial-AL00RFXJ
```

`#`를 누른 상태로 CM-530을 리셋해서 부트로더로 진입한다. `L` → `Ready..` → `Ctrl+A`, `Ctrl+S` → 표의 파일명 → `Success` → `GO`. `?`에서 `Lap candidate …`를 확인한다. 로그를 남기려면 기존 콘솔을 `Ctrl+A`, `Ctrl+X`로 종료하고 아래 명령을 실행한다.

```sh
sh ../lap_console.sh lap-base
```

라벨은 시험하는 후보로 바꾼다. `o` → `p`로 HOME 확인 → `g`로 주행 → 결승선 통과 시간 기록 → `q`. 후보 사이에 같은 출발점과 방향을 쓴다. 로그를 저장하려면 `Ctrl+A`, `Ctrl+X` 후 랩타임과 완주 여부를 입력한다. `lap-tests`의 로그에는 `g` 때 활성 보폭과 두 대기시간이 기록된다.

A는 당일 기준값, B는 HOME 높이 차이, C는 짧은 보폭·대기 조합을 확인하는 실물 후보다. 세 파일의 WinARM 빌드와 ByteSum 검증을 수행했다. 실물 랩타임과 통과 여부는 이 시험에서 기록한다.
