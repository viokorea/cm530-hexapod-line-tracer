# ROBOTIS 부품 기준 Twin 후보

Lab-02의 기존 v10 및 S0–S3 비교군에 별도 **ROBOTIS 부품 후보**를 추가했다. 실제 부품이 몸체에 달린 위치와 링크 형상은 Lab-01의 사진·CAD 근거를 유지한다.

| 부품 | 공식 근거 | 모델 반영 |
|---|---|---|
| AX-12A × 12 | 32 × 50 × 40 mm, 54.6 g. 300° 범위 및 0.29°/tick 명목 해상도. 12 V에서 무부하 59 rpm, 순간 stall 1.5 N·m. | 공식 STEP을 샤프트 원점 기준으로 회전해 조립. 검사 모델에서 STEP 형상을 표시하고, 자유 동역학 모델에서는 같은 치수·질량의 균일 상자 관성을 사용. |
| CM-530 | 공식 도면 외형 84 × 53 × 25.2 mm, 밑면 홀 패턴 72 × 48 mm와 Ø2.2 mm. 매뉴얼 질량 54 g. | 기존 상단 설치 위치에 외형·홀 형상을 재구성. 외장 표면·커넥터는 근사. 자유 동역학 모델에는 외형과 54 g 적용. |
| 조립·지면 | 공식 부품 도면은 개별 부품 기준. | 실제 브라켓·발·배터리·IR와 축 위치는 기존 사진/실측 추정, 마찰과 지면 접촉은 v10 모델. |

출처는 [AX-12A e-Manual](https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/#specifications), [ROBOTIS AX-12A STEP](https://en.robotis.com/service/download.php?no=99), [AX-12A 치수 PDF](https://en.robotis.com/service/download.php?no=98), [CM-530 치수 PDF](https://en.robotis.com/service/download.php?no=660), [CM-530 e-Manual](https://emanual.robotis.com/docs/en/parts/controller/cm-530/#specifications)이다.

## 적용 범위

- **상세 검사**는 ROBOTIS AX-12A STEP 12개, 도면 기준 CM-530, Lab-01 브라켓·배터리·발을 조립한 STEP 및 MuJoCo ARTICULATED 모델이다. 축 순서와 원점을 유지해 기존 HOME 및 관절 검토에 사용한다. [HOME 미리보기](results/robotis-twin/home-preview.png)
- **자유 동역학 후보**는 MuJoCo 단일 XML이다. 힙 케이스를 차체에, 무릎 케이스를 종아리 링크에 배치하고, 질량을 명시적 부품으로 재분배했다. 기존 총질량 가정 1.218 kg을 유지하면서 차체 링크 질량은 0.360 → 0.660 kg이 됐다. 관성은 균일 상자 근사이며 실제 총질량·COM과 모터 내부 관성은 미측정이다. 부품 외피는 비접촉으로 설정했다. 관절 축·관절 제한·HOME 발 좌표·IR 위치·서보 출력 제한·접촉 형상은 기존 v10 설정을 사용한다.
- 무부하/스톨 수치는 참고 사양이다. 기존 v10의 위치 제어 설정을 사용하며, 실제 부하별 AX-12A 응답과 사포 접촉은 Lab-02 측정으로 별도 판별한다.

## 실행

Lab-02 영상/로그 분석에서는 원본 v10 대신 `--model sim/cm530-v10-robotis.xml`을 지정하고 `--candidate`를 생략한다. 사용 가능한 실제 영상·로그와 HOME 보정 조건은 [실측 매뉴얼](LAB02_FIELD_MANUAL.md)에 있다.

```powershell
python sim/lab02_vendor_twin.py dist/sim/e17/cad-v10-seed42/cm530_lab01.xml dist/robotis-rebuild/cm530-v10-robotis.xml
python -m mujoco.viewer --mjcf sim/cm530-v10-robotis.xml
# CadQuery 2.7 환경 및 다운로드한 공식 AX-12A STEP 사용
python sim/lab_cad_mjcf.py AX-12A.stp dist/robotis-inspection --robotis --home-knee-deg -17 --home-skeleton sim/lab01-home-skeleton.json
python -m mujoco.viewer --mjcf dist/robotis-inspection/robotis-articulated.xml
```

시놀로지 `File Transfer/project1/lab-02/ROBOTIS-twin.zip`에는 상세 검사 모델과 메쉬, 조립 STEP, 단일 동역학 XML, 미리보기와 체크섬이 있다.

## 확인 결과

공식 AX STEP은 11개 유효 솔리드와 32.00 × 50.00 × 40.045 mm의 경계이며, 도면의 40 mm는 명목값이다. CM-530 도면 기반 셸은 84 × 53 × 25.2 mm다. 조립 STEP을 다시 읽어 179개 유효 솔리드를 확인했다. 검사 모델에서 12관절을 하나씩 움직였을 때 지정한 발만 이동했고, HOME 접촉점 6개의 z가 같은 평면이었다. 자유 동역학 모델은 발 여섯 개가 안정화 후 지면에 접촉했다. 원본과 동일한 gait로 직진·피벗을 세 시드에서 실행해 운동 및 발산 여부를 확인했다. 이 비교는 하드웨어 예측 검증 범위에 포함되지 않는다. [기하 및 HOME 검사](results/robotis-twin/validation.json) · [동작 점검](results/robotis-twin/motion-smoke.json)

원본 SHA-256 `AX-12A.stp` = `0c76483f3955a6a79d4daf213083dc30f2834977b765529c4708dfc8c787a43c`, CM-530 도면 PDF = `667bcca4d795e1497e10e46beb34af92baaacbbd2c0c5edd3c28c418185e9c4f`.
