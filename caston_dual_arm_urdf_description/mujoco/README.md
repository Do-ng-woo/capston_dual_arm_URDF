# MuJoCo 폐루프 검증

## 화면에서 실행

저장소 루트에서 실행한다. 손목 Pitch 10°, Roll ±5°, 복합 동작, 그리퍼 혼
±30° 개폐를 순서대로 실행하고, 중립 자세에서 2초 대기한 뒤 반복한다.

```bash
bash caston_dual_arm_urdf_description/mujoco/run_mujoco.sh
```

- Space: 일시정지 / 재생
- 마우스 드래그 및 휠: 카메라 조절
- Tab / Shift+Tab: 뷰어 설정 패널 표시
- 창 닫기: 종료

중력과 기존 충돌 형상을 함께 켜거나, 한 번 실행한 뒤 중립을 유지할 수도 있다.

```bash
bash caston_dual_arm_urdf_description/mujoco/run_mujoco.sh --gravity -9.81 --contacts
bash caston_dual_arm_urdf_description/mujoco/run_mujoco.sh --once
```

충돌 프리미티브는 화면에서 숨겨져 있다. `--contacts`를 사용하면 물리 충돌
계산에는 포함된다. `gui_runtime.json`은 실행 중 연결점 오차와 실제 모터각을
약 1초마다 기록한다. 이 파일은 전체 시간의 최대값을 보존하는 검증 보고서가 아니다.

## 설치 및 재현

저장소 루트에 Python 가상환경 `.venv`를 사용한다.

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r caston_dual_arm_urdf_description/mujoco/requirements-mujoco.txt
```

수치 검증:

```bash
.venv/bin/python caston_dual_arm_urdf_description/mujoco/validate_mujoco.py
.venv/bin/python caston_dual_arm_urdf_description/mujoco/validate_mujoco.py --gravity -9.81
.venv/bin/python caston_dual_arm_urdf_description/mujoco/validate_mujoco.py --gravity -9.81 --contacts
.venv/bin/python caston_dual_arm_urdf_description/mujoco/validate_mujoco.py --open-loops --seconds 5
```

마지막 명령은 연결 구속만 비활성화한 음성 대조군이며, 종료 코드 1이 정상이다.
JSON 결과와 10 ms 간격의 CSV는 이 디렉터리에 저장한다.

## 2026-12-23 실제 실행 결과

MuJoCo 4.2.0, 1 ms 스텝, implicitfast 적분기로 실행했다.

| 조건 | 시간 | 최대 연결점 오차 | 최대 모터 추종 오차 | 판정 |
|---|---:|---:|---:|---|
| 무중력, 충돌 끔 | 17초 | 0.017419 mm | 1.51° | 통과 |
| 중력 -9.81 m/s², 충돌 끔 | 17초 | 0.135012 mm | 3.15° | 통과 |
| 중력 -9.81 m/s², 충돌 켬 | 17초 | 0.135012 mm | 3.15° | 통과 |
| 무중력, 폐루프 구속 제거 | 5초 | 21.854722 mm | 0.29° | 예상대로 실패 |

원본 모델은 월드를 제외한 바디 47개, 조인트 46개, 모터 16개, 폐루프
connect 구속 12개, geom 2,704개로 컴파일됐다. geom은 시각 메시 47개와
충돌 프리미티브 2,657개다. 초기 폐루프 오차는 약 6e-14 mm 이하였다.
모든 검사는 MuJoCo 수치 경고 없이 완료됐다.

폐루프 검사 3개 모두 모터 6개와 검사 대상 수동 관절 12개가 움직였다.
최대 연결점 오차 0.5 mm 이하와 실제 관절 움직임을 통과 조건으로 사용한다.
이 판정은 정밀 목표 추종 성능을 보증하지 않는다.

**충돌을 켠 궤적에서도 접촉 수는 0이었다.** 따라서 해당 실행은 충돌 계산을
켠 상태의 동작 검사이며, 물체를 잡거나 충돌 후 반발하는 응답의 검증은 아니다.

Gazebo와 비교한 중력 조건 최대 연결점 오차는 Gazebo 약 0.00289 mm,
MuJoCo 약 0.13501 mm였다. 서로 다른 솔버와 구속 모델의 실행 결과이며,
이를 각 엔진의 전반적인 정확도 순위로 해석하지 않는다.

## 검증 모델 범위

- `caston_dual_arm_mujoco.xml`을 먼저 원형 그대로 컴파일해 확인한다.
  실행용 `fixture_*.xml`은 그 모델에서 별도로 생성한다.
- 베이스는 원래 고정되어 있다. 어깨, 팔꿈치, 손목 Yaw, 바퀴 등 16개 조인트를
  제거해 중립 자세에서 고정한다. 손목/그리퍼만 움직인다.
- 가상 링크나 추가 질량은 사용하지 않는다. 기존 구면 조인트와
  `equality/connect`의 site 쌍 12개로 폐루프를 유지한다.
- 기존 질량, 관성, CAD 연결점, 관절 제한과 충돌 제외 정책을 사용한다.
  Gazebo 검증 모델과 비교하기 위해 남은 조인트의 감쇠를 0.002로 맞춘다.
- 크랭크 P=1.5, D=0.05, 토크 ±3 N·m, 그리퍼 혼 P=0.3,
  D=0.01, 토크 ±0.5 N·m의 PD 제어다. 수동 관절에는 모터를 달지 않는다.
- Gazebo와 `loop_trajectory.py`를 공유한다. 수치 검사에서는 목표값을 100 Hz로
  갱신하고, 뷰어에서는 매 물리 스텝 갱신한다. IK 목표 사이를 모터각으로 보간한다.
- 위치를 강제로 덮어쓰지 않고 토크로 구동한다. 연결점 측정 전에 `mj_forward`를
  호출해 적분 후 관절 상태와 월드 site 좌표의 시점을 맞춘다.
- 구속의 기존 `solref=0.005 1`, `solimp=0.95 0.99 0.001`을 사용한다.
  구속 강성이나 솔버 파라미터의 최적화를 실시한 결과는 아니다.
- PHS5 경사각 스토퍼, 자유 비틀림, TPU 변형, 전체 팔/이동 베이스의 동역학은
  이번 검사 범위에 포함하지 않는다. 복셀 충돌 형상과 의도된 내부 충돌 제외의
  정확성도 별도 확인이 필요하다.

참고: [MuJoCo Python 및 passive viewer 공식 문서](https://mujoco.readthedocs.io/en/stable/python.html),
[MJCF XML 공식 문서](https://mujoco.readthedocs.io/en/stable/XMLreference.html).
