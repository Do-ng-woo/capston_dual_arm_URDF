# Gazebo Harmonic 폐루프 검증

이 모델은 원본 Xacro와 `common/model_data.py`의 CAD 폐루프 연결점으로 생성한다.
ROS 1 패키지 빌드나 ROS 브리지는 필요 없다. Ubuntu 시스템 Python의 Gazebo 8,
gz-math7, gz-transport13, gz-msgs10 바인딩을 사용한다.

## 화면에서 실행

패키지 디렉터리에서 실행한다.

```bash
cd caston_dual_arm_urdf_description/gazebo
bash run_gazebo.sh
```

다른 터미널에서 손목 Pitch, Roll, 복합 동작, 그리퍼 개폐를 순서대로 실행한다.
시뮬레이션이 Play 상태이고 실시간 속도로 진행되는지 확인한다. 데모는 중립에서
시작하여 중립으로 돌아오는 17초 동작이다.

```bash
/usr/bin/python3 gazebo_command.py --demo
```

개별 목표도 지정할 수 있다. 각도 단위는 도이며, 그리퍼는 혼 모터의 개방 방향
각도 크기다. 오른팔 그리퍼의 실제 관절 명령은 음수로 변환한다.
개별 명령은 즉시 목표를 바꾸므로 작은 각도부터 확인한다.

```bash
/usr/bin/python3 gazebo_command.py --side left --pitch 10 --roll 5 --gripper 30
/usr/bin/python3 gazebo_command.py --side both --pitch 0 --roll 0 --gripper 0
```

명령은 `/caston/<joint_name>/target`의 Gazebo Transport `gz.msgs.Double` 토픽으로
전달된다. GUI와 명령 터미널은 같은 `GZ_PARTITION`을 사용해야 한다.
무중력이 기본이다. 중력 모델을 화면에서 열려면 다음을 사용한다.

```bash
/usr/bin/python3 build_gazebo.py --gui --gravity -9.81
gz sim -r --gui-config gui.config closed_loop_gui.sdf
```

## 수치 검증 재실행

```bash
/usr/bin/python3 validate_gazebo.py
/usr/bin/python3 validate_gazebo.py --gravity -9.81
/usr/bin/python3 validate_gazebo.py --open-loops --seconds 5
```

마지막 명령은 폐루프 고정을 생략한 음성 대조군으로, 실패 종료 코드 1이 정상이다.
각 검사는 Gazebo TestFixture로 실제 DART 물리 스텝을 진행한다. 모터 위치를
강제로 덮어쓰지 않고 제한된 PD 토크를 적용한다. 손목 Roll/Pitch와 그리퍼의
수동 관절에는 모터가 없다. 원점과 IK로 선별한 목표 사이의 **모터각**을 보간한다.

1 ms 물리 스텝, 10 ms 측정 간격으로 12쌍의 연결점 사이 월드 거리와 실제
관절각을 CSV에 저장한다. 최대 연결점 오차가 0.5 mm 이하이고, 17초 전체 검사에서는
모터와 검사 대상 수동 관절이 실제로 움직여야 통과한다. 목표 추종 오차도 별도로
기록하며, 이 통과 판정은 정밀 위치 제어 성능을 보증하지 않는다.

결과 파일:

- `validation_zero_gravity.json`, `.csv`: 무중력 검사
- `validation_gravity.json`, `.csv`: 중력 검사
- `validation_open_loop.json`, `.csv`: 폐루프 제거 대조군

## 2026-12-23 실행 결과

Gazebo Sim 8.10.0 / gz-physics 7.6.0 / DART PGS에서 측정했다.

| 검사 | 시뮬레이션 시간 | 최대 연결점 오차 | 결과 |
|---|---:|---:|---|
| 무중력 폐루프 | 17초 | 0.002247 mm | 통과 |
| 중력 -9.81 m/s² 폐루프 | 17초 | 0.002890 mm | 통과 |
| 무중력 폐루프 제거 대조군 | 5초 | 6.042688 mm | 예상대로 실패 |

두 폐루프 검사 모두 모터 6개와 검사한 수동 관절 12개의 움직임을 확인했다.
무중력에서 실제 손목 Pitch 약 10°, Roll 약 ±5°, 그리퍼 혼 약 ±29.88°에
도달했다. 최대 모터 목표 추종 오차는 무중력 2.02°, 중력 10.30°이다.
중력 검사 통과는 연결점 유지에 관한 결과이며, 정밀 위치 제어는 추가 튜닝이 필요하다.
GUI용 SDF의 형식 검사, 실제 서버 시작, Transport 명령 수신, GUI 렌더링도 확인했다.

## 모델 범위와 구현

- 원본 링크 47개, 트리 조인트 46개, 월드 고정 조인트 1개를 사용한다.
- 손목 로드 상단은 ball joint로 바꾸며, 폐루프 끝단 12곳마다 가상 링크와
  ball joint를 추가한다. `DetachableJoint`가 가상 링크를 상대 링크에 실행 시
  고정한다. ball + fixed 조합으로 위치를 구속하며 상대 회전은 허용한다.
- Gazebo 8의 `child_model=__model__` 지원을 사용한다. SDF에 다중 부모를
  직접 추가하는 방식은 사용하지 않는다. DART PGS 솔버를 명시한다.
- 가상 링크 12개는 각각 1 g, 대각 관성 1e-8 kg·m²를 가지므로 전체 질량은
  원본보다 12 g 증가한다. 이 수치적 보조 링크는 실물 부품이 아니다.
- 베이스와 손목/그리퍼 이외의 관절을 고정한다. STL은 시각용이며 **충돌은 꺼져 있다**.
  기존 2,657개 충돌 프리미티브나 충돌 제외 정책의 검증은 포함하지 않는다.
- PHS5의 경사각 스토퍼, 로드의 자유 비틀림 및 TPU 변형은 물리적으로 구현하지
  않았다. 일부 목표의 기존 CAD/경사각 선별 검사를 재사용한다.
- 기본 크랭크 PD는 P=1.5, D=0.05, 최대 3 N·m, 그리퍼 혼은 P=0.3,
  D=0.01, 최대 0.5 N·m이다. 무중력 기구 동작 확인용 초기 게인이며,
  중력 상태의 정밀 목표 추종용으로 튜닝한 값은 아니다.
- 생성 SDF의 메시 URI는 절대 경로다. 폴더를 옮기면 생성 스크립트를 다시 실행한다.
  원본 Xacro, MuJoCo 및 Isaac 모델은 변경하지 않는다.

참고: [Gazebo 폐루프 지원 논의](https://github.com/gazebosim/gz-physics/issues/25),
[회전된 폐루프와 PGS 관련 이슈](https://github.com/gazebosim/gz-physics/issues/719),
[Gazebo 8 DetachableJoint 구현](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/detachable_joint/DetachableJoint.cc).
