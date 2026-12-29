# 양팔 로봇 모델링 및 MuJoCo 이관 기록

## 원본 및 작업 파일

- Fusion 원본 조립 설계: real_caston_robotarm_for_URDF
- 링크별 정리 및 물리량 적용 설계: caston_dual_arm_urdf v3
- 내보낸 패키지: caston_dual_arm_urdf_description
- URDF 원본 백업: [Fusion 내보내기 원본](urdf/caston_dual_arm_urdf.xacro.original)
- 관성 보정된 URDF: urdf/caston_dual_arm_urdf.xacro
- MuJoCo 생성 스크립트: mujoco/build_mujoco.py
- 생성 모델: caston_dual_arm_mujoco.xml

## 기구 설계 기준

Fusion 월드 좌표 X는 좌우, Y는 전후, Z는 수직이다. 아래 좌표의 Fusion 단위는 mm, MJCF는 m이다.
Body14 및 Body17은 양팔 모두 크랭크 반경 28 mm, 수평 원점 0도, 상하 볼 중심 폭 80 mm이다.
긴 링크 볼 중심 거리 96.75 mm, 짧은 링크 68.25 mm.
M5 연결봉은 긴 쪽 65 mm, 짧은 쪽 35 mm, 양쪽 좌/우나사 조합이다.
모터 크랭크 제한은 사용자 지정 후보 중 ±75도를 적용했다. ±60도로 변경하려면 생성 스크립트의 range를 조정한다.
로드엔드 NS PHS5의 카탈로그 요동각은 13도이나 실제 체결부의 경사 한계는 별도 검증이 필요하다.
이론적 손목 단축 가동범위(경사각과 간섭 제외)는 Pitch 약 -49.1~43.3도, Roll -39.3~41.5도이다. 이것은 각 축 단독 계산이며 실제 운용 범위로 확정하지 않았다.

## CAD 스토퍼 확인

Fusion MCP에서 링크의 BRep을 임시 복제한 뒤 조인트 중심 및 축으로 회전시켰다. 부모 링크와 자식 링크의 솔리드 교집합 체적을 확인했다. 초기 5도 간격 탐색 후 확인된 접촉 쌍에 대해 이분 탐색했다. 실제 모델을 이동하거나 수정하지 않았다.
정밀 검사의 교집합 체적 기준은 0.00005 cm³이다. 결과의 각도는 해당 URDF 조인트의 원점과 +축 기준이다.

| 관절 | CAD 접촉각 (deg) | MJCF 적용 범위 (deg) | 접촉 부품 |
|---|---:|---:|---|
| 좌 어깨 Pitch | -110.06 ~ 20.04 | -108 ~ 18 | 88_Body5 / 87_Body8 |
| 우 어깨 Pitch | -110.07 ~ 20.04 | -108 ~ 18 | 57_Body5 / 56_Body8 |
| 좌 어깨 Roll | -100.04 ~ 10.03 | -98 ~ 8 | 89_Body2 / 88_Body4 |
| 우 어깨 Roll | -10.03 ~ 100.04 | -8 ~ 98 | 58_Body2 / 57_Body4 |
| 좌 어깨 Yaw | -100.02 ~ 110.02 | -98 ~ 108 | 91_Body1 / 89_Body4 |
| 우 어깨 Yaw | -110.02 ~ 100.02 | -108 ~ 98 | 60_Body1 / 58_Body4 |
| 좌 팔꿈치 Pitch | -96.16 ~ 0.03 | -94 ~ 0 | 90_Body3 또는 Body5 / 91_Body2 |
| 우 팔꿈치 Pitch | -96.16 ~ 0.03 | -94 ~ 0 | 59_Body3 또는 Body5 / 60_Body2 |
| 손목 Yaw | 좌측 부모/자식 단축 검사에서 ±180도 내 접촉 없음 | 미확정 | 케이블 및 타 부품 간섭 확인 필요 |

적용 범위는 접촉각에서 약 2도 여유를 둔 초기 설정이다. 팔꿈치 양의 방향은 중립 위치에서 스토퍼에 접촉하므로 0도로 설정했다. 전체 팔·몸통의 복합 충돌, 그리퍼 스토퍼, 손목 로드엔드의 경사각은 아직 검증하지 않았다. 이 범위를 실물 제어기의 안전 한계로 사용하기 전에 추가 확인해야 한다.

## 관성값 보정

fusion2urdf의 utils/utils.py 함수 origin2center_of_mass는 관성값을 소수점 6자리로 반올림한다. 이 때문에 내보낸 작은 링크 16개의 관성행렬이 양의 정부호 조건을 만족하지 못했다.
Fusion에서 VeryHighCalculationAccuracy로 47개 링크의 질량, 질량중심 및 월드 원점 관성값을 다시 추출했다.
평행축 정리로 질량중심 기준 관성값을 구했다. Fusion cm 단위 관성은 10000으로 나누어 kg·m² 단위로 변환했다.
기존 Xacro의 관성값만 정밀도 15자리 유효숫자로 교체했다. 질량과 질량중심은 원래 값과 비교 검증했다. 모든 링크의 양의 정부호 및 관성 삼각부등식 검사 통과.

- 전체 질량: 22.384045 kg
- base_link: 13.707927 kg
- 로드엔드/금속 부품 기존 재질 유지
- RS03 880 g, RS06 621 g, XL430 57.2 g, XM430 82 g
- 양팔 실물 관절 배치: 어깨 Pitch와 Roll은 RobStride RS03, 어깨 Yaw와 팔꿈치 Pitch는 RobStride RS06.
- [RobStride RS 시리즈 제조사 사양](https://github.com/RobStride/Product_Information/blob/main/README.md) 기준 두 모터 모두 48 V 정격, 9:1 감속비. RS03은 출력축 정격 21 N·m @ 100 rpm, 피크 60 N·m, 무부하 195 rpm. RS06은 출력축 정격 11 N·m @ 100 rpm, 피크 36 N·m, 무부하 480 rpm.
- 위 RS03 880 g은 CAD 질량에 적용한 값이다. 제조사 웹 제품 페이지는 880 g, 2026-07-13 RS 시리즈 사양은 900 ±20 g을 표기한다. 실물 확인 전 CAD 질량은 유지한다. 현재 Isaac 창고 데모의 어깨 Pitch 8 N·m와 팔꿈치 Pitch 4 N·m는 데모용 토크 제한이다.
- PLA 출력물 74개: 밀도 1.24 g/cm³, 4벽/선폭 0.4 mm/인필 40% 가정으로 부품별 등가 밀도 적용
- DNF3030 경량 프로파일: 4.74 m × 0.85 kg/m = 4.029 kg
- STELLA-N5: 공식 총질량 확인 전 임시 추정 8.079 kg (구동륜·캐스터·센서 포함)
- TPU FinRay 및 기타 일부 금속 부품의 실제 재질/질량은 추가 보정 필요

## 폐루프 구현

URDF는 트리만 허용한다. MuJoCo에서는 각 링크의 트리 부모 조인트를 유지하고 equality/connect로 폐루프를 닫는다.
양팔 손목 로드엔드 상단의 revolute를 ball로 변경했다. 로드엔드 하단과 wrist_pitch 링크의 연결을 equality/connect로 정의했다. 크랭크 A/B만 구동하며 wrist Roll/Pitch의 별도 모터는 만들지 않았다.
그리퍼는 각 손가락의 follower-finger와 coupler-rocker 연결을 추가했다. 기존 평면 힌지축은 Y이다. 각 팔 6개, 양팔 총 12개 연결 구속조건이다.
연결점은 Fusion BRep의 볼 및 원통 중심과 측정된 모델 치수에서 가져왔다. 그리퍼 coupler는 CAD의 원통 중심을 사용했다. 자세한 좌표는 common/model_data.py의 CLOSURES에 기록했다.
양쪽 site는 원점에서 동일 월드 좌표를 갖도록 각 바디의 로컬 좌표로 변환했다. 정적 검사에서 최대 위치 잔차 약 8e-17 m.
생성된 모델은 47개 바디, 46개 조인트, 16개 모터, 47개 STL 참조, 12개 connect 제약을 갖는다.

## Ubuntu에서 실행

패키지 전체를 복사한다. ROS 패키지 빌드 없이 MJCF를 사용할 수 있다.

    python3 -m venv .venv
    source .venv/bin/activate
    pip install mujoco
    python mujoco/build_mujoco.py
    python -m mujoco.viewer --mjcf=mujoco/caston_dual_arm_mujoco.xml

현재 모델은 고정 베이스의 폐루프 동작 검사용이다. STL은 시각용(충돌 비활성화)이며 물리 충돌 메시, 이동 베이스 자유 조인트 및 바닥, 제어기 게인/토크 제한은 추가 구현해야 한다. STL 전체가 하나의 볼록 껍질로 처리될 수 있으므로 실제 충돌 형상에는 단순 프리미티브 또는 볼록 분할 메시가 필요하다.
Windows 환경에서는 mujoco 패키지가 설치되어 있지 않았고 pip 설치도 실패했다. 따라서 실제 MJCF 컴파일, 구속조건 안정성, 동역학 스텝은 Ubuntu에서 검증해야 한다. MuJoCo 공식 XML 문서: https://mujoco.readthedocs.io/en/stable/XMLreference.html

## 추가 검증 순서

1. MuJoCo 모델 로딩 및 관성/메시 경고 확인.
2. 원점에서 모든 connect 제약의 오차가 작은지 확인.
3. A/B 크랭크를 저속 구동하여 손목의 Roll/Pitch 복합 동작 및 특이점 확인.
4. 그리퍼 혼 구동 시 양쪽 손가락의 자세와 폐루프 잔차 확인.
5. 실제 스토퍼, 로드엔드 경사각, 케이블 및 전체 조립 간섭을 반영해 최종 관절 범위 결정.
6. 실제 질량 및 충돌 형상을 반영한 이동 베이스 시뮬레이션 및 제어 코드 개발.


## Joint origin evidence (Fusion world, mm)

| Joint | Parent | Child | World origin [mm] | Axis |
|---|---|---|---|---|
| left_shoulder_pitch_joint | base_link | left_shoulder_pitch_1 | 149.153, 114.520, 695.870 | 1.0 0.0 0.0 |
| left_shoulder_roll_joint | left_shoulder_pitch_1 | left_shoulder_roll_1 | 219.653, 114.520, 695.870 | 0.0 1.0 0.0 |
| left_shoulder_yaw_joint | left_shoulder_roll_1 | left_shoulder_yaw_1 | 219.653, 114.520, 570.370 | 0.0 0.0 1.0 |
| left_elbow_pitch_joint | left_shoulder_yaw_1 | left_elbow_pitch_1 | 219.653, 114.520, 412.370 | 1.0 0.0 0.0 |
| left_wrist_yaw_joint | left_elbow_pitch_1 | left_wrist_yaw_1 | 218.653, 114.600, 318.650 | 0.0 0.0 1.0 |
| left_wrist_roll_joint | left_wrist_yaw_1 | left_wrist_roll_1 | 218.403, 114.554, 211.655 | 0.0 1.0 0.0 |
| left_wrist_pitch_joint | left_wrist_roll_1 | left_wrist_pitch_1 | 218.403, 114.554, 211.655 | 1.0 0.0 0.0 |
| left_crank_a_joint | left_wrist_yaw_1 | left_crank_a_1 | 230.403, 133.554, 282.405 | 0.0 1.0 0.0 |
| left_rod_a_joint | left_crank_a_1 | left_rod_a_1 | 258.403, 147.554, 282.405 | 0.0 1.0 0.0 |
| left_crank_b_joint | left_wrist_yaw_1 | left_crank_b_1 | 206.403, 133.554, 253.905 | 0.0 1.0 0.0 |
| left_rod_b_joint | left_crank_b_1 | left_rod_b_1 | 178.403, 147.554, 253.905 | 0.0 1.0 0.0 |
| left_gripper_horn_joint | left_wrist_pitch_1 | left_gripper_horn_1 | 218.403, 103.860, 146.190 | 0.0 1.0 0.0 |
| left_outer_follower_joint | left_wrist_pitch_1 | left_outer_follower_1 | 262.403, 102.060, 128.163 | 0.0 1.0 0.0 |
| left_outer_rocker_joint | left_wrist_pitch_1 | left_outer_rocker_1 | 250.903, 102.060, 128.163 | 0.0 1.0 0.0 |
| left_outer_finger_joint | left_outer_rocker_1 | left_outer_finger_1 | 230.903, 102.060, 93.521 | 0.0 1.0 0.0 |
| left_outer_coupler_joint | left_gripper_horn_1 | left_outer_coupler_1 | 228.896, 99.500, 142.904 | 0.0 1.0 0.0 |
| left_inner_follower_joint | left_wrist_pitch_1 | left_inner_follower_1 | 174.403, 102.060, 128.163 | 0.0 1.0 0.0 |
| left_inner_rocker_joint | left_wrist_pitch_1 | left_inner_rocker_1 | 185.903, 102.060, 128.163 | 0.0 1.0 0.0 |
| left_inner_finger_joint | left_inner_rocker_1 | left_inner_finger_1 | 205.903, 102.060, 93.521 | 0.0 1.0 0.0 |
| left_inner_coupler_joint | left_gripper_horn_1 | left_inner_coupler_1 | 207.988, 99.500, 149.747 | 0.0 1.0 0.0 |
| left_caster_fork_joint | base_link | left_caster_fork_1 | 153.680, 274.120, -462.780 | 0.0 0.0 1.0 |
| left_caster_wheel_joint | left_caster_fork_1 | left_caster_wheel_1 | 153.680, 296.590, -492.590 | 1.0 0.0 0.0 |
| right_shoulder_pitch_joint | base_link | right_shoulder_pitch_1 | -140.847, 114.520, 695.870 | 1.0 0.0 0.0 |
| right_shoulder_roll_joint | right_shoulder_pitch_1 | right_shoulder_roll_1 | -211.347, 114.520, 695.870 | 0.0 1.0 0.0 |
| right_shoulder_yaw_joint | right_shoulder_roll_1 | right_shoulder_yaw_1 | -211.347, 114.520, 570.370 | 0.0 0.0 1.0 |
| right_elbow_pitch_joint | right_shoulder_yaw_1 | right_elbow_pitch_1 | -211.347, 114.520, 412.370 | 1.0 0.0 0.0 |
| right_wrist_yaw_joint | right_elbow_pitch_1 | right_wrist_yaw_1 | -210.347, 114.600, 318.650 | 0.0 0.0 1.0 |
| right_wrist_roll_joint | right_wrist_yaw_1 | right_wrist_roll_1 | -210.097, 114.554, 211.655 | 0.0 1.0 0.0 |
| right_wrist_pitch_joint | right_wrist_roll_1 | right_wrist_pitch_1 | -210.097, 114.554, 211.655 | 1.0 0.0 0.0 |
| right_crank_a_joint | right_wrist_yaw_1 | right_crank_a_1 | -222.097, 133.554, 282.405 | 0.0 1.0 0.0 |
| right_rod_a_joint | right_crank_a_1 | right_rod_a_1 | -250.097, 147.554, 282.405 | 0.0 1.0 0.0 |
| right_crank_b_joint | right_wrist_yaw_1 | right_crank_b_1 | -198.097, 133.554, 253.905 | 0.0 1.0 0.0 |
| right_rod_b_joint | right_crank_b_1 | right_rod_b_1 | -170.097, 147.554, 253.905 | 0.0 1.0 0.0 |
| right_gripper_horn_joint | right_wrist_pitch_1 | right_gripper_horn_1 | -210.097, 103.860, 146.190 | 0.0 1.0 0.0 |
| right_outer_follower_joint | right_wrist_pitch_1 | right_outer_follower_1 | -254.097, 102.060, 128.163 | 0.0 1.0 0.0 |
| right_outer_rocker_joint | right_wrist_pitch_1 | right_outer_rocker_1 | -242.597, 102.060, 128.163 | 0.0 1.0 0.0 |
| right_outer_finger_joint | right_outer_rocker_1 | right_outer_finger_1 | -222.597, 102.060, 93.521 | 0.0 1.0 0.0 |
| right_outer_coupler_joint | right_gripper_horn_1 | right_outer_coupler_1 | -220.590, 99.500, 142.904 | 0.0 1.0 0.0 |
| right_inner_follower_joint | right_wrist_pitch_1 | right_inner_follower_1 | -166.097, 102.060, 128.163 | 0.0 1.0 0.0 |
| right_inner_rocker_joint | right_wrist_pitch_1 | right_inner_rocker_1 | -177.597, 102.060, 128.163 | 0.0 1.0 0.0 |
| right_inner_finger_joint | right_inner_rocker_1 | right_inner_finger_1 | -197.597, 102.060, 93.521 | 0.0 1.0 0.0 |
| right_inner_coupler_joint | right_gripper_horn_1 | right_inner_coupler_1 | -199.683, 99.500, 149.747 | 0.0 1.0 0.0 |
| right_drive_wheel_joint | base_link | right_drive_wheel_1 | -171.680, -25.480, -426.140 | 1.0 0.0 0.0 |
| right_caster_fork_joint | base_link | right_caster_fork_1 | -145.360, 274.120, -462.780 | 0.0 0.0 1.0 |
| right_caster_wheel_joint | right_caster_fork_1 | right_caster_wheel_1 | -145.360, 296.590, -492.590 | 1.0 0.0 0.0 |
| left_drive_wheel_joint | base_link | left_drive_wheel_1 | 180.000, -25.480, -426.140 | 1.0 0.0 0.0 |

## Isaac Sim / PhysX 모델

- caston_dual_arm_isaac.usda: Isaac Sim에서 직접 열 수 있도록 작성한 ASCII USD, 약 46.92 MB. STL 47개의 삼각형 842,696개를 USD Mesh로 내장했다.
- isaac/build_isaac.py: Python 표준 라이브러리만 사용해 MJCF에서 USD를 재생성한다. MuJoCo 모델의 관절 범위나 폐루프 좌표를 수정한 경우 mujoco/build_mujoco.py를 실행한 뒤 isaac/build_isaac.py를 실행한다.
- 좌표계: Z-up, metersPerUnit=1, kilogramsPerUnit=1.
- 강체 링크는 /World/CASTON/Links 아래 평면 구조, 물리 조인트는 /World/CASTON/Joints 아래에 배치했다.
- 47개 강체, 트리 조인트 46개(그중 상단 로드엔드의 spherical 4개), 월드 고정 조인트 1개, 폐루프 spherical 12개이다. 폐루프 조인트에는 physics:excludeFromArticulation=true, physics:jointEnabled=true를 적용했다. ArticulationRootAPI는 월드 고정 조인트에 적용했다.
- 확인된 스토퍼 제한 8개와 A/B 크랭크 제한 4개를 적용했다. 나머지 관절의 제한값은 별도 확인 필요.
- 구동 조인트 16개에는 angular drive API를 적용했다. 크랭크 A/B는 최대 힘/토크 3 N·m으로 설정했다. 초기 stiffness/damping은 0이므로 제어기 게인과 목표값은 동역학 검증 후 설정해야 한다.
- 관성 텐서는 Jacobi 회전으로 주관성모멘트 및 주축 쿼터니언으로 바꿔 PhysicsMassAPI에 저장했다. 원래 텐서의 수치 재구성 오차, 양의 주관성값 및 삼각부등식을 확인했다. 총질량 22.384045135 kg.
- 생성 USD에서 47개 강체, 59개 물리 조인트, 12개 제한 및 16개 구동 API를 확인했다. 초기 조인트 앵커 최대 위치 잔차 7.85e-17 m.
- 현재는 고정 베이스 기구학 검사용이며 충돌 형상을 적용하지 않았다. Isaac Sim에서 실제 PhysX 파싱 및 동역학 실행은 미검증이다. Windows에서 pxr 및 Isaac Sim 실행 환경이 확인되지 않았다.

### Ubuntu / Isaac Sim

1. 패키지 전체를 Ubuntu로 옮긴다.
2. Isaac Sim에서 File > Open으로 caston_dual_arm_isaac.usda를 연다.
3. Stage의 /World/CASTON/Links 및 /World/CASTON/Joints, Articulation Root를 확인하고 Play하여 초기 동작과 폐루프 안정성을 점검한다.
4. 구동 조인트 목표값/제어기 게인을 설정하고, 이후 실제 충돌 형상과 이동 베이스를 추가한다.

재생성 명령:

    python3 mujoco/build_mujoco.py
    python3 isaac/build_isaac.py

참고 문서:
- https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/dev_guide/rigid_bodies_articulations/articulations.html
- https://openusd.org/release/api/struct_usd_physics_joint_desc.html

## 추가 작업 2026-12-22 — 손목/그리퍼 정밀 검사와 충돌 형상

이 절의 최신 결과가 위 초기 모델의 충돌 비활성화 및 미확정 손목/그리퍼 제한 항목을 대체한다. Fusion 원본은 직접 수정하지 않았다. MuJoCo와 Isaac Sim 생성 코드 및 모델 파일을 갱신했다. 원본 Xacro는 정밀 관성값과 링크 트리의 입력 자료로 유지한다.

### 손목 폐루프 CAD 검사

- Fusion MCP 임시 BRep 교집합을 사용했다. 상단 모터축과 볼 중심, 하단 볼 중심, 두 손목축으로부터 각 자세의 역기구학을 풀었다.
- 회전 순서: 손목 Pitch(X) 후 Roll(Y). 로드엔드 연결봉은 기존 중심선에서 목표 중심선으로 최단 회전시켰다. 자유 비틀림의 모든 경우를 해석한 것은 아니다.
- 회전축: 28 mm 크랭크, XY 방향 부호는 URDF/MJCF 조인트 +축에 맞췄다. 두 모터의 글로벌 Y축 각도 부호와 공통/차동 각도 관례는 서로 다를 수 있다.
- 초기 탐색 교집합 체적 기준 0.005 cm³(5 mm³), 정밀 탐색 0.00005 cm³(0.05 mm³).
- 일부 볼/하우징 접촉쌍에서 모델링된 볼과 하우징의 극소 겹침 약 0.0002 cm³ 및 기하 커널의 접촉면 체적 계산 오류가 있었다. 겹치는 볼-하우징쌍과 기울어지는 구면 베어링 접촉면(Body22/25–Body28)의 해당 수치 오류는 명시적으로 제외했다. 그 외 교집합은 간섭으로 기록했다.

| 조사 방향 | 왼팔 관찰 | 적용 범위 |
|---|---|---|
| Pitch 음 | -35°에서 92_Body16(상단 짧은 로드엔드)과 92_Body17(크랭크)의 0.00006 cm³ 겹침, -34°에서는 유의미한 겹침 없음 | -32° |
| Pitch 양 | +40°까지 유의미한 겹침 없음, +43.5°에서 모터 ±75° 초과 | +40° |
| Roll 음 | -22°에서 92_Body20(하단 로드엔드)과 93_Body118(하단 지지대)의 0.00008 cm³ 겹침, -21°에서는 해당 간섭 없음 | -19° |
| Roll 양 | +20°에서 92_Body20과 93_Body118의 0.00009 cm³ 겹침, +18°에서는 해당 간섭 없음 | +17° |
| Roll 구조 스토퍼 | ±31°부터 93_Body116/117과 92_Body15의 접촉 증가 | 로드엔드가 먼저 닿으므로 위 제한 적용 |

양팔 Pitch는 -32°~+40°, 왼팔 Roll은 -19°~+17°, 오른팔 Roll은 -17°~+19°로 적용했다. 오른팔은 거울대칭 관계를 확인하고 상위 각도에서 직접 교차 검사했다. 손목 Yaw는 기존과 같이 미확정이다.
이 범위의 직사각형 전체가 허용되는 것은 아니다. 왼팔의 Pitch 9개 × Roll 7개, 총 63개 자세를 검사해 44개 자세에서 정의한 간섭 기준 및 모터 한계를 통과했다. 예: (Pitch -32°, Roll +15°)에서 하단 로드엔드 간섭, (+30°, +17°)에서 모터 한계, (+40°, +10°)에서 모터 한계. 전체 데이터는 wrist_cad_sweep.json에 실제 모터각 및 접촉 부품/체적과 함께 보존했다.

wrist_kinematics.py는 MJCF의 좌표를 읽어 목표 Pitch/Roll의 모터각을 구한다. CAD 샘플 셀의 모든 코너가 통과했는지, 모터 ±75°, PHS5 카탈로그 경사각 13°를 함께 검사한다. 오른팔은 왼팔 샘플의 Roll 부호를 반전한다. 63개 샘플 중 31개가 카탈로그 경사각까지 포함한 선별 검사를 통과했다. 왼팔 단축 정수 각도 검사에서 Pitch -26°~+40°, Roll -18°~+17°가 통과했다. 이는 최소 회전 로드 자세 기준이다. 최적 비틀림과 기하학적 최소 요구 경사각도 참고값으로 출력한다.
Fusion 스윕에서 도출한 모터각과 독립 스크립트의 최대 차이는 0.00108°다. 샘플 셀 통과가 내부 모든 연속 자세의 충돌 없음이나 실물 안전을 인증하지는 않는다.

    python common/wrist_kinematics.py left 20 15
    python common/wrist_kinematics.py right 0 -10

### 그리퍼 폐루프 검사

모터 혼을 회전하고 두 커플러와 로커를 원-원 교차로 계산했다. follower/rocker 평행사변형으로 손가락은 평행 이동한다고 가정했다.
- 원점 모터 0°에서 TPU 손가락이 닫혀 있다. 좌측 -5°에서 양 TPU 손가락 교집합 0.99073 cm³ (강체 모델). 우측은 부호 반대.
- 좌측 +140° 및 우측 -140°에서 0.005 cm³ 기준 비접촉. 좌측 +145°에서 93_Body136과 93_Body126 커플러 교집합 0.00049 cm³, +150°에서 0.04241 cm³. 우측 -150°에서도 같은 접촉.
- 최대 개구점은 기구학상 약 ±160° 부근이나 커플러 접촉이 먼저 발생한다. 적용 모터 제한 좌 0~140°, 우 -140~0°.
- +140°에서 두 손가락 핀 X방향 거리 약 103.31 mm (초기 25 mm), 강체 손가락 평행이동에 따른 개구 증가 약 78 mm. TPU의 유연 변형 미반영.

### 충돌 형상

- common/build_collision.py: STL 삼각형을 스캔라인 parity 방식으로 복셀화하고 연속 셀을 직육면체로 병합한다. base 10 mm 이하, 어깨/팔꿈치 7 mm 이하, 손목 링크 5 mm 이하, 작은 링크 3 mm 이하 해상도를 사용한다.
- 4개 구동륜/캐스터 바퀴는 CAD 외곽 치수로 원통형 proxy를 생성했다.
- 복셀 간격보다 얇아 누락될 수 있는 판/지지대 18개에 대해 Fusion BRep의 외곽 치수와 월드 중심을 직접 추출했다. collision_thin_parts.json에 부품명, 중심 및 크기(m)를 기록했다.
- collision_geometry.json: 47개 링크의 로컬 좌표 충돌 형상 2,657개. 격자 형상 근사이므로 작은 구멍과 얇은 곡면, 서로 겹친 STL 쉘의 parity 영역 등은 정교한 볼록 분할로 추가 보정할 수 있다.
- collision_policy.json: 직접 연결된 조인트 및 손목/그리퍼 내부 폐루프의 의도된 접촉을 제외하는 148개 링크 쌍. 별도 중립 자세 충돌 proxy AABB 겹침으로 추가 제외한 쌍은 0개.
- MuJoCo는 contype/conaffinity 1의 box/cylinder 및 contact/exclude를, Isaac Sim은 PhysicsCollisionAPI가 적용된 Cube/Cylinder, PhysicsFilteredPairsAPI 및 articulation self-collision 활성화를 사용한다. 고해상도 STL은 시각용으로 유지한다.
- 내부 폐루프의 조립 접촉은 의도적 제외이므로 내부 모든 접촉을 물리 엔진으로 검사하는 모델은 아니다. 양팔 상대 충돌, 팔과 외부 물체/본체 등 제외되지 않은 조합은 충돌 형상이 활성화된다.
- 두 모델 각각 충돌 형상 2,657개, 18개 관절 제한, 16개 모터, 12개 폐루프 연결, 질량 22.384045 kg을 구조적으로 검증했다. 독립 시뮬레이터의 실제 실행 및 접촉 솔버 성능은 아직 확인하지 못했다.

### 재생성 명령

    python common/build_collision.py
    python mujoco/build_mujoco.py
    python isaac/build_isaac.py

MuJoCo contact/exclude: https://mujoco.readthedocs.io/en/stable/XMLreference.html
USD pair filtering: https://openusd.org/release/api/class_usd_physics_filtered_pairs_a_p_i.html
PhysX articulation self collision: https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/dev_guide/guides/articulation_stability_guide.html

## 추가 작업 2026-12-23 — Ubuntu MuJoCo 실제 실행

MuJoCo 4.2.0에서 기존 MJCF를 컴파일했다. 47개 바디, 46개 조인트, 16개 모터,
12개 connect, 2,704개 geom을 확인했다. 위의 MuJoCo 실행 미검증 설명은 이
검사 범위에 한해 갱신된다.

검사용 모델은 어깨·팔꿈치·손목 Yaw·바퀴의 16개 조인트를 고정하고, 손목과
그리퍼만 제한된 PD 토크로 구동한다. Gazebo와 같은 IK 키프레임을 사용했다.
17초 검사에서 최대 폐루프 오차는 무중력 0.017419 mm, 중력 0.135012 mm였다.
모터와 수동 관절의 실제 움직임, MuJoCo 경고 0개를 확인했다. 연결 구속을 끈
5초 대조군은 21.854722 mm로 0.5 mm 기준에 실패했다.

기존 충돌 프리미티브를 켠 중력 검사도 완료했으나 해당 궤적의 접촉 수는 0이었다.
접촉 후 응답, 전체 팔 동역학 및 실제 운용 범위의 검증까지 완료한 것은 아니다.
뷰어 반복 데모와 결과 JSON/CSV, 재현 명령은
[MuJoCo 실행 안내](mujoco/README.md)에 기록했다.
