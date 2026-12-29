# CASTON · Mobile Dual-Arm Robot

**Fusion 설계와 실물 제작을 바탕으로 양팔 로봇의 모델을 만들고, Gazebo · MuJoCo · Isaac Sim에서 기구 동작을 검증하는 프로젝트입니다.**

이동 베이스 위에 양팔과 병렬 링크 손목, 그리퍼를 구성했습니다. URDF/Xacro와 메시를 기준으로 시뮬레이터별 모델, 변환 스크립트, 폐루프 검증 기록을 함께 관리합니다.

<table>
  <tr>
    <th width="50%">Fusion CAD</th>
    <th width="50%">Hardware Build</th>
  </tr>
  <tr>
    <td align="center"><img src="caston_dual_arm_urdf_description/media/F360_arm.png" height="420" alt="Fusion에서 설계한 CASTON 이동형 양팔 로봇 전체 모델"></td>
    <td align="center"><img src="caston_dual_arm_urdf_description/media/real_arm.jpg" height="420" alt="프로파일 프레임과 양팔 모터, 손목 및 그리퍼를 조립한 실물 제작 모습"></td>
  </tr>
  <tr>
    <td align="center">이동 베이스 · 프레임 · 양팔 기구 설계</td>
    <td align="center">양팔 조립 및 구동부 배선 제작 과정</td>
  </tr>
</table>

### Isaac Sim · Warehouse Scene

![NVIDIA Isaac Sim 창고 환경에 배치한 CASTON 양팔 로봇](caston_dual_arm_urdf_description/media/isacc_sim_arm.png)

NVIDIA 창고 에셋에 로봇을 배치한 실행 화면입니다. Python 데모에서 양팔의 어깨와 팔꿈치를 반복 구동합니다. 기본 실행은 고정 베이스·무중력·로봇 접촉 비활성화 조건의 동작 확인용입니다.

## 프로젝트 구성

| 항목 | 내용 |
|---|---|
| 기준 모델 | URDF/Xacro, STL 메시 47개 |
| 모델 트리 | 링크 47개 · 트리 조인트 46개 |
| MuJoCo 원본 모델 | 구동기 16개 · 폐루프 연결 제약 12개 |
| 손목 | 크랭크 A/B로 구동하는 병렬 링크 구조 |
| 그리퍼 | 링크 기구와 FinRay 형태의 핑거 |
| 어깨 Pitch / Roll | RobStride RS03 |
| 어깨 Yaw / 팔꿈치 Pitch | RobStride RS06 |
| 모델 질량 | CAD 기반 약 22.38 kg. 일부 부품은 추정값 포함 |

병렬 손목과 그리퍼의 닫힌 연결 구조를 각 시뮬레이터에서 유지하는 것이 주요 검증 대상입니다. Fusion 내보내기 과정에서 손실된 작은 링크의 관성 정밀도를 보정하고, 링크별 질량·무게중심·관성 및 연결점 데이터를 모델에 반영했습니다. 세부 근거는 [모델링 노트](caston_dual_arm_urdf_description/MODELING_NOTES.md)에 기록했습니다.

## 저장소 구조

```text
capston_dual_arm_urdf/                 # Git 저장소 루트
├── README.md
├── .gitignore
└── caston_dual_arm_urdf_description/
    ├── urdf/                         # 보정 Xacro, 재질, 원본 내보내기 백업
    ├── meshes/                       # 로봇 STL 메시
    ├── common/                       # 연결점, IK, 충돌 형상, 공통 데모 궤적
    ├── gazebo/                       # SDF 생성, 실행, 폐루프 검사
    ├── mujoco/                       # MJCF, 실행, 폐루프 검사
    ├── isaac/                        # USD, 검증 씬, 창고 데모
    ├── media/                        # CAD · 실물 · 시뮬레이션 사진
    ├── MODELING_NOTES.md
    ├── CMakeLists.txt
    ├── package.xml
    └── LICENSE
```

| 시작할 위치 | 내용 |
|---|---|
| [URDF / Xacro](caston_dual_arm_urdf_description/urdf/) | 현재 모델과 Fusion 내보내기 원본 비교 |
| [공통 모델 데이터](caston_dual_arm_urdf_description/common/) | CAD 연결점, 손목 IK, 관절 제한과 공통 궤적 |
| [Gazebo 안내](caston_dual_arm_urdf_description/gazebo/README.md) | Harmonic 실행과 DART 폐루프 검증 |
| [MuJoCo 안내](caston_dual_arm_urdf_description/mujoco/README.md) | 손목·그리퍼 데모 및 정량 검사 |
| [Isaac Sim 코드](caston_dual_arm_urdf_description/isaac/) | USD 생성·검사, 양팔 창고 데모 |

## 실행하기

아래 명령은 **저장소 루트**에서 실행합니다. Isaac Sim 본체와 Gazebo는 별도로 설치하며 저장소에 포함하지 않습니다. 시뮬레이터별 데모는 서로 독립적으로 실행합니다.

### MuJoCo · 손목과 그리퍼

Python 가상환경을 생성하고 의존성을 설치합니다.

```bash
python3 -m venv --copies .venv
.venv/bin/python -m pip install -r caston_dual_arm_urdf_description/mujoco/requirements-mujoco.txt
bash caston_dual_arm_urdf_description/mujoco/run_mujoco.sh
```

기본 데모는 베이스·어깨·팔꿈치를 고정하고, 손목 Pitch/Roll과 그리퍼 개폐를 반복합니다. Space로 일시정지·재생하고 창을 닫아 종료합니다. 무중력·접촉 비활성화가 기본값입니다.

창 없이 17초 폐루프 검사를 실행하려면 다음 명령을 사용합니다.

```bash
.venv/bin/python caston_dual_arm_urdf_description/mujoco/validate_mujoco.py
```

### Isaac Sim · 양팔 창고 데모

현재 데모는 **Isaac Sim 6.3.0**에서 확인했습니다. 설치 경로가 다르면 아래 `ISAAC_SIM_ROOT`를 수정합니다. Isaac Sim에 포함된 Python으로 실행합니다.

```bash
ISAAC_SIM_ROOT="$HOME/isaacsim-6.3.0"
"$ISAAC_SIM_ROOT/python.sh" "$PWD/caston_dual_arm_urdf_description/isaac/run_isaac_warehouse.py"
```

어깨와 팔꿈치를 움직이는 반복 데모가 실행됩니다. NVIDIA 창고 에셋을 처음 불러올 때는 네트워크 연결이 필요하며, 로딩과 셰이더 준비 시간이 걸릴 수 있습니다. 창고 에셋 본체는 저장소에 복사하지 않고 원격 경로로 참조합니다.

[`warehouse_wave.usda`](caston_dual_arm_urdf_description/isaac/warehouse_wave.usda)는 씬 파일이고, 반복 동작 제어는 Python 코드가 수행합니다.

### Gazebo Harmonic · 폐루프 검사

Gazebo Harmonic 및 시스템 Python의 Gazebo 바인딩이 설치된 환경에서 실행합니다. ROS 1은 필요하지 않습니다.

```bash
bash caston_dual_arm_urdf_description/gazebo/run_gazebo.sh
```

시뮬레이션을 재생한 뒤, 다른 터미널에서 다음 명령으로 손목·그리퍼 데모를 구동합니다.

```bash
cd caston_dual_arm_urdf_description/gazebo
/usr/bin/python3 gazebo_command.py --demo
```

## 검증 기록과 현재 범위

Gazebo와 MuJoCo의 손목·그리퍼 검사는 제한된 PD 토크로 구동하며, 12쌍의 연결점 거리와 실제 관절 움직임을 측정합니다. 아래는 저장된 **17초 무중력 검사 기록**입니다.

| 시뮬레이터 | 최대 연결점 오차 | 검사 기록 |
|---|---:|---|
| Gazebo Harmonic | 약 0.002247 mm | [JSON](caston_dual_arm_urdf_description/gazebo/validation_zero_gravity.json) |
| MuJoCo | 약 0.017419 mm | [JSON](caston_dual_arm_urdf_description/mujoco/validation_zero_gravity.json) |

두 결과는 서로 다른 솔버와 구속 구현에서 측정한 값입니다. **연결점 유지 검사 통과가 실물 정확도나 시뮬레이터 전체 성능을 뜻하지는 않습니다.** 중력 조건과 폐루프 구속을 제거한 대조군 결과는 각 시뮬레이터 안내에 있습니다.

현재 모델에는 CAD 기반 물성, 관절 제한, 충돌 근사 형상과 폐루프 기구가 들어 있습니다. 다음 항목은 별도 검증·개발이 필요합니다.

- 실제 모터의 회전자·감속기 관성, 마찰, 토크–속도 특성, 전류 제한과 제어 지연 식별
- 중력·접촉 조건에서 전체 팔의 동역학과 물체 조작 검증
- 이동 베이스 주행, 병렬 손목의 스토퍼 및 TPU 핑거 변형 모델링

데모의 PD 게인과 토크 제한은 초기 동작 확인용입니다. RS03·RS06의 실측 구동 모델로 보정한 설정은 아닙니다. 현재 별도 모션 프로젝트에서 진행하는 MediaPipe 추종·데이터 수집 코드는 이 저장소에 포함하지 않습니다.

## 모델 생성과 의존 관계

```text
Fusion 내보내기 원본
        ↓ 관성·기구 데이터 보정
URDF / Xacro + STL + common/
        ├── Gazebo SDF
        └── MuJoCo MJCF
                └── Isaac USD → 폐루프 검증 씬 → 창고 데모
```

ROS 2에서 메시의 `package://` 경로를 해석할 수 있도록 `ament_cmake` 패키지 설정을 제공합니다. Gazebo가 생성하는 절대 메시 경로는 로컬 위치에 의존하므로, 저장소를 옮기면 생성·실행 스크립트로 다시 만듭니다.

## 개발 환경 관리

`.venv/`와 `.venv-isaac/`는 로컬 실행 환경이므로 Git에 포함하지 않습니다. 위 설치 명령과 `requirements` 파일로 다시 생성합니다. `.venv-isaac`은 OpenUSD 정적 검사 환경이며 Isaac Sim 본체 설치를 대체하지 않습니다.

```bash
python3 -m venv --copies .venv-isaac
.venv-isaac/bin/python -m pip install numpy -r caston_dual_arm_urdf_description/isaac/requirements-usd-check.txt
```

추적 대상은 모델 원본, 메시, 변환·실행 코드, 사진과 검증 기록입니다. Python 캐시, ROS 빌드 산출물, 실행 중 생성하는 임시 씬과 상태 파일은 `.gitignore`에서 제외합니다.

기존 라이선스와 저작권 표기는 [LICENSE](caston_dual_arm_urdf_description/LICENSE)를 참고하세요.
