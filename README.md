# B2 지형 맵·상위 계획

B2 센서·시뮬레이션 점군으로 elevation map을 만들고 TAMOLS 지형 계획을 실행한다.
ROS 2 Humble과 맵용 CUDA·CuPy 환경이 필요하다. [의존성·환경 설정](docs/design_notes.md#빌드)

맵 실행 스크립트와 launch의 ROS 도메인 기본값은 시뮬·실기 모두 30이며,
명시한 `ROS_DOMAIN_ID`가 우선합니다. 외부 센서·제어기·ROS CLI도 같은 도메인을 사용하세요.

## 1. 빌드

### 최초 빌드 — 의존 패키지 포함

PC5에서 workspace의 공통 RBDL·OSQP와 GPU 지도 환경을 준비합니다.

```bash
cd ~/kiro_quad_ws
./scripts/setup.sh --planning
./scripts/b2/b2_planning.sh --dry-run
```

PC5는 `b2_deploy_ws` 없이 `install/b2_remote`에 빌드합니다. 재빌드는
`./scripts/b2/b2_build.sh --planning`을 사용합니다.
PC4의 `--control` 빌드는 `B2_TERRAIN_INPUT_ONLY=ON`을 colcon 환경과 CMake에 지정합니다.
동일한 보행 메시지와 LiDAR 입력 설정·필터·모델만 설치하고 TAMOLS와 CuPy는 빌드하지 않습니다.
입력 어댑터는 PC4에 있습니다. PC5의 launch는 `nodes:=mapping`으로 실행합니다.

아래는 `--all`로 설치한 개발 PC의 `b2_sim` 통합 환경 기준입니다.
이 환경에서는 `b2_deploy_ws`의 입력 어댑터도 함께 설치합니다.

### 코드·설정 변경 후 — 이 패키지만 재빌드

```bash
cd ~/kiro_quad_ws
source /opt/ros/humble/setup.bash
source install/b2_sim/local_setup.bash
colcon --log-base log/b2_sim build --build-base build/b2_sim --install-base install/b2_sim \
  --base-paths src --packages-select b2_terrain_planner --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPython3_EXECUTABLE=/usr/bin/python3
```

## 2. PC5 실기 지도와 TAMOLS

```bash
cd ~/kiro_quad_ws
./scripts/b2/b2_planning.sh
```

JWRC-AI1 장착 시 PC4 제어와 PC5 계획 양쪽에 `--jwrc`를 붙입니다.
계획기는 `model_path`로 받은 `externalPC_B2.urdf`에서 질량중심과 관성을 계산합니다.
기본 모델은 기존 `b2.urdf`입니다.

PC4의 `b2_control.sh`가 보낸 LiDAR 점군(`/elevation/points`)과 필터링한 전후방 깊이 점군
(`/elevation/front_depth/points`, `/elevation/rear_depth/points`)을 센서별 `/elevation/tf`로 지도에 융합합니다.
시뮬에서도 같은 입력을 사용합니다. 깊이 점군이 없을 때도 LiDAR로 지도를 갱신합니다.
TAMOLS는 지도와 `/robot/locomotion_state`를 받아 `/terrain_planner/plan`을 발행합니다.
rosbag 기록은 기본으로 꺼져 있습니다. 관제에서 지도를 보려면 `./scripts/b2/b2_gui.sh --rviz`를 실행합니다.

## 3. 시뮬레이션

```bash
cd ~/kiro_quad_ws
./scripts/b2/b2_sim.sh --rviz
```

## 4. 계획기 입력 시각

PC5는 상태·속도 명령·지도의 유효성을 수신 후 경과 시간으로 판단합니다(`use_receive_time:=true`).
새 지도를 받지 못하면 기본 1초 후에 지도가 만료됩니다.
시뮬레이션은 원본 시각을 사용합니다(`use_receive_time:=false`).
두 모드 모두 계획에는 원본 상태 시각을, 보정 지도에는 원본 지도 시각을 유지합니다.

맵 입력 전환과 WBC 연결은 [계획기 연결 절차](docs/design_notes.md#맵과-ros-계획-실행)를 참고한다.

## 5. 설정 변경

[b2_terrain_planner/config/b2_terrain.yaml](b2_terrain_planner/config/b2_terrain.yaml)을
수정한 뒤 **패키지 재빌드 → 맵·계획기 재시작** 순서로 적용한다.
설치 경로에 생성된 YAML은 직접 수정하지 않는다.

| 설정 위치 | 용도 |
| --- | --- |
| `input.real`, `input.sim`, `input.wbc` | 센서·odometry 입력 |
| `input.real.self_filter.*` | 자기 점군 제거 여유 |
| `mapping` | elevation map |
| `planner` | TAMOLS 계획기 |

## 상세 문서

- [CPU 단독 빌드](docs/design_notes.md#빌드) · [CLI 실행](docs/design_notes.md#b2-yaml-계획-실행)
- [실기 네트워크·실행 환경](docs/design_notes.md#노트북에서-유선-lan으로-실기-맵-실행)
- [자기 점군 필터](docs/design_notes.md#실기-자기-점군-필터) · [모델 출처](b2_terrain_planner/model/README.md)
- [디버깅·입력 재생](docs/design_notes.md#sqp-실패-시간-분리와-입력-재생)
- [시뮬 실험 옵션](docs/design_notes.md#시뮬-비교용-보정대체-후보-재시도-선택) · [QP 재사용 비교](docs/design_notes.md#동일-qp-방향과-선택-제약-목록-재사용-비교)
- [상세 설계·저장소 구조](docs/design_notes.md) · [외부 소스 기준](docs/source_manifest.json)
