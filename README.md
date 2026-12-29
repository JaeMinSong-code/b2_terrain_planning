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
./scripts/b2/b2_run.sh --planning --dry-run
```

PC5는 `b2_deploy_ws` 없이 `install/b2_remote`에 빌드합니다. 재빌드는
`./scripts/b2/b2_build.sh --planning`을 사용합니다. 실기 실행은
`./scripts/b2/b2_run.sh --planning`이며 `--no-tamols`로 지도만 실행할 수 있습니다.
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

## 2. 실기 맵 실행

로봇의 `/rslidar_points`, `/dog_odom`, `/robot_data`가 발행되어 있어야 한다.
`enp3s0`는 로봇에 연결한 유선 인터페이스 이름으로 바꾼다(CycloneDDS 필요).

```bash
cd ~/kiro_quad_ws/src/b2_terrain_planning
MODE=real INTERFACE=enp3s0 RVIZ=1 ./b2_terrain_planner/scripts/run_elevation.sh
```

제어기와 함께 쓰는 통합 실행(`b2_run.sh --control --elevation` + `b2_run.sh --planning --gui --no-tamols`)은
PC4의 `lidar_adapter.py` 안에서 지도 입력을 처리한다. 노트북이 `nodes:=mapping`(지도 노드·RViz)을
실행하고, 로봇은 지도 범위로 자르고 솎은 `/elevation/points`와 `/elevation/tf`를 보낸다. 기본값 `all`은 위 명령처럼 한 PC에서 모두 실행한다.

## 3. 시뮬 맵 실행

시뮬레이터에서 `/lidar/points`와 `/odom`을 발행한 상태에서 실행한다.

```bash
cd ~/kiro_quad_ws/src/b2_terrain_planning
MODE=sim RVIZ=1 ./b2_terrain_planner/scripts/run_elevation.sh
```

위 맵 명령은 입력 어댑터·맵·RViz를 실행한다. 종료는 `Ctrl+C`다.

## 4. 계획기 실행

맵 입력 odometry를 `/kf/odom`으로 맞추고 WBC의 `/robot/locomotion_state`가 발행된
상태에서 별도 터미널로 실행한다. 맵과 상태의 좌표 원점·방향이 같아야 한다.

```bash
source /opt/ros/humble/setup.bash
source ~/kiro_quad_ws/install/b2_sim/local_setup.bash
ros2 run b2_terrain_planner terrain_planner_node --ros-args \
  --params-file ~/kiro_quad_ws/install/b2_sim/b2_terrain_planner/share/b2_terrain_planner/config/terrain_planner_wbc.yaml \
  -p use_receive_time:=true
```

위 명령은 실기 입력용이다. 시뮬에서는 `use_receive_time:=false`를 사용한다.
`b2_run.sh --planning --gui --rviz`는 선택한 실기·시뮬 소스에 맞춰 자동으로 설정한다.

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
