# rbq_terrain_planning

RBQ10 제어기와 지형 계획기 사이의 ROS 2 메시지를 담는 저장소입니다
(GitHub `b2_terrain_planning`의 `rbq_quad_ws` 브랜치). RBQ10 workspace에서는 `src/rbq_terrain_planning`으로 받습니다.

| 패키지 | 내용 |
|---|---|
| `rbq_terrain_msgs` | `LocomotionState`(제어기 → 계획기·도킹), `LocomotionPlan`(계획기 → 제어기) |

`rbq_deploy`가 `/robot/locomotion_state`를 발행하고 ArUco 도킹 노드가 이를 구독합니다.
필드 의미와 단위는 각 `.msg` 파일의 주석이 기준입니다.

## 빌드

workspace의 빌드 명령이 제어기와 함께 빌드합니다.

```bash
cd ~/rbq_quad_ws
./scripts/rbq/rbq_build.sh --sim --control
```

## 계획기

TAMOLS 지형 계획기(`b2_terrain_planner`)는 B2 모델과 설정으로 되어 있어 이 브랜치에 없습니다.
B2용 구현은 같은 저장소의 `main` 브랜치에 있습니다. RBQ10에서 지형 계획을 쓰려면 RBQ10 모델·설정으로
옮긴 계획기를 이 저장소에 추가하고 `rbq_terrain_msgs`를 사용하게 합니다.
