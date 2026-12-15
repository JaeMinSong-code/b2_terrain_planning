# B2 모델 출처

- 원본 저장소: `/home/js/kiro_quad_ws/src/b2_deploy_ws`
- 기준 커밋: `3d887711c58799f8a944046f3ba2ea221441aa26`
- 원본: `src/pRbLibrary/model/unitree_b2/b2.urdf`
- 복제본: `unitree_b2/b2.urdf`
- 최초 복제본 SHA-256: `ddb9a1e4505204a40c3b7dca06b362c89f5a98fb7c1ef1517b37505425c31d26`
- 현재 복제본 SHA-256: `dbe938d5afad98bce2aba9425e87fb2f8535836a978e745ba6d5b9ff1b16a49e`

WBC의 `config/robots/unitree_b2.yaml`이 선택하는 URDF를 최초에 내용 변경 없이 복제했다.
이후 이 저장소 커밋 `8c8e063`에서 네 발 collision을 반경 0.032 m 구로 통일했다.
자기 점군 형상 데이터는 현재 복제본 해시를 기준으로 생성한다.
pRbLibrary는 해당 저장소에서 일반 파일로 관리한다. 이 패키지는 독립 배포를 위해 URDF를
소유하며 원본을 자동 동기화하지 않는다. 원본을 갱신할 때 기준 커밋과 해시를 함께 갱신하고
모델 FK·관성·IK와 계획 입출력의 일관성을 확인한다.
현재 실행 경로는 `tamols_solve`와 `terrain_planner_node`이며 별도 모델 시험 도구는 포함하지 않는다.

기준 관절 자세는 `config/profiles/job/home.yaml`의 다리별 `[0, 44.30, -85.94]`도다.
원본 base z=0.45 m는 평지 계획 예제에서 그대로 사용하지 않는다. FK 발 원점을 지면에
맞추는 전체 수직 이동을 명시적으로 적용하여 base z≈0.512059497 m로 예제를 구성했다.
관절 순서는 FL/FR/RL/RR × hip/thigh/calf이며 발 위치는 `*_foot` 링크 원점이다.

메시는 복제하지 않았다. URDF는 RBDL 기구학·관성과 자기 점군 필터의 링크 FK에 사용한다.
이 복제본만으로 visual/충돌 메시 로딩을 지원하지 않는다. 모델 값은 URDF 기준이며
실제 하드웨어 실측 보정의 완료를 의미하지 않는다.

## 자기 점군 필터 형상

`unitree_b2/self_filter_geometry.json`은 31개 visual 링크의 **링크 좌표 경계**다.
각 OBJ/STL 꼭짓점에 URDF visual의 scale과 origin(위치·회전)을 적용한 후
축별 최소·최대를 추출했다. 런타임에서는 이 경계에 padding을 더하고 측정 관절각의
FK로 이동·회전시킨다. 따라서 하나의 몸통 박스 대신 링크별 방향 박스로 제거한다.
메시 표면 자체의 정밀 충돌 판정은 아니며 링크 박스 내부의 빈 공간도 제거 대상이다.

- 메시 원본: `b2_deploy_ws/model/assets`
- 메시 기준 커밋: `761f5a72d84bab7430d3a1307b05370140ab9543`
- 추출 당시 해당 메시 폴더에 미커밋 변경 없음. 원본 저장소는 읽기만 했다.
- URDF SHA-256, 메시별 SHA-256, 링크별 원본 메시 이름은 JSON에 기록한다.
- 설치 시 `model/`과 함께 복사하므로 다른 저장소의 절대 경로가 필요하지 않다.
- URDF 해시 또는 visual 링크 목록이 JSON과 다르면 노드 시작을 거부한다.

저장소 루트에서 원본 메시 경로와 기준 커밋을 지정해 재생성한다.

```bash
python3 b2_terrain_planner/scripts/generate_self_filter_geometry.py \
  --urdf b2_terrain_planner/model/unitree_b2/b2.urdf \
  --mesh-dir ../b2_deploy_ws/model/assets \
  --source-revision 761f5a72d84bab7430d3a1307b05370140ab9543 \
  --output b2_terrain_planner/model/unitree_b2/self_filter_geometry.json
```

모델 갱신 시 JSON을 재생성하고 이 문서의 기준 커밋도 갱신한다. 추출기는 OBJ와
binary/ASCII STL을 지원한다. 다른 형식이나 누락된 메시를 조용히 생략하지 않는다.
필터 여유는 JSON을 편집하지 않고 `config/b2_terrain.yaml`에서 설정한다.
