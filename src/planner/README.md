# planner

지도 위의 글로벌 경로를 만들고 낸다 (feat/map-race). 실행 순서와 파라미터는 [docs/map_race.md](../../docs/map_race.md).

## 폴더 구성

```text
planner/
├── config/planner.yaml          오프라인 planner 설정 (ROS 파라미터 아님)
├── planner/
│   ├── plan_raceline.py         오프라인 도구: 지도 → raceline.csv + 미리보기 PNG
│   ├── global_path_node.py      raceline.csv → /global_trajectory, /global_path, /global_path_speed
│   ├── loc_quality_node.py      /map + /scan_filtered + TF → /loc_quality
│   ├── map_io.py                지도(yaml, png)·CSV 읽고 쓰기 (파일은 core 밖에서)
│   └── core/                    알고리즘. numpy, OpenCV 만
│       ├── centerline.py        통로 채우기 → 뼈대 → 고리 → 중심선, 반폭
│       ├── raceline.py          최소 곡률 경로, 속도 프로파일, plan_track (조립)
│       └── quality.py           스캔과 지도 벽의 겹침 비율
└── test/test_planner_core.py
```

## plan_raceline 순서

```text
planner 맵(테이프 경계를 그린 PNG) → 출발점에서 통로 채우기 → 작은 섬(장애물) 지우기 → Zhang-Suen 뼈대 → 가지 치기
  → 고리 줄 세우기 → 다듬기·0.1 m 간격 → 최소 곡률(상자 제약 최소제곱 active-set, 3회)
  → 곡률 상한 펴기(limit_curvature: 벽 여유를 지키며 라플라시안) → 곡률 → 속도(a_lat, 가속, 감속)
  → raceline.csv (x, y, s, kappa, v)
```

TUM global_racetrajectory_optimization 과 trajectory_planning_helpers 는 쓰지 않았다 (quadprog 등 의존성).
최소 곡률은 점 수를 고정한 2차 차분으로 근사해서, 순수한 최소 곡률보다 조금 짧은 길 쪽으로 간다 (raceline.py 설명).
