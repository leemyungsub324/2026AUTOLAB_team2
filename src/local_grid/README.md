# local_grid

LiDAR 점(`/scan_filtered`)과 카메라 테이프 점(`/tape_points`)을 기억했다가, 360° 가상 스캔 `/scan_int` 로 낸다.
gap_follow 와 wall_follow 가 이것을 본다. 카메라 테이프가 LiDAR 벽처럼 보이므로 차선 구간도 gap follow 로 달린다 (`use_wall: false`, 11/26 결정).
**AEB 는 이 토픽을 보지 않는다** (mode_manager 는 `/scan_filtered` 만 본다).

## 폴더 구성

```text
local_grid/
├── local_grid/
│   ├── local_grid_node.py   노드: 메시지 ↔ numpy, core 호출, 발행
│   └── core/grid.py         알고리즘. 순수 함수, rclpy 없음
└── test/test_grid.py
```

## 입력과 출력

| 구독 | 쓰는 곳 |
| --- | --- |
| `/scan_filtered` | LiDAR 점. 받을 때마다 `/scan_int` 를 낸다 |
| `/tape_points` | 테이프 점 (lane_detector). 덩어리 번호 포함 |
| `/odom` (`odom_topic`) | 점을 odom 좌표에 놓고, 지금 차 좌표로 다시 옮긴다 |
| TF `base_link → laser` | LiDAR 위치. 시작할 때 한 번 읽는다 (실차 drivers.launch.py, 시뮬레이터 `mount_tf:=true`) |

| 발행 | 내용 |
| --- | --- |
| `/scan_int` | LaserScan 360°. `/scan_filtered` 와 같은 frame, 같은 각도 간격. 빈 각도는 NaN |
| `/local_grid` | OccupancyGrid (rviz 용, 구독자가 있을 때만). 테이프 100, LiDAR 50 |

LiDAR 가 `lidar_timeout_s` 넘게 안 오면 타이머로 기억만 가지고 낸다 (카메라만 있는 bag 재생용).

## 파이프라인

```text
/odom ─────────→ OdomHistory (unmirror_pose: odom_reversed 일 때) ── 시각 → 위치 보간
/tape_points ──→ StampAligner (카메라 시계 차이 제거) → drop_lidar_backed (서 있는 물체) ─┐
/scan_filtered → scan_points ────────────────────────────────────────────────────────────┴→ PointMemory (odom 좌표, 칸마다 최신 1개)
                                                     │
매 스캔: forget(시간, 달린 거리, 격자 밖) → to_car → polar_ranges(LiDAR 기억, 테이프) → merge_scan(지금 LiDAR 우선) → /scan_int
```

파라미터 설명은 [docs/reactive.md](../../docs/reactive.md).
