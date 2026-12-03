# msgs

우리 팀이 직접 정의한 ROS 메시지 패키지다. 노드는 없다. `LaneState`(차선 waypoint)와 `LocalPath`(LiDAR 계획의 목표점) 두 개다.

다른 패키지가 모두 Python(`ament_python`)인 것과 달리 이 패키지는 CMake(`ament_cmake`)다. ROS 메시지는 빌드할 때 Python·C++ 코드로 생성되어야 하기 때문이다.

## 폴더 구성

```text
msgs/
├── msg/
│   ├── LaneState.msg   차선 waypoint 배열
│   └── LocalPath.msg   LiDAR 계획(local_planner)의 목표점과 clearance
├── CMakeLists.txt      메시지 코드 생성 설정
└── package.xml
```

## LaneState

```text
std_msgs/Header header
bool      valid        # 경로를 믿을 수 있는가. false면 x, y 는 비어 있다
uint8     num_lines    # 보이는 테이프 선 수 0, 1, 2. 모델 출력에서는 항상 0
float32[] x            # m, 후륜축(base_link) 기준 전방. 가까운 점부터
float32[] y            # m, 왼쪽 +. x 와 길이가 같다
```

| 토픽 | 발행 | 구독 |
| --- | --- | --- |
| `/lane_state` | perception/lane_detector (고전 검출) | control/lane_follow, mode_manager |
| `/lane_waypoints_model` | perception/lane_model (학습 모델) | control/lane_follow |

waypoint 개수와 거리는 `bringup/config/safe.yaml` 의 `lane_detector.waypoint_dists_m` 이 정한다.

## LocalPath

```text
std_msgs/Header header   # stamp = 계획에 쓴 스캔의 시각, frame_id = base_link
bool      valid          # 따라갈 경로가 있는가. false면 x, y 는 비어 있다
float32[] x              # m, 후륜축(base_link) 기준 전방. 가까운 점부터, 마지막 점이 목표점
float32[] y              # m, 왼쪽 +. x 와 길이가 같다
float32   clearance      # m, 정면으로 비어 있는 거리. 속도를 정하는 데 쓴다. 막힌 것이 없으면 inf
```

| 토픽 | 발행 | 구독 |
| --- | --- | --- |
| `/path_wall` | local_planner/wall_planner | control/wall_follow |
| `/path_gap` | local_planner/gap_planner | control/gap_follow |
| `/path_dwa` | local_planner/dwa_planner (`planner:=dwa` 일 때) | control/wall_follow, gap_follow (launch 가 위 두 토픽 대신 연결) |

## 메시지를 바꾸려면

1. [docs/interfaces.md](../../docs/interfaces.md) 의 메시지 절을 먼저 고친다.
2. `msg/` 의 `.msg` 파일을 고친다. 새 `.msg` 파일을 만들면 `CMakeLists.txt` 의 `rosidl_generate_interfaces` 에도 추가한다.
3. 다시 빌드하고 확인한다.

```bash
export ROS_DOMAIN_ID=2                           # 2조 도메인
./scripts/build.sh --packages-up-to bringup      # msgs 포함 우리 패키지 빌드
source install/setup.bash                        # 새로 생성된 메시지 불러오기
ros2 interface show msgs/msg/LaneState           # 바뀐 정의가 보이는지 확인
```
