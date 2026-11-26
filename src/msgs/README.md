# msgs

우리 팀이 직접 정의한 ROS 메시지 패키지다. 노드는 없다. `LaneState`(차선 waypoint), `Trajectory`(글로벌 경로), `TrackStatus`(경로 추종 상태) 세 개다.

다른 패키지가 모두 Python(`ament_python`)인 것과 달리 이 패키지는 CMake(`ament_cmake`)다. ROS 메시지는 빌드할 때 Python·C++ 코드로 생성되어야 하기 때문이다.

## 폴더 구성

```text
msgs/
├── msg/
│   ├── LaneState.msg     차선 waypoint 배열
│   ├── Trajectory.msg    글로벌 경로 (x, y, s, kappa, v). feat/map-race
│   └── TrackStatus.msg   경로 추종 상태 (횡오차, 카메라 차이, 경로 막힘). feat/map-race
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

## 메시지를 바꾸려면

1. [docs/interfaces.md](../../docs/interfaces.md) 의 메시지 절을 먼저 고친다.
2. `msg/LaneState.msg` 를 고친다. 새 `.msg` 파일을 만들면 `CMakeLists.txt` 의 `rosidl_generate_interfaces` 에도 추가한다.
3. 다시 빌드하고 확인한다.

```bash
export ROS_DOMAIN_ID=2                           # 2조 도메인
./scripts/build.sh --packages-up-to bringup      # msgs 포함 우리 패키지 빌드
source install/setup.bash                        # 새로 생성된 메시지 불러오기
ros2 interface show msgs/msg/LaneState           # 바뀐 정의가 보이는지 확인
```
