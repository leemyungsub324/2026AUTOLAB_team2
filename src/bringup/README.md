# bringup

차를 띄우는 패키지다. 알고리즘은 없고, **launch 파일**(어떤 노드를 어떤 설정으로 띄울지)과 **파라미터 YAML**(모든 숫자)이 여기에 모여 있다. 다른 패키지의 코드에는 숫자를 쓰지 않으므로, 값을 바꾸려면 거의 항상 이 패키지의 `config/` 를 고친다.

## 폴더 구성

```text
bringup/
├── launch/
│   ├── race.launch.py      실차 전체 = drivers + stack
│   ├── drivers.launch.py   센서·VESC·조이스틱 드라이버와 static TF
│   ├── stack.launch.py     우리 노드 (perception, local_grid, control, mode_manager)
│   └── tape_replay.launch.py  bag 재생 + lane_detector + local_grid + rviz. 테이프 → /scan_int 확인용
├── config/                 파라미터. 아래 표 참고
├── bringup/
│   ├── domain.py           ROS_DOMAIN_ID = '2'. launch 가 읽는다
│   └── mount.py            mount.yaml → base_link 기준 센서 위치 계산
└── test/                   설정이 코드·문서와 어긋나지 않는지 검사
```

## launch 파일의 관계

```text
race.launch.py ─┬─ drivers.launch.py ── TEA, 카메라, VESC 3개 노드, ackermann_mux, joy, joy_teleop, static TF 2개
                └─ stack.launch.py ──── scan_filter, lane_detector, (lane_model), local_grid, wall_follow, gap_follow, lane_follow, mode_manager
                                        (mount_tf:=true 면 static TF 2개. 시뮬레이터용)
```

| 언제 | 무엇을 띄우나 |
| --- | --- |
| 실차 자율주행 | `race.launch.py` |
| 수동 주행으로 rosbag 수집 | `drivers.launch.py` 만 |
| 시뮬레이터, rosbag 재생으로 우리 노드 시험 | `stack.launch.py` 만 ([SIM_STACK.md](../../SIM_STACK.md)) |
| bag 으로 카메라 테이프 → `/scan_int` 만 확인 | `tape_replay.launch.py` ([docs/reactive.md](../../docs/reactive.md) 1절) |

```bash
export ROS_DOMAIN_ID=2                                                     # 2조 도메인
source install/setup.bash                                                  # 빌드한 패키지 불러오기
ros2 launch bringup race.launch.py profile:=safe camera_serial:=25320907   # 실차 전체
ros2 launch bringup drivers.launch.py camera_serial:=25320907              # 드라이버만
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true   # 우리 노드만 (시연 트랙 시뮬레이터)
```

launch 인자(`profile`, `force_mode`, `mount_tf`, `use_model`, `model_dir`, `motor`, `use_camera`, `camera_serial`, `image_topic`)의 뜻은 [루트 README](../../README.md#빌드와-실행)에 표로 있다. 두 launch 파일 모두 터미널 설정과 상관없이 노드를 도메인 2로 띄운다.

## 파라미터가 노드에 들어가는 방식

`stack.launch.py` 는 노드마다 YAML 두 개를 차례로 넘긴다. 뒤의 것이 앞의 것을 덮어쓴다.

```text
config/safe.yaml  (모든 값의 기본)
   + config/<profile>.yaml  (fast, sim, autolab. 바꿀 값만 적혀 있다)
   = 노드 파라미터
```

노드는 코드에 기본값을 두지 않는다. YAML에 값이 빠지면 노드가 시작하자마자 멈춘다. `test/test_config.py` 가 YAML 키와 코드의 파라미터 dataclass(`*Params`)가 맞는지 미리 검사해 준다.

## config 파일

| 파일 | 누가 읽나 | 내용 |
| --- | --- | --- |
| `safe.yaml` | 우리 노드 전부 | 기본 파라미터. 안전한 속도 |
| `fast.yaml` | 우리 노드 | 속도형 프로필. safe 위에 덮어쓴다 |
| `sim.yaml` | 우리 노드 | f1sim_ms 파이프 맵·Levine 용. LiDAR 270°, odom 토픽 등 |
| `autolab.yaml` | 우리 노드 | f1sim_ms 시연 트랙 시뮬레이터 용. odom 토픽만 바꾼다 (LiDAR, 카메라는 실차와 같게 흉내 낸다) |
| `tape_replay.rviz` | rviz | `tape_replay.launch.py` 화면 (테이프 점, local_grid, /scan_int) |
| `mount.yaml` | launch (`mount.py`) | 센서 장착 위치. ROS 파라미터가 아니고 static TF를 만드는 데 쓴다 |
| `ost.yaml` | lane_detector | 카메라 내부 파라미터 (체커보드 보정 결과) |
| `tea.yaml` | ydlidar 드라이버 | LiDAR IP, 회전 속도 등 |
| `camera.yaml` | spinnaker 드라이버 | 노출, 비닝, 프레임레이트 |
| `vesc.yaml` | VESC 노드 3개 | 공통 설정 |
| `motor_3300.yaml`, `motor_4100.yaml` | VESC 노드 | 모터별 ERPM 게인, 서보 오프셋. `motor:=` 로 고른다 |
| `mux.yaml` | ackermann_mux | `/drive`(자율)와 `/teleop`(조이스틱)의 우선순위 |
| `joy_teleop.yaml` | joy, joy_teleop | 조이스틱 버튼 매핑. LB 수동, RB 자율 허용 |

## 센서 위치 → static TF

```text
mount.yaml ─ plate (차에서 잰 판 위치) + laser_on_plate, camera_on_plate (도면 값)
    → bringup/mount.py: sensor_pose()
    → drivers.launch.py: static_transform_publisher  base_link → laser, base_link → camera
```

도면 값(`*_on_plate`)과 실측 값(`plate`)을 섞지 않는다. 근거는 [docs/hardware.md](../../docs/hardware.md).

## 테스트

ROS 없이 돈다.

```bash
python3 -m pytest src/bringup     # 설정·도메인·장착 위치 검사
```

| 파일 | 검사하는 것 |
| --- | --- |
| `test_config.py` | YAML 키 ↔ 코드의 `*Params` dataclass |
| `test_core_rules.py` | `core/` 폴더가 numpy, OpenCV 말고는 import 하지 않는지 (CLAUDE.md 규칙 1) |
| `test_mount.py` | mount.yaml 과 lane_detector 의 카메라 높이·pitch 가 맞는지 |
| `test_ros_domain.py` | launch, 스크립트, 모든 `.md` 문서의 도메인 값이 2로 같은지 |
