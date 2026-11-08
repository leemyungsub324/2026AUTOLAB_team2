# 차량 구동 체크리스트

차가 있어야 확인할 수 있는 항목이다. 끝낸 항목은 체크하고 측정값을 적는다.
아래의 "확인됨"은 드라이버 소스를 읽어 확인했다는 뜻이고, 실제 하드웨어로 돌려 본 것은 아니다.
보정이 끝난 뒤의 구동 절차는 [FULLSTACK.md](../FULLSTACK.md)에 있다.

**ROS 도메인**: 2조는 `ROS_DOMAIN_ID=2` 를 쓴다. launch와 `record_bag.sh` 는 이 값을 직접 지정하지만, `ros2 topic`, `ros2 run`, rviz는 터미널 값을 따른다. 터미널을 새로 열면 아래 명령 묶음의 첫 두 줄을 먼저 실행한다. 노트북에서 rviz로 볼 때도 같다.

## 1. 설치 (Orin)

```bash
./scripts/setup.sh    # 외부 드라이버와 의존성 설치, 쉘 설정에 도메인 추가. sudo 비밀번호를 물어볼 수 있다
./scripts/build.sh
source install/setup.bash
```

- [ ] 새 터미널에서 `echo $ROS_DOMAIN_ID` 가 `2` 다
- [ ] arm64에서 빌드 성공. Spinnaker SDK는 빌드 중에 내려받는다 (arm64 22.04 패키지 존재 확인됨)
- [ ] VESC udev 규칙. `/dev/sensors/vesc` 로 보여야 한다 ([f1tenth 문서](https://f1tenth.readthedocs.io))

## 2. LiDAR (TEA)

확인됨: YDLidar-SDK와 ydlidar_ros2_driver 모두 TEA를 지원한다. (`YDLIDAR_TEA = 110`, `params/TEA.yaml`, 주파수 10~30 Hz)

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ip addr                         # 이더넷을 192.168.0.x 고정 IP로 설정한다 (TEA 기본 IP 192.168.0.11)
ros2 launch bringup drivers.launch.py use_camera:=false
ros2 topic echo /scan --once --field angle_min
ros2 topic hz /scan
```

- [ ] `/scan` 약 20 Hz. angle_min ____ angle_max ____ angle_increment ____ 빔 개수 ____
- [ ] 방향 맞추기: 5절의 터미널 2 명령으로 `scan_filter` 를 띄우고 `/scan_filtered` 를 rviz에서 본다. (fixed frame `laser`)
      차 **정면**의 물체가 x + 에, 차 **왼쪽**의 물체가 y + 에 나오도록 `safe.yaml` 의 `yaw_offset_deg`, `flip` 을 정한다.
      TEA 기본 설정은 `reversion`, `inverted` 가 켜져 있어서 추측하지 말고 물체를 놓고 확인한다.
- [ ] 후방 빔이 차체에 맞으면 `fov_deg` 를 줄이거나 `range_min` 을 올린다.
- [ ] **스캔 높이**: 스캔 평면이 덕트 파이프와 박스에 모두 닿는가? 파이프 높이 ____ m, 박스 높이 ____ m, LiDAR 높이 ____ m

## 3. 카메라 (BFS-23S3)

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup drivers.launch.py camera_serial:=아무값   # 오류 메시지에 실제 시리얼이 나온다
ros2 launch bringup drivers.launch.py camera_serial:=<시리얼>
ros2 topic hz /flir_camera/image_raw
```

- [ ] 모델 확인: 컬러(`...C`) / 모노(`...M`) ____, USB3 / GigE ____, 렌즈 초점거리 ____
- [ ] USB3이면 usbfs 메모리를 늘린다. Spinnaker SDK를 설치하면 자동으로 설정된다.
- [ ] 해상도가 640×400 인가? 컬러 모델이 비닝을 거부하면 `camera.yaml` 에서 `binning_x/y` 를 지우고 ROI를 쓴다.
- [ ] 양쪽 테이프가 한 화면에 들어오는가? `camera.yaml` 의 `exposure_time` 을 현장 조명에 맞춘다.
- [ ] 화면에서의 차선 폭 ____ px, 실제 폭 ____ m → `safe.yaml` 의 `lane_width_px`, `lane_width_m`

## 4. VESC와 조이스틱

**바퀴를 띄운 상태**에서 먼저 시험한다.

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup drivers.launch.py use_camera:=false motor:=a
```

| 조이스틱 입력 | 동작 |
| --- | --- |
| 아무것도 안 누름 | 정지. `default` 가 `/teleop` 으로 속도 0을 계속 낸다 |
| LB(4번) 누른 채 스틱 | 수동 주행 |
| RB(5번) 누른 채 | 자율주행 허용. `/teleop` 이 조용해지고 0.2초 뒤 mux가 `/drive` 를 통과시킨다 |

- [ ] 조이스틱 버튼 번호가 표와 맞는가? (F710 기준. 다른 패드는 `joy_teleop.yaml` 수정)
- [ ] 조향 부호: 왼쪽 명령에 바퀴가 왼쪽으로 꺾인다. 반대면 `steering_angle_to_servo_gain` 의 부호를 바꾼다.
- [ ] 직진 시 서보 오프셋 `steering_angle_to_servo_offset`: ____
- [ ] 모터 A ERPM 게인 ____, 모터 B ERPM 게인 ____ → `motor_a.yaml`, `motor_b.yaml`. 지금 값은 f1tenth 기본값이다.
- [ ] `/odom` 의 속도가 실제 속도와 맞는다. AEB가 이 값을 쓴다.
- [ ] `vesc.yaml` 의 `wheelbase`: ____ m
- [ ] 최대 조향각: 서보 끝까지 돌렸을 때의 각도 ____ ° → `safe.yaml` 의 `max_steer_deg`

**알아 둘 위험**: RB 데드맨은 조이스틱이 살아 있을 때만 동작한다. 조이스틱 배터리가 떨어지거나 연결이 끊기면
`/teleop` 이 조용해져서 mux가 `/drive` 를 통과시키고, 버튼을 안 눌러도 자율주행이 된다.
자율주행 시험 전에 배터리를 확인하고, 차 옆에 사람을 둔다.

## 5. 데이터 수집

```bash
# 터미널 1: 드라이버
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup drivers.launch.py motor:=a camera_serial:=<시리얼>

# 터미널 2: 스캔 보정. ros2 run 은 터미널의 도메인을 따른다
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 run perception scan_filter_node --ros-args --params-file install/bringup/share/bringup/config/safe.yaml

# 터미널 3: 기록. 도메인은 스크립트가 맞춘다
./scripts/record_bag.sh lap1

# 수집 후 샘플 추출. bag 파일만 읽으므로 도메인과 상관없다
source install/setup.bash
python3 scripts/extract_samples.py bags/lap1
```

- [ ] LB로 수동 한 바퀴. 카메라 구간과 파이프 구간, 장애물 옆을 모두 지나간다.
- [ ] 다른 시간대에도 한 번 더 뜬다. (조명 변화 검증)
- [ ] 샘플 커밋, bag 원본은 공유 드라이브에 올리고 README에 링크

## 6. 트랙 실측 → safe.yaml

- [ ] 파이프 구간 폭 ____ m → `half_width`, `max_wall_dist`, `wall_max_dist`, `alongside_half_width`
- [ ] 차폭 ____ m → `corridor_width`, gap의 `half_width`, `aeb_clear_half_width`
- [ ] LiDAR에서 차 앞끝까지 ____ m → `ttc_margin`
- [ ] 최소 회전 반경 ____ m → `corner_front_dist` (트랙 폭 + 회전 반경 + 여유)
- [ ] 박스 크기 ____ m → `max_obstacle_len`
- [ ] 테이프 끝과 파이프 시작 사이 거리 ____ m → `lost_hold_s` (거리 / `lost_speed` 보다 크게)

## 7. 첫 자율주행

처음에는 제어기 하나만 켜고, 다른 팀원의 코드가 없어도 시험할 수 있다. AEB는 항상 동작한다.

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup race.launch.py use_camera:=false force_mode:=WALL   # 벽 추종만
ros2 launch bringup race.launch.py use_camera:=false force_mode:=GAP    # gap만
ros2 launch bringup race.launch.py camera_serial:=<시리얼> force_mode:=LANE   # 차선만
ros2 launch bringup race.launch.py camera_serial:=<시리얼>                     # 전체
ros2 topic echo /mode                                                         # 현재 모드 확인
```

`force_mode` 를 빼면 `cluster_scan` 이 구현되어야 차가 움직인다. 그 전에는 STOP과 함께 비어 있는 함수 이름이 로그에 나온다.
