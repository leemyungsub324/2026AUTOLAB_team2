# 차량 구동 체크리스트

> 최종 시연(12/17)까지 끝난 차의 값을 채웠다. 빈칸(____)과 빈 체크는 레포에 기록이 없는 항목이고, 차를 새로 올릴 때 다시 확인한다. 확정된 값 모음: [final_2026-12-17.md](final_2026-12-17.md).

차가 있어야 확인할 수 있는 항목이다. 끝낸 항목은 체크하고 측정값을 적는다.
아래의 "확인됨"은 드라이버 소스를 읽어 확인했다는 뜻이고, 실제 하드웨어로 돌려 본 것은 아니다.
보정이 끝난 뒤의 구동 절차는 [FULLSTACK.md](../FULLSTACK.md)에 있다.

**ROS 도메인**: 2조는 `ROS_DOMAIN_ID=2` 를 쓴다. launch와 `record_bag.sh` 는 이 값을 직접 지정하지만, `ros2 topic`, `ros2 run`, rviz는 터미널 값을 따른다. 터미널을 새로 열면 아래 명령 묶음의 첫 두 줄을 먼저 실행한다. 노트북에서 rviz로 볼 때도 같다.

## 1. 설치 (Orin)

```bash
./scripts/check_car.sh   # 먼저 지금 상태를 본다. 읽기만 하고 아무것도 바꾸지 않는다
./scripts/setup.sh    # 외부 드라이버와 의존성 설치, 쉘 설정에 도메인 추가. sudo 비밀번호를 물어볼 수 있다
./scripts/build.sh
source install/setup.bash
./scripts/check_car.sh   # 다시 돌려 FAIL 이 0 인지 본다
```

- [ ] `check_car.sh` 3절: 수업에서 깔아 둔 워크스페이스(f1tenth_system 등)가 있으면 경로를 적는다 ____.
      `~/.bashrc` 가 그 워크스페이스를 자동 source 하면 우리 레포와 같은 패키지(vesc_driver 등)가 섞이므로 그 줄을 주석 처리한다.

- [ ] 새 터미널에서 `echo $ROS_DOMAIN_ID` 가 `2` 다
- [ ] arm64에서 빌드 성공. 카메라 드라이버는 빌드하지 않고 apt 의 `ros-humble-spinnaker-camera-driver` 를 쓴다 (`setup.sh` 가 설치한다. 이유는 `dependencies.repos` 주석)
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

- [ ] **장착 방향**: TEA 윗면 화살표(0°, 케이블 쪽)가 **차 뒤**를 향한다. 사각 60°가 뒤로 가고 전방 ±150°가 보인다.
- [ ] `/scan` 실제 약 20 Hz (`tea.yaml` 은 30 으로 두었지만 bag 에서는 20 Hz 다). angle_min ____ angle_max ____ angle_increment ____ 빔 개수 ____ (예상: −150°, +150°, 30 Hz 면 약 0.36°, 300° 안 약 834개)
- [ ] **스캔이 잘리지 않는가**: 드라이버 로그에 `Real points ... > fixed points ...` 경고가 없고, 5절에서 bag 을 뜬 뒤 `python3 scripts/scan_report.py bags/lap1` 의 유효 각도 범위가 −150° ~ +150° 근처다. 한쪽이 90° 근처에서 끊기면 `tea.yaml` 의 `sample_rate` 를 25로 바꾼다.
- [ ] 방향 맞추기: 5절의 터미널 2 명령으로 `scan_filter` 를 띄우고 `/scan_filtered` 를 rviz에서 본다. (fixed frame `laser`)
      차 **정면**의 물체가 x + 에, 차 **왼쪽**의 물체가 y + 에 나오도록 `safe.yaml` 의 `yaw_offset_deg`, `flip` 을 정한다.
      케이블이 차 뒤를 향하면 예상값은 `yaw_offset_deg: 0`, `flip: false` 다. 예상일 뿐이니 물체를 놓고 확인한다.
- [ ] 후방 빔이 차체에 맞으면 `fov_deg` 를 줄이거나 `range_min` 을 올린다.
- [ ] **스캔 높이**: 레이저 평면은 지면에서 `판 아랫면 높이 + 0.0596 m` 다 (도면 + 데이터시트). 파이프와 박스가 이보다 높은가? 파이프 높이 ____ m, 박스 높이 ____ m, 판 아랫면 높이 **0.094** m → `mount.yaml` 의 `plate.z`
- [x] 후륜축에서 판의 도면 원점(TEA 좌석 중심에서 70 mm 뒤)까지 **0.195** m → `mount.yaml` 의 `plate.x`
- [ ] 전원: TEA 는 9~28 V 를 받는다. 급가속 때도 표시등이 초록으로 유지되는가?

## 3. 카메라 (BFS-U3-23S3C-C, 컬러 USB3)

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup drivers.launch.py camera_serial:=아무값   # 오류 메시지에 실제 시리얼이 나온다
ros2 launch bringup drivers.launch.py camera_serial:=25320907
ros2 topic hz /flir_camera/image_raw
```

- [x] 모델: BFS-U3-23S3C-C. 컬러, USB3. 렌즈 초점거리 ____ (수업 보정값 기준 약 3.6 mm, 수평 화각 85°)
- [ ] 토픽 인코딩이 `bayer_rggb8` 인가? `ros2 topic echo /flir_camera/image_raw --field encoding --once`
- [ ] USB3이면 usbfs 메모리를 늘린다. Spinnaker SDK를 설치하면 자동으로 설정된다.
- [ ] 수업(IRCV 1주차)에서 `/opt/ros/humble/share/spinnaker_camera_driver/launch/driver_node.launch.py` 를 직접 고쳤을 수 있다.
      우리 `drivers.launch.py` 는 이 파일을 쓰지 않고 `camera.yaml` 만 읽으므로 영향이 없다. 카메라 설정은 `camera.yaml` 에서만 바꾼다.
- [ ] 해상도가 640×400 인가? 컬러 모델이 비닝을 거부하면 `camera.yaml` 에서 `binning_x/y` 를 지운다 (1920×1200 으로 동작).
      **rosbag 을 뜨기 전에 해상도를 정한다.** 나중에 바꾸면 라벨과 모델을 다시 만들어야 한다.
- [ ] 양쪽 테이프가 한 화면에 들어오는가? `camera.yaml` 의 `exposure_time` 을 현장 조명에 맞춘다.
- [x] 차선 폭(테이프 중심 간격) **1.17** m (12/1 bag BEV 중앙값) → `safe.yaml` 의 `lane_width_m`
- [ ] 체커보드로 내부 파라미터를 다시 구해 `bringup/config/ost.yaml` 을 바꾼다. 최종 버전도 수업 예제 값이다.
- [ ] BEV 확인: 곧은 차선 위에 차를 세우고 rviz 로 `/lane_bev` 를 본다. 두 테이프가 평행하고 간격이 실측 폭과 같은가?
      아니면 `safe.yaml` 의 `cam_pitch_deg`(평행), `cam_height_m`(간격)을 고친다. 시작값은 도면에서 왔다 ([hardware.md](hardware.md)).

## 4. VESC와 조이스틱

**바퀴를 띄운 상태**에서 먼저 시험한다.

```bash
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup drivers.launch.py use_camera:=false
```

| 조이스틱 입력 | 동작 |
| --- | --- |
| 아무것도 안 누름 | 정지. `joy_toggle` 이 `/teleop` 으로 속도 0을 계속 낸다 |
| LB(4번) 누른 채 스틱 | 수동 주행. 자율도 OFF |
| RB(5번) 한 번 | 자율주행 ON. `/teleop` 이 조용해지고 0.2초 뒤 mux가 `/drive` 를 통과시킨다. 다시 누르면 OFF |

`rb_toggle:=false` 를 붙이면 옛 방식(joy_teleop, RB 누르는 동안만 자율)으로 뜬다.

- [ ] 조이스틱 버튼 번호가 표와 맞는가? (F710 X 모드 기준. D 모드면 조향 축이 2. 다른 패드는 `joy_teleop.yaml` 수정)
- [ ] 조향 부호: 왼쪽 명령에 바퀴가 왼쪽으로 꺾인다. 반대면 `steering_angle_to_servo_gain` 의 부호를 바꾼다.
- [x] 직진 시 서보 오프셋 `steering_angle_to_servo_offset`: **0.5695**  (방법: [archive/week12_MOTOR_CONTROL.md](archive/week12_MOTOR_CONTROL.md) 3절)
- [x] 3300 kV 모터 ERPM 게인 **4200** (13T, 12/15 줄자 직진 6회) → `motor_3300.yaml`. 목표: 1 m/s 명령에 실제 속도 오차 10% 이내
- [x] 모터가 고르게 도는 가장 느린 속도 **0.45** m/s → `safe.yaml` 의 `min_speed`
- [ ] `/odom` 의 속도가 실제 속도와 맞는다. AEB가 이 값을 쓴다.
- [x] 축간 거리 **0.323** m → `vesc.yaml` 의 `wheelbase` 와 `safe.yaml` 의 `lane_follow.wheelbase` (두 값이 같아야 한다)
- [x] 최대 조향각: 서보 끝까지 돌렸을 때의 각도 **왼쪽 24.7** ° (오른쪽 끝은 재지 않았다. 설정은 양쪽 25) → `safe.yaml` 의 `max_steer_deg`

**알아 둘 위험**: RB 토글은 손을 떼도 멈추지 않는다. `/joy` 가 끊기면 joy_toggle 이 정지를 내지만,
F710 패드만 꺼지고 수신기가 마지막 값을 계속 내면 알아채지 못한다. 그때는 launch 터미널에서 `Ctrl-C` 한다.
(`rb_toggle:=false` 의 joy_teleop 은 연결이 끊기면 `/teleop` 이 조용해져서 버튼을 안 눌러도 자율주행이 된다.)
자율주행 시험 전에 배터리를 확인하고, 차 옆에 사람을 둔다.

## 5. 데이터 수집

```bash
# 터미널 1: 드라이버
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 launch bringup drivers.launch.py camera_serial:=25320907

# 터미널 2: 스캔 보정. ros2 run 은 터미널의 도메인을 따른다
export ROS_DOMAIN_ID=2
source install/setup.bash
ros2 run perception scan_filter_node --ros-args --params-file install/bringup/share/bringup/config/safe.yaml

# 터미널 3: 기록. 도메인은 스크립트가 맞춘다. 프리셋: camera | lidar | motor | all | noimage(영상만 뺌)
./scripts/record_bag.sh all lap1

# 수집 후 샘플 추출. bag 파일만 읽으므로 도메인과 상관없다
source install/setup.bash
python3 scripts/extract_samples.py bags/lap1
python3 scripts/scan_report.py bags/lap1          # LiDAR 점검표 (2절)
```

- [ ] 출발 전 곧은 차선 구간에서 두 테이프가 다 보이게 3초 이상 서 있는다. (카메라 pitch 추정에 쓴다)
- [ ] LB로 수동 한 바퀴. 카메라 구간과 파이프 구간, 장애물 옆을 모두 지나간다.
- [ ] 다른 시간대에도 한 번 더 뜬다. (조명 변화 검증)
- [ ] 샘플 커밋, bag 원본은 공유 드라이브에 올리고 README에 링크

## 6. 트랙 실측 → safe.yaml

- [ ] 파이프 구간 폭 ____ m → `half_width`, `max_wall_dist`, `wall_max_dist`, `alongside_half_width`
- [ ] 차폭 ____ m → `corridor_width`, gap의 `half_width`, `aeb_clear_half_width`
- [x] LiDAR에서 차 앞끝까지 **0.16** m → `ttc_margin`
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
ros2 launch bringup race.launch.py camera_serial:=25320907 force_mode:=LANE   # 차선만
ros2 launch bringup race.launch.py camera_serial:=25320907                     # 전체
ros2 topic echo /mode                                                         # 현재 모드 확인
```

`force_mode` 를 빼면 `cluster_scan` 이 구현되어야 차가 움직인다. 그 전에는 STOP과 함께 비어 있는 함수 이름이 로그에 나온다.
