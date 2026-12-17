이명섭의 실행코드 요약본
=============

> 12/17 최종 시연(3바퀴 44초, 43초, 전체 1등) 기준 확정본. 결과와 확정된 값: [docs/final_2026-12-17.md](docs/final_2026-12-17.md).
> `main` 과 `final` 의 주행 코드는 같다. 문서는 `main` 이 최신이다.

## git 가져오기
```bash
BRANCH=final
```
받을 브랜치 이름을 `BRANCH=` 뒤에 넣는다 (`main`, `MS_1203` 등). 두 블록은 **같은 터미널에서 차례로** 실행한다.

```bash                     
cd ~/2026AUTOLAB_team2
git status -s                                  
git add -A                                     
git stash push -m "jetson $(date +%m%d-%H%M)"  
git fetch origin                               
git switch ${BRANCH:?먼저 위에서 BRANCH 를 정하세요}
git pull --ff-only origin $BRANCH            
./scripts/build.sh                             
source install/setup.bash && export ROS_DOMAIN_ID=2
```


## 실행명령어

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash
ros2 launch bringup race.launch.py profile:=fast planner:=dwa course:=ccw  camera_serial:=25320907 use_model:=true model_dir:=models/unet_v1
```
<details>
<summary>resnet18은 이걸로 하기</summary>

```bash
model_dir:=models/resnet18_v3
# ResNet-18 v3
```

</details>

<details>
<summary>프로필, planner, CW/CCW 확인하기</summary>

```bash
profile:=safe planner:=dwa course:=cw
```

</details>

<details>
<summary>구성 고르기 (하나만 시험할 때)</summary>

| 하고 싶은 것 | launch 명령 |
| --- | --- |
| 수동 주행, rosbag 수집 | `ros2 launch bringup drivers.launch.py camera_serial:=25320907` |
| 벽 추종만 | `ros2 launch bringup race.launch.py use_camera:=false force_mode:=WALL` |
| gap만 | `ros2 launch bringup race.launch.py use_camera:=false force_mode:=GAP` |
| 차선만 (고전 검출) | `ros2 launch bringup race.launch.py camera_serial:=25320907 force_mode:=LANE` |
| 차선만 (모델 포함) | 위 명령에 `use_model:=true model_dir:=models/unet_v1` |
| 전체 | `ros2 launch bringup race.launch.py camera_serial:=25320907` (기본 fast + dwa. 방향은 `course:=ccw` 또는 `cw`) |

- 어느 구성이든 AEB 는 동작한다.
- `force_mode` 로 하나만 시험할 때, 다른 제어기가 `process has died` 로 죽는 것은 정상이다. 시험 중인 제어기는 계속 돈다.
- 모든 명령 앞에 `export ROS_DOMAIN_ID=2` 와 `source install/setup.bash`.

</details>

<details>
<summary>launch 인자 (race.launch.py)</summary>

| 인자 | 값 | 기본값 | 뜻 |
| --- | --- | --- | --- |
| `profile` | `fast`, `safe`, `super_fast` | `fast` | 파라미터 프로필. `safe.yaml` 위에 덮어쓴다. `super_fast` 는 시연에 쓰지 않았다 |
| `planner` | `dwa`, `wall_gap` | `dwa` | LiDAR 계획기. `dwa` 면 wall/gap 대신 `/path_dwa` 를 따른다 |
| `course` | `none`, `cw`, `ccw` | `none` | 트랙 도는 방향. 차선은 바깥 선을 따르고, `planner:=dwa` 면 코스 기억도 켠다 |
| `force_mode` | `AUTO`, `WALL`, `GAP`, `LANE` | `AUTO` | 모드 고정 |
| `use_model` | `true`, `false` | `false` | waypoint 모델 사용. false 면 고전 검출만으로 달린다 |
| `model_dir` | 폴더 | `models/current` | `model.onnx`, `meta.json` 위치. 레포 루트 기준 |
| `motor` | `3300`, `4100` | `3300` | 모터별 게인 (kV) |
| `use_camera` | `true`, `false` | `true` | 카메라 드라이버 사용 여부 |
| `camera_serial` | 숫자 | `25320907` | 이 차의 카메라 |
| `rb_toggle` | `true`, `false` | `true` | true: RB 한 번에 자율 ON/OFF. false: RB 누르는 동안만 자율 |

</details>

## 주행 상태 보기 (새 터미널, 차를 띄운 뒤)
터미널에 상태 화면(0.5초 갱신). Ctrl-C 로 끈다.
```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash
python3 scripts/live_watch.py
```

<details>
<summary>lane_viewer 같이 보는법</summary>

차선 화면은 http://localhost:8080 (VS Code: Ctrl+Shift+P → Simple Browser: Show). Ctrl-C 하면 둘 다 꺼진다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.bash
python3 tools/lane_viewer/lane_viewer.py > /tmp/lane_viewer.log 2>&1 &
python3 scripts/live_watch.py; kill %1
```
</details>
<details>
<summary>둘의 CPU 확인 (%CPU 100 = 코어 1개. Orin Nano 는 코어 6개)</summary>

```bash
top -b -n 1 -c -o %CPU | grep -E "%CPU|live_watch|lane_viewer|lane_detector|lane_model" | grep -v grep
```
</details>

## rosbag 녹화 (noimage = rgb raw 제외하고 다 녹화하기) 
```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh noimage 1203_0000
```
<details>
<summary>프리셋별 녹화 명령어</summary>

차를 띄운 뒤 새 터미널에서 실행한다. Ctrl-C 로 끝낸다. 도메인 2 는 스크립트가 직접 정한다.
```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh noimage 1203_1600   # 주행 기본. all 에서 카메라 영상만 빼고 /rosout 추가
./scripts/record_bag.sh all     1203_1600   # 전부 (카메라 영상 포함, 용량 큼)
./scripts/record_bag.sh camera  lane1       # 차선 모델 학습용
./scripts/record_bag.sh lidar   pipe1       # wall/gap/dwa 튜닝, 샘플 추출
./scripts/record_bag.sh motor   erpm1       # ERPM 게인, 서보 오프셋
./scripts/record_bag.sh lap1                # 프리셋을 안 쓰면 all
./scripts/record_bag.sh noimage             # 이름을 빼면 noimage_20261203_160000 같은 이름
```
- 저장 위치는 `bags/<이름>/`. 같은 이름이 있으면 녹화하지 않고 멈춘다.
- 시작할 때 지금 안 나오는 토픽을 알려 준다. 녹화는 그대로 하고, 나중에 나오면 그때부터 담긴다.
- 끝나면 bag 폴더에 그때의 `config/*.yaml` 과 `record_info.txt` (프리셋, 시각, git 커밋, 커밋 안 한 변경 여부) 를 남긴다.

</details>

<details>
<summary>프리셋별로 담기는 토픽</summary>

| 묶음 | 토픽 | 내용 |
| --- | --- | --- |
| COMMON | `/odom` `/teleop` `/ackermann_cmd` `/joy` `/autonomy` `/tf_static` | 누가 어떤 명령을 냈는지, 실제 속도, 자율 ON/OFF, 센서 위치 |
| CAMERA | `/flir_camera/image_raw` `/flir_camera/camera_info` | 카메라 영상 (용량 대부분) |
| LIDAR | `/scan` `/scan_filtered` | 라이다 원본과 보정 후 |
| MOTOR | `/sensors/core` `/sensors/servo_position_command` `/sensors/imu` `/commands/motor/speed` `/commands/servo/position` | VESC 의 ERPM·전류·전압·듀티, IMU, 모터·서보 명령 |
| OURS | `/drive` `/drive_wall` `/drive_gap` `/drive_lane` `/lane_state` `/lane_waypoints_model` `/mode` `/path_wall` `/path_gap` `/path_dwa` `/dwa_state` | 우리 노드 출력: 제어 명령, 차선, 모드, 목표점, DWA 상태 |

| 프리셋 | COMMON | CAMERA | LIDAR | MOTOR | OURS | 그 밖 |
| --- | :---: | :---: | :---: | :---: | :---: | --- |
| `camera` | O | O | | | | |
| `lidar` | O | | O | | | |
| `motor` | O | | | O | | |
| `all` | O | O | O | O | O | |
| `noimage` | O | `camera_info` 만 | O | O | O | `/rosout` (노드 경고·오류 로그) |

- `/lane_bev` 는 어느 프리셋에도 없다. bag 으로 BEV 를 보려면 `lane_viewer.py --bag` 이 다시 만든다.
- `noimage` 는 영상이 없어서 차선 모델 학습에는 못 쓴다. 학습용은 `camera` 나 `all`.

</details>

## bag to gz
bag 을 bag 뷰어용 `<이름>.viz.json.gz` 로 바꾼다. 결과는 bag 폴더 안에 생긴다. 끝의 `~/2026AUTOLAB_bags/1203_1554` 가 rosbag 경로다.

두 블록은 같은 일을 하고, ROS 환경을 불러오는 파일만 다르다. 터미널 쉘에 맞는 것 하나만 쓴다 (`echo $SHELL` 로 확인).
- `install/setup.bash` 는 bash 전용이다. zsh 에서 source 하면 경로를 잘못 잡아 `No module named 'msgs'` 로 실패한다 (12/3 확인).
- zsh 는 `install/setup.zsh` 를 쓴다. 개발 PC(zsh) 용.
- bash 블록은 `bash -c` 로 bash 를 따로 띄우므로 zsh 터미널에서 붙여 넣어도 된다. 헷갈리면 이쪽. Jetson(bash) 도 이것.

```zsh
# zsh 터미널 (개발 PC)
cd ~/2026AUTOLAB_team2 && zsh -c 'source install/setup.zsh && python3 tools/bag_viz/export_bag.py ~/2026AUTOLAB_bags/1203_1554'
```
```bash
# bash 터미널 (Jetson), 또는 어느 쉘이든
cd ~/2026AUTOLAB_team2 && bash -c 'source install/setup.bash && python3 tools/bag_viz/export_bag.py ~/2026AUTOLAB_bags/1203_1554'
```

## 그 밖의 점검·분석 (필요할 때)
모두 `cd ~/2026AUTOLAB_team2 && source install/setup.bash` 뒤에 실행한다.

<details>
<summary>주행 전 점검</summary>

```bash
./scripts/check_car.sh        # 설치·하드웨어 연결을 읽기만 해서 점검. [FAIL] 이 있으면 주행 금지
./scripts/stop_stack.sh --dry # 지난번 launch 노드가 남아 있는지 보기만 한다
./scripts/stop_stack.sh       # 남은 노드를 실제로 끈다 (launch 다시 띄우기 전에)
```
터미널을 그냥 닫으면 노드가 남아서 다음 실행과 같은 토픽에 계속 명령을 낸다 (12/2 시뮬: 옛 gap_follow 가 /drive_gap 에 계속 냄).

</details>

<details>
<summary>주행 중 지연 재기 (Jetson 에서)</summary>

```bash
export ROS_DOMAIN_ID=2
python3 scripts/latency_report.py --live   # 스캔 → /ackermann_cmd 지연(ms)을 5초마다 요약. Ctrl-C 로 끝
```
노트북에서 돌리면 두 컴퓨터의 시계 차이가 섞이므로 반드시 Jetson 에서. 자율(RB) 중인 구간만 의미가 있다.

</details>

<details>
<summary>주행 후 bag 분석</summary>

```bash
export ROS_DOMAIN_ID=2
python3 scripts/latency_report.py bags/1203_1600                      # 스캔 → 명령 지연
python3 scripts/scan_report.py bags/1203_1600 --topic /scan_filtered  # 라이다 주파수, 구간별 유효 빔 비율
python3 scripts/speed_report.py bags/1203_1600                        # 속도 명령과 실제 odom 비교, 스톨 구간
python3 tools/odom_check/report.py yaw   bags/1203_1600               # odom 회전과 IMU 자이로 비교 (조향 게인)
python3 tools/odom_check/report.py stall bags/1203_1600               # 저속 스톨 구간
ros2 bag info bags/1203_1600                                          # 길이, 토픽별 메시지 수
```
- `speed_report`, `odom_check` 는 `motor`, `all`, `noimage` 프리셋 bag 이 필요하다 (`/sensors/core`, `/sensors/imu`).
- `latency_report` 는 docstring 상 `all` 기준. `noimage` 에도 `/scan` 은 있지만 아직 확인 안 함.
- 개발 PC 에서는 앞에 `PYTHONNOUSERSITE=1` (numpy 2 충돌).

</details>

<details>
<summary>launch 로그 파일 (bag 안 뜬 주행 되짚기)</summary>

launch 터미널에 찍힌 로그는 `~/.ros/log/` 에 자동으로 남는다.
```bash
ls -td ~/.ros/log/*/ | head -3   # 최근 launch 로그 폴더 (이름 = 띄운 시각)
grep -h "STOP\|RECOVER\|자율주행" $(ls -td ~/.ros/log/*/ | head -1)launch.log | tail -30   # 마지막 launch 의 멈춤·자율 기록
```

</details>

<details>
<summary>odom 보정 시험 (ERPM 게인, 12/15 줄자 6회로 4200 확정)</summary>

```bash
./tools/odom_check/speed_steps.sh 0   # /drive 로 0.3 → 0.8 m/s 계단을 3초씩 (RB 한 번 = 자율 ON 일 때만 움직임. 끝나면 RB 로 끈다)
python3 tools/odom_check/report.py distance bags/dist_1 --actual 5.12 5.08 5.15   # 줄자 거리와 odom 비교
```
녹화는 다른 터미널에서 `./scripts/record_bag.sh motor dist_1`. 절차는 docs/archive/week14_CONTROL_old.md.

</details>



