# 테스트 샘플

rosbag에서 뽑은 작은 스캔·주행 기록이다. pytest에서 쓰고, 레포에 커밋한다. rosbag 원본은 커밋하지 않는다.
core 함수를 바꾸면 여기 샘플을 쓰는 테스트를 함께 쓴다 ([AGENTS.md](../../AGENTS.md) 규칙 6).

```bash
python3 scripts/extract_samples.py bags/lap1 --every 20 --max 30   # bag → 스캔·이미지 샘플
```

| 파일 | 형식 | 읽는 법 |
| --- | --- | --- |
| `<bag>/scan_*.npy` | (N, 2) 배열, 각 행은 [거리 m, 각도 rad]. `/scan_filtered` 라 REP-103 좌표, 무효 빔 NaN | `ranges, angles = np.load(path).T` |
| `<bag>/image_*.png` | 카메라 원본을 BGR 로 바꾼 것 (BEV 가 아니다) | `img = cv2.imread(path)` |
| `<bag>/*.npz` | 여러 토픽을 시각과 함께 배열로 (아래 표) | `np.load(path)` |

폴더 이름은 bag 이름(`월일_시분`)이다. `sim_autolab/` 은 bag 이 아니라 f1sim_ms autolab 시뮬에서 바로 저장한 것이다.
가짜 스캔이 필요하면 `perception/core/synth.py` 로 만든다.

<details>
<summary>실차 스캔 (12/1, 12/3, 12/8, 12/10, 12/16)</summary>

12/1 것은 bag 뷰어 내보내기(10 Hz, mm 단위)에서 한 장씩 뽑았다. 형식은 같다.

| 파일 | 상황 | 쓰는 테스트 |
| --- | --- | --- |
| `1201_2018/scan_03605.npy` | 36.0 s. 검은 덕트 직선, 유효 빔 47 %. 녹화 당시 /mode 가 GAP↔STOP 을 깜빡이며 기어가던 곳 | `test_dwa.py` (DWA 가 멈추지 않는다) |
| `1201_2024/scan_01655.npy` | 16.5 s. 넓어진 코너(바깥 움푹, 박스) 앞, 왼쪽으로 꺾어 통과한 방향 | `test_dwa.py` (goal 이 방향을 정한다) |
| `1201_2025/scan_05302.npy` | 53.0 s. 같은 코너를 반대로, 오른쪽으로 꺾어야 하는 방향. 이 직후 움푹한 곳으로 들어가 54.8 s 에 갇혔다 | `test_dwa.py` |
| `1203_1554/scan_03440.npy` | 34.4 s. 덕트 입구, 정면 약 0.8 m 에 대각 벽, 통로는 왼쪽 앞. wall_planner 는 벽을 못 찾아(valid=false) lost_speed 로 직진해 35.8 s 에 0.23 m 앞에서 AEB | `test_dwa.py` (DWA 는 왼쪽으로 튼다) |
| `1203_1726/scan_duct_fast.npy` | fast+DWA 5.96 s. 폭 1 m 검은 덕트 직선(유효 빔 78 %). 2.5 m/s 에서 DWA 가 +13° 를 내 AEB | `test_steer_guard.py` (필터가 거의 직진으로 바꿔 지나간다) |
| `1203_1727/scan_corner_inside.npy` | safe+wall_gap 17.7 s. 왼쪽 코너 안쪽 덕트에 0.3 m 로 붙은 채 +25° → 안쪽 모서리에 AEB 5번 반복. +10~15° 는 비어 있다 | `test_steer_guard.py` |
| `1203_1727/scan_corner_deadend.npy` | 175.4 s. 오른쪽 직각 코너 정면 벽 0.45 m, 어느 조향도 0.3 m 안에서 막혀 12.7 s 동안 못 빠져나왔다 (후진이 필요) | `test_steer_guard.py` |
| `1208_2235/scan_exit_open.npy` | 20.0 s. ccw 덕트 출구. 정면 60° 유효 0 %, 옆 벽(5~6 m)은 보여 전체 53 %. 예전 blind 판정이 여기서 차를 세웠다 | `test_manager.py` (blind 아님, front_empty_speed 로 감속) |
| `1210_1739/scan_duct_mouth_edge.npy` | 16.8 s. 덕트 입구. 끝단이 차 바로 옆 (통로 안 가장 가까운 점 0.2 m) 짧은 묶음으로 잡혀 매 바퀴 GAP 을 켰다 | `test_observe.py` (obstacle_new 아님) |
| `1210_1739/scan_box_ahead.npy` | 20.9 s. 덕트 안 박스 약 1.5 m 앞 | `test_observe.py` (GAP 을 켠다) |
| `1210_1739/scan_corner_stuck.npy` | 28.0 s. 두 번째 코너, 정면 벽 0.13 m. DWA valid=false 로 0 m/s, AEB 아님, 15 초 정지 | `test_manager.py` (갇힘 → 후진) |
| `1210_1916/corner2_hold.npz` | 54.6~55.1 s `/dwa_state` 의 코스 기억 상태 `t, s, d, psi_deg, k` 와 녹화된 `goal_x, goal_y`. 거리만 코너 2 를 넘고 덜 꺾은 동안 goal 이 왼쪽으로 뒤집혔다 | `test_course.py` (goal 은 오른쪽) |
| `1216_2307/box_approach.npz` | 20.25~21.10 s 덕트 박스 접근 18장. `ranges` (18, 840), `angles`, 녹화 때의 `speed`(odom), `prev_steer`(rad), `goal_x/y`, `corner`, `mode`. 박스 약 1 m 앞에서 예전 clear 항이 0.6 m/s 로 떨어뜨렸다 | `test_dwa.py` (TestClearCredit, TestDespike) |

</details>

<details>
<summary>실차 차선 점 (12/10, 12/17)</summary>

| 파일 | 내용 | 쓰는 테스트 |
| --- | --- | --- |
| `1210_1724/lane_line_corner.npy` | (N, 2) BEV 지면 점 x, y (m, 후륜축 기준). 31.8 s 왼쪽 코너에서 오른쪽 테이프 한 줄만 39° 기울어 보였다. `_group_components` 결과를 4개마다 1개 | `test_lane.py` (법선 방향으로 lane_width/2. 옆 0.4 m 조각이 있어도 follow_side 로 바깥 선만) |
| `1210_1724/lane_corner_pieces.npz` | 9.50~9.66 s 연속 7프레임의 `_group_components` 선 2개 (`f{k}_{j}`: (N, 2) 지면 점, 3개마다 1개, `t{k}`: 시각). CCW 왼쪽 코너 앞, 바깥(오른쪽) 테이프의 세로 조각과 앞을 가로지르는 가로 조각 | `test_lane.py` (같은 쪽에 둘이면 경계 자리에 가까운 세로 조각) |
| `1217_1419/lane_corner_flip.npz` | `/lane_state` waypoint 7점씩. `flip_*`: 44.2~45.0 s 22프레임, CCW 카메라 구간 왼쪽 코너에서 조향 +19/−1/+24/−4/+25/0° 로 번갈아 나오다 0° 로 굳었다 (사람이 정지). `smooth_*`: 30~32 s 62프레임, 같은 코너를 잘 돈 랩. `{prefix}_t`, `_xs`, `_ys` (N, 7) | `test_lane_ctrl.py` (TestTurnHold: 왼쪽을 붙잡는다, 잘 돈 랩은 거의 그대로) |

</details>

<details>
<summary>시뮬 스캔 (<code>sim_autolab/</code>)</summary>

| 파일 | 상황 | 쓰는 테스트 |
| --- | --- | --- |
| `scan_kink_stuck.npy` | 12/2, (5.30, 1.31) 101°. 오른쪽 덕트 통로의 왼쪽 꺾임에서 바깥 덕트에 붙어 AEB 로 멈추고 풀리지 않았다 (앞 0.58 m) | `test_recover.py` |
| `scan_kink_approach.npy` | 같은 꺾임 0.9 m 앞, (5.19, 0.46) 73°. 예전 wall 계획(정면 목표점)으로 다가가던 순간. `tools/sim_check` 에서 저장 | `test_wall.py` |

</details>

<details>
<summary>주행 기록 배열 (<code>*.npz</code>, <code>*_path.npy</code>)</summary>

| 파일 | 내용 | 쓰는 곳 |
| --- | --- | --- |
| `1124_2058/drive.npz` | 11/24 사람이 조이스틱으로 앞으로 몬 34초의 속도 명령과 odom. odom 부호를 고치기 전 (`speed_report.py --save-npz`) | `test_drive_stats.py`, `test_odom_sign.py` |
| `1203_1727/odom_check.npz` | 0~100 s 의 servo, odom, imu, core, cmd (odom·imu·core 는 25 Hz 로 솎음). 조향 게인 −0.934 로 주행 중 odom yaw ÷ 자이로 ≈ 1.05, 70~80 s 사람이 들고 돌림 | `tools/odom_check/test_odom_check.py` |
| `1203_1554/odom_check.npz` | 같은 형식, 25~80 s. 조향 게인 −0.791 (odom yaw 1.2배), 71.7 s 0.4 m/s 코너 스톨(ERPM ±350, 73 A) | `tools/odom_check/test_odom_check.py` |
| `1203_1554/slam_lap1_path.npy` | SLAM 으로 얻은 한 바퀴 경로 (`tools/slam_test`) | `test_speed_profile.py`, `tools/speed_profile/plan.py` |
| `1203_2108/fsm_trace.npz`, `1203_2111/fsm_trace.npz` | 12/3 21시 DWA 주행 (safe 3바퀴, fast 4바퀴). 스캔(20 Hz)마다 observe() 결과, 차선 valid, 덕트 끝까지 남은 거리(`/dwa_state` 의 s 로 계산), 녹화 당시 /mode. 덕트 안 노란 위치 표시 테이프가 차선으로 잡힌다 (`scripts/extract_fsm_trace.py`) | `mode_manager/test/test_fsm_replay.py` |

</details>

## bag 을 우리 노드에 다시 넣어 보기

샘플 추출은 bag 파일만 읽으므로 도메인과 상관없다. bag 을 우리 노드에 다시 넣어 볼 때는 도메인을 맞춘다.
**센서 토픽만 재생해야** 기록된 `/drive` 가 차로 나가지 않는다.

```bash
export ROS_DOMAIN_ID=2
ros2 bag play bags/lap1 --topics /scan /flir_camera/image_raw /odom
```
