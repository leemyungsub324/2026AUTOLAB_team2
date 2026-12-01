# 차선 감시 (lane monitor)

학습한 waypoint 모델을 조향에 쓰지 않고, `/scan_int`(LiDAR + HSV 테이프 + local_grid 기억)를 감시하는 독립 센서로 쓴다.
코드는 `src/mode_manager/mode_manager/core/lane_monitor.py`, 연결은 `core/manager.py` 와 `mode_manager_node.py`.

## 무엇을 비교하나

```text
/scan_int (laser frame) ─ scan_to_base ─ corridor_centers ─┐
                         (후륜축 좌표)   (x 마다 좌우 벽의 가운데) ├─ lane_deviation ─ MonitorLatch ─ capped → 속도 ≤ monitor_speed_cap
/lane_waypoints_model ──────────────── path_y_at ──────────┘   (|차| 중앙값, m)   (히스테리시스)
                                       (같은 x 에서 모델 y)          └→ /lane_dev (std_msgs/Float32, NaN = 판단 불가)
```

- 비교하는 x 는 `monitor_xs_m` (모델 waypoint 거리 1.0~2.5 m 와 같다). 각 x 에서 ±`monitor_band_m` 안의 점만 본다.
- 왼쪽 벽은 y > 0 중 가장 가까운 점, 오른쪽 벽은 y < 0 중 가장 가까운 점. 폭이 `monitor_min_width_m`~`monitor_max_width_m` 밖이면 그 x 는 버린다.
- 버리지 않은 x 가 `monitor_min_valid` 개 이상일 때만 편차(중앙값)를 낸다.
- 계산은 `/scan_int` 를 받을 때(약 20 Hz) 한 번. 모델 출력은 받은 지 `monitor_max_age_s` 안의 것만 쓴다.
  시각은 `header.stamp` 가 아니라 **받은 시각**이다 (11/24 bag 에서 카메라 stamp 가 2.477 s 어긋났다).

## 원칙

- **조향은 바꾸지 않는다. 속도 상한만 낮춘다.** 모델이 아직 실차 검증 전이다 (`qualified_for_vehicle: false`).
- **STOP 을 내지 않는다.** STOP 은 지금처럼 AEB, 스캔 끊김, 명령 끊김, 예외만 낸다. 감시 코드에서 예외가 나도 차는 서지 않는다 (로그만).
- 판단할 수 없으면(모델 없음·죽음·오래됨, 통로를 못 구함, TF 를 아직 못 읽음) NaN 으로 두고 아무것도 하지 않는다. 주행은 감시를 끈 것과 같다.
- 장애물을 피하는 동안(`obstacle_ahead` 또는 `obstacle_alongside`)에는 통로 가운데와 차선 가운데가 원래 다르므로 카운터를 멈춘다.
- 상한 중에 판단 불가가 `monitor_nan_release_s` 이어지면 상한을 푼다.
- 기본은 꺼짐 (`monitor_enable: false`). 아래 "켜기 전에" 를 통과한 뒤 켠다.
- lane_follow 의 모델 사용(`use_model`)과 별개다. `monitor:=true` 만 주면 lane_follow 는 고전 경로만 따라간다.

### 무엇을 잡고 무엇을 못 잡나

| 틀린 곳 | 잡나 | 이유 |
| --- | --- | --- |
| HSV 오검출 (노란 안내판, 갈색 덕트를 테이프로) | 잡는다 | 모델은 영상 전체를 보므로 엉뚱한 점에 끌려가지 않는다 |
| local_grid 기억 (odom 오차로 밀린 테이프) | 잡는다 | 모델은 지금 영상만 본다 |
| 카메라 보정 (높이, pitch) | 잘 못 잡는다 | HSV 테이프와 모델이 같은 BEV 변환을 쓰므로 함께 틀린다 |
| 모델 자체의 오류 | 상한이 걸린다 | 둘 중 누가 틀렸는지는 모른다. 그래서 조향은 건드리지 않는다 |

## 파라미터 (`safe.yaml` 의 `mode_manager`)

| 이름 | 시작값 | 근거 |
| --- | --- | --- |
| `monitor_enable` | false | launch 인자 `monitor` 로 덮어쓴다 |
| `monitor_xs_m` | [1.0 … 2.5] 0.25 간격 | 모델 `waypoint_dists_m` 과 같게 (test_config 가 검사) |
| `monitor_band_m` | 0.10 | 테이프 점 간격 0.05 m 의 두 배 |
| `monitor_min_width_m`, `monitor_max_width_m` | 0.8, 1.6 | 트랙 폭 1.2 m |
| `monitor_min_valid` | 3 | 7 칸 중 3 칸 |
| `monitor_dev_m`, `monitor_release_m` | 0.20, 0.12 | 한쪽 여유 약 0.4 m 의 절반. 해제는 더 작게 (히스테리시스) |
| `n_monitor_bad`, `n_monitor_good` | 5, 10 | 20 Hz 기준 0.25 s, 0.5 s |
| `monitor_max_age_s` | 0.2 | 모델 15 Hz 이상이면 두세 프레임 |
| `monitor_nan_release_s` | 1.0 | |
| `monitor_speed_cap` | 0.5 m/s | 실차 시험 권장 하한 0.4 보다 조금 위. `min_speed` < cap < `max_speed` (test_config) |

## 켜는 법

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup race.launch.py profile:=safe monitor:=true      # 모델은 감시에만. lane_follow 는 고전 경로
ros2 topic echo /lane_dev                                           # 다른 터미널: 편차 (m), NaN = 판단 불가
```

상한이 걸리면 mode_manager 로그에 `CAP: lane_dev 0.31 m > 0.20 m` 가 1초에 한 번 찍힌다. `/mode` 는 바뀌지 않는다.
모델 폴더가 없으면 lane_model 만 죽고 나머지는 그대로 돈다 (12/1 확인). 감시는 NaN 으로 아무것도 하지 않는다.

## 켜기 전에: bag 으로 평가 (`scripts/lane_monitor_replay.py`)

차에서 도는 것과 같은 core(ModeManager, LocalGrid, tape_points, 모델)를 bag 순서대로 돌려 CSV 와 PNG 를 만든다.
all 프리셋 bag 에는 `/scan_int`, `/tape_points`, `/lane_bev` 가 없어서, 영상과 `/scan_filtered`, `/odom` 으로 다시 만든다.

```bash
export ROS_DOMAIN_ID=2   # bag 만 읽는다. 규칙상 함께 적는다
cd ~/2026AUTOLAB_team2
bash -c 'source install/setup.bash && PYTHONNOUSERSITE=1 python3 scripts/lane_monitor_replay.py ~/2026AUTOLAB_bags/1201_2023'
# → ~/2026AUTOLAB_bags/1201_2023/1201_2023.lane_monitor.csv, .png  (모델을 CPU 로 돌려 bag 100 초에 약 2 분)
```

- onnxruntime 이 필요하다 (`pip install onnxruntime`).
- `/odom` 부호 수정 전 bag(11/24)은 `--odom-reversed`.
- bag 에 `/lane_waypoints_model` 이 녹화돼 있으면 그것을 쓴다. 모델을 바꿔 다시 보려면 `--run-model --model-dir models/<새 모델>`.

CSV 열: `t_s`, `lane_dev_m` (NaN 가능), `capped`, `suppressed` (장애물 회피 중), `model_age_s`.

### 볼 것

1. **정상 주행 구간의 dev 분포 95% 값**이 `monitor_release_m` 보다 작아야 한다. 크면 임계값이 아니라 모델이나 HSV 를 먼저 의심한다.
2. **정상 주행에서 상한이 몇 번 걸리나.** 0 번이어야 한다.
3. **유효 비율.** 너무 낮으면 감시가 사실상 꺼진 것과 같다. 원인은 통로를 못 구한 것(테이프 한쪽만, 폭 밖)인지 모델이 invalid 인지 CSV 로 나눠 본다.

### 결과 기록 (측정 후 채운다)

| bag | 구간 | 모델 | 유효 % | dev 중앙값 (m) | dev 95% (m) | 상한 횟수 | 판정 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| | 정상 주행 | | | | | | |
| | 정상 주행 | | | | | | |
| | 노란 안내판 옆 | | | | | | |
| | 덕트 구간 | | | | | | |

정한 임계값과 이유:

- `monitor_dev_m`:
- `monitor_release_m`:
- `monitor_speed_cap`:

참고 (12/1, 도구 시험): 1201_2023 (main 스택, 덕트·파이프 구간이 많은 주행)에서 유효 4%, dev 95% 0.18 m, 상한 0 번.
통로 칸의 38% 는 그 x 에 점이 없었고 30% 는 한쪽 벽만 있었다. 장애물 회피(suppressed)가 76% 였는데,
reactive 의 `alongside_half_width` 0.65 가 1201 분석(MS_1201)에서 줄인 0.45 보다 넓기 때문으로 보인다.
테이프 차선 구간을 reactive 스택으로 달린 새 bag 으로 다시 봐야 한다.

## 실차 확인 체크리스트

[reactive.md](reactive.md) 의 "실차에서 확인할 것" 에 같은 목록이 있다.

- [ ] Jetson 에서 lane_model 이 TensorRT 실행기로 뜨는지 (로그 `실행 장치 TensorrtExecutionProvider`), `ros2 topic hz /lane_waypoints_model` 15 Hz 이상
- [ ] 차선 가운데에 세웠을 때 `/lane_dev` 0.05 m 이하
- [ ] 차를 차선 안에서 좌우로 10 cm 옮겨도 `/lane_dev` 가 거의 변하지 않음 (둘 다 같이 움직여야 정상)
- [ ] 덕트 구간에서 `/lane_dev` 가 NaN (모델 valid=false)
- [ ] 테이프 옆에 노란 안내판을 두고 HSV 가 속으면 `/lane_dev` 가 커지고 CAP 로그가 뜨는지
- [ ] `monitor:=true` 로 3바퀴: 정상 주행에서 CAP 이 걸리지 않는지
