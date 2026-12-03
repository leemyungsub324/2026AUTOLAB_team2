# tools/slam_test

녹화한 트랙 bag 으로 **slam_toolbox 지도가 만들어지는지, 그 지도로 측위가 되는지** 차 없이 시험하는 도구다.
ROS 패키지가 아니다. slam_toolbox 는 apt 로 깔린 것(`ros-humble-slam-toolbox` 2.6)을 쓴다.

스크립트는 `ROS_LOCALHOST_ONLY=1` 로 이 컴퓨터 안에서만 돈다. 같은 네트워크의 차(도메인 2)와 섞이지 않는다.

<details>
<summary>왜 bag 을 다시 만드나</summary>

- 녹화 bag 에는 `/tf` 가 없다.
- `/odom` 의 회전은 서보 명령으로 계산한 값이라 크게 틀어진다.

그래서 `make_slam_bag.py` 가 odom → base_link 를 **odom 속도 + VESC IMU 자이로**로 다시 적분해 `/tf` 로 넣는다.
`/tf_static` 은 재생할 때 transient_local 로 내보내야 TF 리스너가 받는다 (`qos_overrides.yaml`).

</details>

## 쓰는 법

```bash
cd ~/2026AUTOLAB_team2
export ROS_DOMAIN_ID=2
B=~/2026AUTOLAB_bags
# 1) SLAM 용 bag 만들기 (→ $B/slam/1203_1554_slam). --start/--end 초로 자를 수 있다
PYTHONNOUSERSITE=1 bash -c "source /opt/ros/humble/setup.bash && python3 tools/slam_test/make_slam_bag.py $B/1203_1554"
# 2) 매핑 (2배속). 지도 그림·궤적은 …_slam.npz, 지도(pose graph)는 …_slam_map.posegraph
./tools/slam_test/run_slam.sh $B/slam/1203_1554_slam 2.0
PYTHONNOUSERSITE=1 python3 tools/slam_test/plot_result.py $B/slam/1203_1554_slam.npz
# 3) 측위: 지도에 다른 구간을 대 본다. 시작 위치 "x, y, yaw" 는 지도 좌표로 대략
./tools/slam_test/run_loc.sh $B/slam/1554_lap2 $B/slam/1554_lap1_map "-0.92, -0.15, -0.26" 2.0
PYTHONNOUSERSITE=1 python3 tools/slam_test/compare_loc.py $B/slam/1554_lap2_loc.npz $B/slam/1203_1554_slam.npz
```

<details>
<summary>2026-12-03 결과 (개발 PC): 지도·측위 오차와 한계</summary>

| 시험 | 결과 |
| --- | --- |
| 1201_2024 (1 바퀴) 매핑 | 덕트 구간은 벽이 또렷하다. 벽 없는 쪽에서 궤적이 미끄러진다 (dead reckoning 과 최대 2.9 m) |
| 1203_1554 (2 바퀴 넘게) 매핑 | 덕트 루프와 안쪽 섬이 지도로 나온다. 두 바퀴 궤적이 겹친다. 한 바퀴 약 26 m (후진 구간 제외). 같은 시각 비교에서 odom 거리가 SLAM 의 1.09 배 (20 s 구간별 1.01~1.25) |
| 1바퀴째로 만든 지도에 2바퀴째 측위 | 기준 궤적과 위치 오차 중앙값 0.07 m, p95 0.81 m (앞뒤 0.78, 옆 0.41), 방향 p95 5.7° |
| 같은 측위의 벽 검사 | 측위한 차 중심의 98.6 % 가 지도의 통로 안. 덕트에서 벽까지 중앙값 0.35 m |

한계

- 기준 궤적도 SLAM 결과라 정답이 아니다. 두 지도 좌표계 차이(0.3~0.4 m)가 오차에 섞여 있다.
- 녹화 속도가 평균 0.4 m/s 였다. 2.5 m/s 이상에서는 스캔 사이 이동이 6 배라 스캔 매칭이 더 어렵다.
- 같은 날 같은 bag 을 나눈 시험이다. 다른 날(파이프가 밀린 뒤) 지도를 다시 써도 되는지는 아직 모른다.
- Orin CPU 에서 실시간으로 도는지 아직 안 쟀다. 개발 PC 는 2 배속으로 따라왔다.
- 1201_2258 bag 은 파일이 깨져서 열리지 않는다.

</details>
