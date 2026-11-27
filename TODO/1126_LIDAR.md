# 📡 11/26 라이다 담당 TODO: 시뮬레이터에서 차가 서 있는 이유

> **담당 범위 (11/27)**: LiDAR 입력(`scan_filter`) → 벽·장애물 클러스터링(`cluster_scan`, `find_obstacles`) → 회피 명령(`gap_follow`, 나중에 `wall_follow`).
> `mode_manager`(모드 판단, AEB)는 통합 담당이 맡는다 ([1126_INTEGRATION.md](1126_INTEGRATION.md)). 클러스터 결과를 `mode_manager` 가 받아 쓴다.

## 🚗 차가 움직이려면 꼭 필요한 것

| 어디서 | 할 일 | 비고 |
| --- | --- | --- |
| 시뮬레이터 | gap 함수 5개 (아래 2번) | **이게 없으면 무조건 안 움직인다.** `gap_follow` 노드가 첫 스캔에 죽는다 |
| 시뮬레이터 | `cluster_scan`, `find_obstacles` (아래 1번) | 지금은 이것도 없으면 STOP. 통합 담당이 GAP 단일 체제에서 클러스터링을 건너뛰기로 하면([1126_INTEGRATION.md](1126_INTEGRATION.md) 1번) 주행에는 필요 없어진다. 그래도 장애물 판단용으로 끝낸다 |
| 실차 | `scan_filter` 장착 보정 확인 | [safe.yaml](../src/bringup/config/safe.yaml) `scan_filter:` 의 `yaw_offset_deg`, `flip`, `range_min`, `fov_deg` 는 아직 "실측" 표시만 있다. 차 앞 물체가 각도 0, 왼쪽 물체가 + 로 나오는지 rviz 로 본다. 틀리면 GAP 이 반대로 꺾는다 |

> **상황 (11/26)**: 시연 트랙 시뮬레이터와 우리 스택이 연결됐다 ([SIM_STACK.md](../SIM_STACK.md)). 센서 데이터는 다 들어온다.
> 그런데 차가 안 움직인다. 아래 함수가 아직 비어 있어서 `mode_manager` 가 계속 STOP을 낸다.
>
> ```text
> [mode_manager_node-9] [WARN] [mode_manager]: STOP: NotImplementedError: cluster_scan: 라이다 담당 구현 필요
> [gap_follow_node-7] NotImplementedError: preprocess: 라이다 담당 구현 필요
> ```
>
> **차가 시뮬레이터에서 처음 움직이려면 1, 2번이 필요하다.** 지금은 GAP 하나로 전 구간을 달린다 (`use_wall: false`, 11/26 결정).
> 컨트롤 담당의 `speed_from_front` 도 같이 필요하다 ([1126_CONTROL.md](1126_CONTROL.md)).

| 순서 | 파일 | 함수 | 왜 필요한가 |
| --- | --- | --- | --- |
| 1 | [scan_utils.py](../src/perception/perception/core/scan_utils.py#L80) | `cluster_scan` | `mode_manager` 가 매 스캔 부른다. 비어 있으면 무조건 STOP |
| 1 | [scan_utils.py](../src/perception/perception/core/scan_utils.py#L101) | `find_obstacles` | `cluster_scan` 다음에 부른다. 장애물 판단 |
| 2 | [gap.py](../src/control/control/core/gap.py#L34) | `preprocess` | `gap_follow` 첫 단계. 비어 있으면 노드가 죽고 `STOP: no command from GAP` |
| 2 | [gap.py](../src/control/control/core/gap.py#L56) | `safety_bubble` | 〃 |
| 2 | [gap.py](../src/control/control/core/gap.py#L73) | `disparity_extend` | 〃 |
| 2 | [gap.py](../src/control/control/core/gap.py#L93) | `find_max_gap` | 〃 |
| 2 | [gap.py](../src/control/control/core/gap.py#L103) | `best_point` | 〃 |
| 3 (나중) | [wall.py](../src/control/control/core/wall.py) | `wall_distance`, `center_error`, `PID.step`, `PID.reset` | `use_wall: true` 로 바꿀 때만 쓴다. 지금 주행에는 필요 없다 |

구현 방법은 각 함수의 docstring에 있다. 배경 설명은 [week12_LIDAR.md](week12_LIDAR.md) 2~3절.

## 1. 테스트로 하나씩 확인

함수 하나를 구현할 때마다 돌린다. xfailed가 xpassed로 바뀌면 맞은 것이다. failed면 틀린 것이다.

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/perception/test/test_scan_utils.py src/mode_manager/test/test_observe.py -q   # 1번: cluster_scan, find_obstacles
python3 -m pytest src/control/test/test_gap.py -q                                                   # 2번: gap 함수들
```


## 2. 시뮬레이터에서 달려 보기

1, 2번 테스트가 통과하면 [SIM_STACK.md](../SIM_STACK.md) "한눈에 보기" 대로 터미널 두 개를 띄운다.

```bash
# 터미널 2 (우리 노드)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2 && source install/setup.$(basename $SHELL)
PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true
```

- `STOP: NotImplementedError: cluster_scan` 이 사라지면 1번 완료.
- 차가 움직이면 2번 완료. `ros2 topic echo /mode --field data` 가 `GAP` 이다.
- 막힌 곳과 해결은 [SIM_STACK.md](../SIM_STACK.md) "문제 해결" 표에 한 줄씩 적는다.

## ✅ 체크리스트

- [ ] `cluster_scan` 테스트 통과
- [ ] `find_obstacles` 테스트 통과
- [ ] gap 함수 5개 테스트 통과
- [ ] 시뮬레이터에서 `STOP: NotImplementedError` 없이 GAP 모드로 주행
- [ ] 시연 트랙 한 바퀴 완주 (rviz 화면 녹화)
- [ ] 실차: `scan_filter` 각도 0 = 정면, 왼쪽 = + 확인 (rviz)
- [ ] (나중) wall 함수 4개
