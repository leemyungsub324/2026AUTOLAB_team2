# 📡 14주차 라이다 담당 TODO: 시뮬 결과 정리 → 실차 검증 → 개선 후보 1~2개

> 기간 12/7~12/13. 12/17 최종 시연(3바퀴 × 2회) 전 마지막 개발 주간이다. **새 기능보다 실차 검증이 먼저다.**
> 완료 기준은 모든 파트가 같다: **시뮬 `sim_watch --laps 3` 통과 + 실차 bag 1개 이상으로 확인.**
>
> 담당 파일: `local_planner/core/wall.py`, `local_planner/core/gap.py`, `perception/core/scan_utils.py`(클러스터링), `config/safe.yaml` 의 `wall_planner`·`gap_planner`·`wall_follow`·`gap_follow`.
> `mode_manager`(AEB, 모드 전환)는 총괄 담당이다. 바꾸고 싶으면 이유와 bag을 들고 총괄에게 말한다.

| 날짜 | 할 것 |
| --- | --- |
| 12/7~8 | 1절 읽기, 2절 시뮬 도구로 직접 돌려 보기, 3절 실차 bag 녹화 |
| 12/9 (중간) | 3절 bag 검증 결과 공유. 6절 실차 파라미터 1차 확정 |
| 12/9~11 | 4절 조사(최대 2일), 5절 장애물 시나리오 |
| 12/12~13 | 개선 후보를 시뮬 → 실차 순서로 적용. 안 좋아지면 버린다. 리허설 |

---

## 1. 지금까지 한 것 (12/2, 시뮬 1~5단계)

시연 트랙을 복원한 시뮬(`autolab_track`)에서 AUTO 로 한 바퀴도 못 돌던 것을 **3바퀴 연속, 랩 40~42 s, 멈춤 0회**로 만들었다.
단계마다 "어디서 서는가 → 왜 → 고침 → 다시 잰다"를 반복했다. 각 단계는 `git log` 의 "시뮬 N단계" 커밋에 이유까지 적혀 있다.

| 단계 | 문제 (시뮬에서 본 것) | 원인 | 고친 것 | 결과 |
| --- | --- | --- | --- | --- |
| 1 | 오른쪽 통로 꺾임에서 매번 섬 | `sim.yaml` 이 Levine 복도·270° 라이다 값이고 wall 속도가 2.0 m/s | `sim.yaml` 을 실차 `safe.yaml` 과 같게. 감시 도구 `sim_watch.py`, 정리 도구 `stop_stack.sh` | 기준선: 랩 0, 멈춤 14회 (전부 같은 자리) |
| 2 | AEB 로 선 뒤 영원히 안 풀림 | 앞 0.58 m 에서 서는데 해제 조건이 0.6 m | **RECOVER**: AEB 가 1.5 s 안 풀리면 0.3 m 후진하며 머리를 빈 쪽으로 (실차는 꺼 둠) | 멈춤 14 → 2회 |
| 3 | 꺾임 앞에서 조향 3° 뿐 | wall 목표점이 항상 정면 0.77 m. 그때 벽 각도 α 는 이미 꺾임을 보고 있었다 (왼쪽 +26°, 오른쪽 −13°) | `wall.corridor_heading`: 통로 방향 ψ = (α_왼 − α_오)/2 로 목표점을 돌린다 (`heading_gain`) | 꺾임을 서지 않고 통과 |
| 4 | 덕트 입구에서 `no command from LANE` | 차선을 잃으면 lane_follow 가 1 s 뒤 명령을 끊는데, 덕트가 아직 옆에 안 보여 LANE 에 남음 | FSM: 차선을 잃고 앞 좌우에 덕트가 보이면 LANE → WALL | **첫 3바퀴 완주**, 53.5 s |
| 5 | 박스 옆·코너 안쪽에서 매 바퀴 AEB | AEB TTC 가 정면 ±30° 모든 점을 직진 경로로 봤다. gap 의 박스 여유가 AEB 경로 폭과 같았다. 코너 판단이 너무 일찍 최대 조향 | `aeb.path_ttc`(지금 조향의 원호 위 점만), `gap half_width` 0.2 → 0.3, `corner_front_dist` 2.0 → 1.5 | 랩 53.5 → **40~42 s**, RECOVER 21 → 3회 |

**라이다 담당이 알아야 할 바뀐 값** (`config/safe.yaml`, 실차에도 그대로 들어간다)

| 값 | 전 | 지금 | 이유 |
| --- | --- | --- | --- |
| `wall_planner.heading_gain` | 없음 | 1.0 | 꺾임 앞에서 미리 꺾는다. 0 이면 예전 방식 |
| `wall_planner.max_heading_deg` | 없음 | 45 | 드롭아웃으로 α 가 튈 때 상한 |
| `wall_planner.corner_front_dist` | 2.0 | 1.5 | 통로 방향이 먼저 꺾으므로 코너 최대 조향은 늦게 |
| `gap_planner.half_width` | 0.2 | 0.3 | AEB 경로 반폭(`mode_manager.ttc_half_width` 0.2)보다 넓어야 박스 옆에서 AEB 가 안 걸린다 (`test_config.py` 가 검사) |

**남은 것**: 차선 아래 → 오른쪽 직각 코너에서 한 바퀴에 한 번 AEB (카메라 waypoint 문제, 카메라 담당 week14 2절).
**시뮬이 못 보는 것**: 실차 TEA 는 검은 덕트에서 빔이 많이 빠진다(11월 bag 에서 최대 67%). 시뮬 라이다는 드롭아웃이 없다. 3절이 그래서 먼저다.

### 1-1. 직접 정리할 것 (발표·개인 기여도용)

12/17 발표와 개인 기여도 폼에 쓸 수 있게, **본인이 구현한 함수**를 한 장으로 정리한다. 위 표는 총괄이 한 통합 작업이다. 섞지 않는다.

- `gap.py` 5개 함수, `cluster_scan`, `find_obstacles`, `wall_distance`, `center_error`: 무엇을 하는지 한 줄, 테스트 결과, 시뮬 그림 1장
- "Lab 3/4 수업 코드와 다른 점" 표 (예: 드롭아웃 대비 중앙값 창, disparity extension)

---

## 2. 시뮬 도구로 직접 돌려 보기 (12/7~8)

설치와 실행은 [SIM_STACK.md](../../SIM_STACK.md). 라이다 담당이 주로 쓸 것은 두 가지다.

**① ROS 없는 하네스: 한 번에 3초.** 파라미터를 바꿀 때마다 이것부터 돌린다. 덕트 구간(라이다 구간) 끝까지 달리고 멈춘 곳을 찍는다.

```bash
cd ~/2026AUTOLAB_team2
python3 tools/sim_check/run.py --plot /tmp/auto.png          # AUTO (WALL/GAP 전환)
python3 tools/sim_check/run.py --mode WALL --plot /tmp/wall.png
python3 tools/sim_check/run.py --mode GAP  --plot /tmp/gap.png
```

결과 줄의 `duct_done` 이면 덕트 구간 통과, 그 위의 `→ STOP aeb` 줄이 AEB 로 선 곳이다. 지금 기준: **AUTO 22.7 s, AEB 0회**.

**② ROS 전체 스택 + 주행 감시.** 카메라 구간까지 포함한 한 바퀴. 하네스에서 좋아진 것만 여기서 확인한다.

```bash
cd ~/2026AUTOLAB_team2
source install/setup.bash
python3 scripts/sim_watch.py --laps 3
```

**파라미터 바꾸는 법**: `src/bringup/config/safe.yaml` 을 고친다 (`--symlink-install` 이라 빌드 없이 터미널 2만 다시 띄우면 된다. 하네스는 바로 읽는다).
값 하나를 바꿀 때마다 아래 표에 한 줄씩 쌓는다. **좋아진 것만 남기고 나머지는 되돌린다.**

| 날짜 | 바꾼 값 | 하네스 AUTO (s, AEB 횟수) | sim_watch 3바퀴 (랩, 멈춤, RECOVER%) | 남김/버림 |
| --- | --- | --- | --- | --- |
| 12/2 | 기준 | 22.7 s, 0 | 41.7/40.9/40.0, 0, 3% | 기준 |
| | | | | |

---

## 3. 실차 bag 으로 검증 (가장 먼저, 12/9 까지)

시뮬에서 맞춘 값이 실차 TEA 에서도 맞는지 본다. **차는 수동(RB+스틱)으로 몰고, 우리 스택은 bag 을 다시 재생해 노트북에서 돌린다.** 차가 우리 판단대로 움직이지 않으니 안전하다.

### 3-1. 녹화 (차에서, 하드웨어·컨트롤 담당과 같이)

덕트 구간 전체를 천천히(0.5~0.8 m/s) 한 바퀴, 박스를 놓고 한 바퀴. 통로 가운데 / 한쪽에 붙어서 / 비스듬히 를 섞는다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh lidar duct_1          # /scan /scan_filtered /odom ... 를 bags/duct_1 에. Ctrl-C 로 끝
```

### 3-2. 스캔 품질부터 본다 (노트북)

```bash
cd ~/2026AUTOLAB_team2
source install/setup.bash
python3 scripts/scan_report.py bags/duct_1 --topic /scan_filtered   # 구간별 유효 비율. 옆(±90°) 이 낮으면 덕트에서 빔이 빠지는 것
```

### 3-3. 우리 스택에 bag 을 넣어 본다

터미널 두 개. **센서 토픽만 재생한다** (기록된 `/drive` 를 다시 내면 안 된다).

```bash
# 터미널 A: 우리 노드 (WALL 만)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 launch bringup stack.launch.py profile:=safe force_mode:=WALL
```

```bash
# 터미널 B: bag 재생 (스캔과 odom 만)
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 bag play bags/duct_1 --topics /scan /odom
```

볼 것 (터미널 C 에서 `ros2 topic echo`, 또는 rviz)

| 볼 것 | 어떻게 | 기준 |
| --- | --- | --- |
| 직선 통로에서 wall 목표점이 출렁이지 않는가 | `ros2 topic echo /path_wall --field y` | 직선에서 ±0.1 m 안. 튀면 `heading_gain` 을 0.5 로 낮춰 비교 |
| 꺾임 앞에서 목표점 y 가 미리 커지는가 | 같은 토픽, 꺾임 1 m 전 구간 | 꺾이는 쪽 부호로 커진다 |
| 코너 벽·덕트에 AEB 오작동이 없는가 | 터미널 A 의 `STOP: aeb` 로그 | 사람이 안전하게 몬 구간에서는 0회 |
| 코너를 장애물로 오인하지 않는가 | `force_mode:=AUTO` 로 다시 재생, `/mode` 가 박스 없는 코너에서 GAP 으로 안 바뀌는가 | 0회 |
| 박스 앞에서 GAP 으로 바뀌는가 | 박스 bag 에서 `/mode` | 박스 2 m 앞에서 GAP |

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic echo /path_wall --field y      # wall 목표점의 옆 거리 (왼쪽 +)
ros2 topic echo /mode --field data
```

### 3-4. 문제 장면은 테스트 샘플로 남긴다

AEB 오작동이나 목표점이 튀는 장면을 찾으면 그 프레임을 뽑아 pytest 로 고정한다 (규칙 6).
시뮬에서 찾은 장면은 이미 `data/samples/sim_autolab/` 에 있다 (`test_wall.py`, `test_recover.py` 참고).

```bash
cd ~/2026AUTOLAB_team2
source install/setup.bash
python3 scripts/extract_samples.py bags/duct_1 --every 20 --max 30   # data/samples/duct_1/scan_0000.npy ...
```

---

## 4. 더 나은 알고리즘 조사 (최대 2일, 적용 후보 1~2개)

**범위를 정해 둔다.** 남은 기간에 새 플래너를 통째로 바꾸는 것은 위험하다. "지금 함수 하나를 바꾸면 시뮬·실차 숫자가 좋아지는가"만 본다.
아래는 검색을 시작할 키워드와 대표 문헌이다. **제목과 내용은 직접 찾아 확인한다** (arXiv, Google Scholar, IEEE Xplore).

| 우리 함수 | 지금 문제 또는 약점 | 찾아볼 것 (키워드 / 대표 문헌) | 적용 아이디어 예 |
| --- | --- | --- | --- |
| `cluster_scan` (클러스터링) | 고정 `break_dist` 라 먼 곳에서 벽이 끊기고 가까운 곳에서 박스가 벽에 붙는다 | "adaptive breakpoint detector" (Borges & Aldon, 2004), "range image segmentation laser scanner" (Dietmayer et al., 2001) | 거리 r 에 비례하는 break 거리. 이미 `break_ratio` 가 있으니 값만 조정할 수도 있다 |
| `find_obstacles` (벽/박스 구분) | 길이만 본다. 코너에서 덕트가 짧게 잘리면 박스로 오인할 수 있다 | "line extraction 2D laser split and merge" (Nguyen et al., IROS 2005 비교 논문) | 클러스터를 직선으로 맞춘 잔차·길이로 벽 판정 |
| `wall_distance` / `corridor_heading` | 빔 2개(a, b)만 써서 드롭아웃에 약하다 | "wall following lidar line fitting", "RANSAC line fitting 2D lidar" | 옆 구간 점들에 직선을 맞춰 거리·각도를 구한다 (빔 수십 개 사용) |
| `plan_gap` | 박스 옆을 최소 여유로 지나간다. 목표점이 틈 경계에 붙는다 | "follow the gap method" (Sezer & Gokasan, 2012), "disparity extender F1TENTH" | 틈 중앙 쪽으로 가중, 장애물까지의 거리로 목표점 이동 |
| 전체 | 속도가 항상 1.0 m/s 이하로 보수적 | F1TENTH 관련 (O'Kelly et al., 2020), 자율 레이싱 서베이 (Betz et al., 2022) | 곡률 기반 속도 프로파일 (컨트롤 담당과 같이) |

조사 결과는 아래 표로 남긴다. **"시뮬 결과" 칸이 비어 있으면 적용하지 않는다.**

| 문헌 | 핵심 아이디어 (한 줄) | 바꿀 함수 | 시뮬 결과 (하네스/sim_watch) | 실차 bag 결과 | 결정 |
| --- | --- | --- | --- | --- | --- |
| | | | | | |

적용할 때 지킬 것
- core 함수만 고친다 (규칙 1). 노드와 토픽은 그대로.
- 새 숫자는 `safe.yaml` 파라미터로 (규칙 3). 예전 동작으로 돌아가는 값(예: `heading_gain: 0`)을 남긴다.
- 테스트를 먼저 쓴다: 지금 실패하는 장면(시뮬 또는 bag 샘플) → 고친 뒤 통과.

---

## 5. 장애물 시나리오 늘리기 (12/9~11)

지금 시뮬 트랙에는 박스가 2개, 위쪽 덕트에만 있다. 실제 시연 배치는 모른다. 3가지 이상 만들어 돌린다.
박스는 `~/f1sim_ms/f1tenth_gym_ros/maps/autolab_track.track.yaml` 의 `obstacles:` 에 있다 (형식은 파일 안의 예를 따른다).

| 시나리오 | 배치 | 하네스 AUTO | sim_watch 3바퀴 |
| --- | --- | --- | --- |
| A (지금) | 위쪽 덕트, 바깥 벽 쪽 1개 + 가운데 1개 | 22.7 s, AEB 0 | 41 s 안팎, 멈춤 0 |
| B | 오른쪽 통로 꺾임 바로 뒤 1개 | | |
| C | 왼쪽 통로에 좌우 번갈아 2개 | | |
| D | 통로 가운데 연달아 2개 (0.8 m 간격) | | |

```bash
cd ~/f1sim_ms
python3 tools/autolab_track/build_track.py      # track.yaml 을 고친 뒤 맵을 다시 만든다
cd ~/2026AUTOLAB_team2
python3 tools/sim_check/run.py --plot /tmp/scenario_b.png
```

끝나면 원래 맵으로 돌린다: `cd ~/f1sim_ms && git checkout f1tenth_gym_ros/maps tools/autolab_track`.
배치마다 `track.yaml` 을 `~/sim/scenarios/B.track.yaml` 처럼 따로 복사해 두면 다시 쓰기 쉽다.

---

## 6. 실차 파라미터 확인 (리허설 전)

시뮬에서 정한 값을 실차 첫 주행에서 하나씩 본다. 바꾸면 2절 표와 같은 형식으로 남긴다.

| 값 | 지금 | 실차에서 볼 것 |
| --- | --- | --- |
| `wall_planner.heading_gain` | 1.0 | 직선에서 출렁이면 0.5 |
| `wall_planner.corner_front_dist` | 1.5 | 코너에서 늦게 꺾어 바깥에 붙으면 1.8 |
| `wall_planner.half_width`, `max_wall_dist` | 0.6, 1.5 | 시연 트랙 통로 폭 실측 후 (폭의 절반, 폭보다 조금 크게) |
| `gap_planner.half_width` | 0.3 | 박스 옆에서 AEB 가 걸리면 0.35. `ttc_half_width`(0.2)보다 커야 한다 |
| `wall_follow.speeds`, `gap_follow.max_speed` | 1.0 상한 | **3바퀴 완주 뒤에** 올린다 (컨트롤 담당과 같이) |

---

## ✅ 체크리스트

- [ ] 1절 읽음. 1-1 본인 구현 정리 1장
- [ ] 하네스 3종(AUTO/WALL/GAP) 직접 돌려 그림 저장, 2절 표 기준 줄 확인
- [ ] 실차 덕트 bag `duct_1`(박스 없음), `duct_2`(박스) 녹화, 공유 드라이브에 올림
- [ ] `scan_report.py` 로 옆 구간 유효 비율 ____ %
- [ ] bag 재생으로 3-3 표 5줄 확인. AEB 오작동 ____ 회, 코너 오인 ____ 회
- [ ] 문제 장면 샘플 + pytest 1개 이상
- [ ] 조사 표 2줄 이상, 그중 시뮬에서 좋아진 후보 ____ 개
- [ ] 장애물 시나리오 B~D 하네스 통과
- [ ] `sim_watch --laps 3` 통과 (모든 변경 뒤 마지막에 한 번 더)
- [ ] 바꾼 값과 이유를 커밋 메시지에 남김
