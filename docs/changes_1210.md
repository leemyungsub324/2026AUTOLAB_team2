# 12/10 총괄 변경 정리 (4c7308d ~ f6ad3a7, main 에 합침)

> 12/10 시점의 기록이다. 아래 값 중 일부는 그 뒤 다시 바뀌었다 (예: ERPM 게인 4431 → 4200). 확정된 값은 [final_2026-12-17.md](final_2026-12-17.md).

12/10 하루 동안 총괄(MS)이 바꾼 것을 담당별로 모았다. **각 담당은 자기 파트를 읽고, 필요 없다고 판단되면 되돌린다.**
되돌릴 때는 이유(bag 이름과 숫자) 한 줄을 이슈에 남긴다. 총괄 허락은 필요 없다.

- 근거 분석: 1210_1513~1926 bag. 자세한 숫자는 각 커밋 메시지와 [이슈 #10](https://github.com/leemyungsub324/2026AUTOLAB_team2/issues/10).
- main 은 12/3(4fc24d1) 뒤 처음 갱신이다. 12/7~12/9 의 DWA·코스 기억 작업도 이번에 같이 들어갔다 (f6ad3a7).
- 그 뒤 할 일: 라이다·카메라는 [week15_PLANNING.md](archive/week15_PLANNING.md), 컨트롤은 [week15_CONTROL.md](archive/week15_CONTROL.md).

## 한눈에

| 커밋 | 무엇 | 확인할 담당 | 되돌려도 되나 |
| --- | --- | --- | --- |
| `4c7308d` | fast 덕트 속도: 상한 4.0, ttc_cap 1.0, DWA 좁은 틈·2단 곡률 완화, `w_smooth` 1.5 | 라이다 | 불안정하면 값 단위로 |
| `cd1f021` | 피니언 13T: ERPM 게인 4431, LB 수동 상한 5.2 | (하드웨어) | **되돌리지 않는다** (실제 기어) |
| `433228c`·`a5c5065` | HSV V 하한 80 → 50 (카메라 담당 커밋을 합침) | 카메라 | 카메라 판단 |
| `29d478e` | 12/10 저녁 분석 반영: ttc_cap 0.8, 가속 3.5, 모드 판정 3장, lookahead 1.0, 갇힘 후진, DWA 큐, 한 선 법선 오프셋 | 라이다·카메라 | 항목 단위로 |
| `d55f056`·`b149e98` | LANE 속도 1.5 → 2.0 (`lane_follow.speed`, `lane_max_speed`) | 카메라 | 코너에서 불안하면 1.5 |
| `027a420` | 코스 기억 `course_goal`: 코너에서 기다리는 동안 goal 이 반대쪽으로 뒤집히던 버그 | 라이다 | 버그 수정이라 남기기를 권함 |
| `5270468` | Jetson 차선 모델 실행 환경 (setup.sh, check_car.sh) | 카메라 | 남기기를 권함 |
| `607df14` | safe·super_fast 속도 배율 + **HSV 한 번 더 튜닝** (V 50 → 30, H 상한 35 → 40, min_pixels 200 → 120) | 카메라 | **HSV 는 필요 없으면 날린다** |
| `748caa0` | 코스 방향이면 바깥 선만 따라가기 (`follow_side`) | 카메라 | 76b6f88 과 같이 판단 |
| `76b6f88` | 두 선이 서로 맞으면 가운데 (바깥 선만 쓰면 직선 진동이 커서) | 카메라 | 직선 진동이 남으면 개선 대상 |

<details>
<summary>라이다: 4c7308d·29d478e·027a420 자세히</summary>

**4c7308d fast 덕트 속도** (`src/bringup/config/fast.yaml`, `core/dwa.py plan_speed`)

| 값 | 전 → 후 | 이유 (1210_1513 덕트) |
| --- | --- | --- |
| wall `max_speed`, dwa `follow_max_speed`, mode_manager `max_speed` | 2.5 → 4.0 | 상한이 속도를 막은 스캔 0 % |
| dwa `max_range` | 3.0 → 4.5 | 4 m/s 설 거리 |
| mode_manager `ttc_cap_s` | 1.2 → 1.0 (뒤에 29d478e 에서 0.8) | 혼자 45 % 를 막았다 |
| dwa `clear_slow`/`clear_fast` | 0.05/0.3 → 0.03/0.15 | 좁은 틈이 34 % 를 막았다 |
| dwa `w_smooth` | 0.8 → 1.5 | 조향이 스캔마다 ±5° 흔들렸다 |
| `plan_speed` 2단 곡률 | 2단 21° 면 바로 1.59 m/s → 1단 길이 안에 줄일 수 있는 속도까지 | 10 % 를 막았다 |

**29d478e 라이다 쪽** — `ttc_cap_s` 0.8, `max_accel` 3.5, `max_lat_accel` 3.3, 모드 판정 `n_*` 3장 (/scan 실제 20 Hz),
WALL → GAP 은 `obstacle_min_x` 0.8 m 보다 앞의 장애물만 (덕트 입구 가짜 GAP), 제어기 0 + 정면 막힘이면 후진 복구 (`recover_enable: true`),
dwa_planner 스캔 큐 1 + LANE 에서 `lane_every_n` 2.

**027a420 course_goal** — 거리만 꼭짓점을 넘고 덜 꺾은 동안(snap_hold) goal 이 꺾임만큼 반대쪽으로 돌던 버그. 기다리는 상태가 아니면 결과가 같다.

</details>

<details>
<summary>카메라: HSV, LANE 속도, 바깥 선·두 선 판정 자세히</summary>

**HSV** (`safe.yaml lane_detector`)

| 커밋 | 값 | 근거 |
| --- | --- | --- |
| 433228c (카메라 담당) | V 하한 80 → 50 | 1721·1724 영상, 차선 검출 1724 67 → 72 %, 1721 5 → 26 %, 오검출 0 |
| 607df14 (총괄) | V 30, H 상한 40, min_pixels 120 | 일몰 뒤 어두운 매트 검출 5.8 → 87.9 %, 오검출 0.4 % 그대로. **테이프 없는 어두운 매트 화면은 확인 안 함** |

607df14 의 HSV 가 오검출을 만들거나 필요 없으면 433228c 값 (`hsv_low: [20, 80, 50]`, `hsv_high: [35, 255, 255]`, `min_pixels: 200`) 으로 돌린다.
참고: `min_pixels` 를 낮추면 작은 조각도 "선" 이 되기 쉽다.

**LANE 속도** (`fast.yaml`) — `lane_follow.speed` 와 `mode_manager.lane_max_speed` 를 **같이** 1.5 → 2.0. 하나만 바꾸면 안 바뀐다 (1920 은 실제 1.5).
CW 에서 카메라 구간 랩당 −1.3 s 였지만 옆가속 p95 4.3 m/s², 조향 p95 21° 로 한계 근처다.

**29d478e 카메라 쪽** — `lookahead_m` 1.4 → 1.0, `lost_hold_s` 3.0, 한 선만 보이면 법선 방향으로 lane_width/2 옮긴다 (코너 조향 10.6° → 15.3°).

**748caa0 + 76b6f88 차선 선택** (`core/lane.py`, `course_*.yaml`, `stack.launch.py`)
- `course:=cw|ccw` 면 lane_detector 도 코스 파일을 읽어 바깥 선(CW 왼쪽, CCW 오른쪽)을 따른다. 카메라 구간 코너가 모두 바퀴 방향으로 꺾기 때문이다.
- 단, 두 선이 차의 좌우에 하나씩 있고 간격이 `lane_width_m ± pair_width_tol_m(0.25)` 이면 가운데를 쓴다 (`_pair_consistent`).
- 이유: 두 선 맞춤이 코너에서 틀렸다 (CCW 덕트 입구 AEB, CW 코너 조향 −3 ↔ −21° 흔들림). 바깥 선만 쓰면 직선에서 진동이 컸다.
- 실차 확인은 아직 짧다. **`course:=none` 이면 예전과 똑같다** (`follow_side: center`).

</details>

<details>
<summary>main 에 안 들어간 것 (브랜치에만 있다)</summary>

| 브랜치 | 내용 | 상태 |
| --- | --- | --- |
| `MS_1210_LANE` (1998b0c) | `flip_hold`: 꺾는 중 반대쪽으로 튄 LANE 조향을 3프레임 거른다 | 실차 미검증. 필요하면 카메라 담당이 가져간다 |
| `MS_1210_LANE` 의 5ad5c44 | 테이프를 점열로 맞추는 방식 | 실차에서 안 돼 되돌림 |

</details>

<details>
<summary>되돌리는 법</summary>

통째로 되돌릴 때 (자기 브랜치에서):

```bash
git checkout main && git pull            # 최신 main
git checkout -b <이름>_revert            # 작업 브랜치
git revert <커밋>                        # 예: git revert 76b6f88. 새 커밋으로 되돌린다
python3 -m pytest                        # failed 0 확인
```

값 하나만 되돌릴 때는 위 표의 "전" 값으로 yaml 을 고친다. 고친 뒤 `python3 -m pytest` 로 `test_config` 가 통과하는지 본다.

</details>
