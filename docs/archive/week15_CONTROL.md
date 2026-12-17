# 🕹️ 15주차 컨트롤: VESC 속도 PID 하나만

> **종료 (2026-12-17).** 아래는 당시 할 일 그대로다. 속도 PID 는 12/15 에 총괄이 확정했다: Kp 0.0036, Ki 0.004, Kd 0.0001 (`638a67d`). 설정 파일은 `docs/vesc_tool/` 이 아니라 [src/control/vesc/](../../src/control/vesc/) 에 있다. 확정된 값: [final_2026-12-17.md](../final_2026-12-17.md).

> 12/17 시연 전까지 컨트롤 담당에게 부탁하는 일은 **이것 하나**다. 다른 항목은 총괄이 맡는다.
> 예전 할 일(구동계, R/L/λ 측정, odom, 조향 게인 등)은 [docs/archive/week15_CONTROL_SW_old.md](week15_CONTROL_SW_old.md) 에 그대로 있다. 읽기만 해도 된다.
>
> - 마감: **12/14 (일)** 까지 결과를 이슈에 한 줄이라도 남긴다. 끝까지 못 해도 "어디까지 했다" 를 남기면 된다.
> - 담당: VESC Tool 설정 (노트북). 레포 코드는 바꾸지 않는다.

## 무엇을, 왜

- 모터 **속도 PID** 는 레포에 없다. **VESC 안에** 저장돼 있고 **VESC Tool → Motor Settings → PID Controllers** 에서만 바뀐다.
  `vesc.yaml` 의 `speed_min`·`speed_max` 는 명령을 자르는 범위일 뿐 PID 가 아니다.
- 지금 PID 값은 아무도 모른다. 저속 코너·재출발에서 "드드득" 하거나 속도가 출렁이는 것이 PID 와 관련 있을 수 있다.
- 목표: **지금 값을 백업해 기록하고, 한 번에 하나씩 30 % 바꿔 보며 나아지는지 bag 으로 확인한다.** 나빠지면 백업으로 되돌린다.

## 순서

| 순서 | 할 것 | 끝 |
| --- | --- | --- |
| 1 | 바퀴를 띄우고 VESC Tool 연결. **지금 설정 XML 두 개(Motor, App)를 백업**해서 `docs/vesc_tool/before_*.xml` 로 저장. PID 탭의 Kp·Ki·Kd·Min ERPM·Ramp 값을 아래 표에 적는다 | ☐ |
| 2 | 바닥에서 **기준 bag** `pid_before` 를 녹화한다 (아래 명령) | ☐ |
| 3 | 증상표에서 하나만 골라 **30 %** 바꾸고 Write → 같은 시험으로 `pid_<바꾼 것>` 녹화 | ☐ |
| 4 | 나아졌으면 남기고, 아니면 백업 XML 로 되돌린다. 3~4 를 많아야 3번 | ☐ |
| 5 | 마지막 XML 을 `docs/vesc_tool/after_*.xml` 로 커밋하고, 기록표를 이슈에 붙인다 | ☐ |

Kd 는 0 그대로 둔다. **Write 를 누르기 전에 모르겠으면 멈추고 총괄에게 묻는다.** 펌웨어 업데이트 안내는 누르지 않는다.

## 시험 명령

터미널마다 먼저:

```bash
cd ~/2026AUTOLAB_team2          # 레포 폴더로 이동
source install/setup.bash       # 우리 패키지를 쓸 수 있게 한다
export ROS_DOMAIN_ID=2          # 2조 도메인
```

터미널 1 (드라이버):

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup drivers.launch.py camera_serial:=25320907    # 끌 때 Ctrl-C
```

터미널 2 (녹화), 터미널 3 (속도 계단). 조이스틱 **RB 한 번** 눌러야 차가 움직이고, 끝나면 **RB 한 번 더**:

```bash
./scripts/record_bag.sh noimage pid_before      # 터미널 2. 끝나면 Ctrl-C. 이름은 바꿀 때마다 pid_kp07 처럼
```
```bash
./tools/odom_check/speed_steps.sh 0.436         # 터미널 3. 왼쪽 25° 로 0.3 → 0.8 m/s 계단, 3초씩
```

결과 보기:

```bash
python3 tools/odom_check/report.py stall bags/pid_before     # 속도별 흔들림·전류
python3 scripts/speed_report.py bags/pid_before              # 명령 대비 지연·추종 비율
```

## 증상표 (하나만 고른다)

| 증상 | 어디서 보나 | 바꿀 것 |
| --- | --- | --- |
| 일정 속도인데 흔들림 ±300 ERPM 넘고 드르륵 | `report.py stall` 흔들림 | **Kp × 0.7**. 그래도 남으면 Ki × 0.7 |
| 명령을 올렸는데 늦게 따라온다 (0.3 s 넘음) | `speed_report.py` 지연 | Kp × 1.3 |
| 코너에서 속도가 명령보다 계속 낮다 (odom÷명령 0.95 미만) | stall 표 odom÷명령 | Ki × 1.3 |
| 속도가 출렁인다 | `speed_report.py` 표 | Ki × 0.7 |

## 기록표 (이슈에 그대로 붙인다)

| 날짜 | 바꾼 것 (전 → 후) | bag | 흔들림 ±ERPM | 지연 s | odom÷명령 | 느낌 (소리 등) |
| --- | --- | --- | --- | --- | --- | --- |
| | 기준 (Kp ___ Ki ___ Kd 0 Min ERPM ___ Ramp ___) | pid_before | | | | |
| | | | | | | |
| | | | | | | |

<details>
<summary>왜 ROS 에서 PID 를 짜지 않나, 명령이 VESC 까지 가는 길</summary>

```
/drive (m/s) → ackermann_to_vesc (× speed_to_erpm_gain 4200, 13T) → ERPM 명령
  → vesc_driver: speed_min/max 로 자르기만 한다 → VESC 펌웨어 [속도 PID] → 모터 전류
```

- 우리 노드는 30~50 Hz 로 돌고 VESC 안 속도 루프는 훨씬 빠르다. 저속 ERPM 은 센서리스라 흔들려서 ROS 쪽 PID 입력으로도 나쁘다.
- 레포의 `wall_follow`·`gap_follow` `kp`·`ki`·`kd` 는 **조향** PID 이고 지금 어느 프로필에서도 쓰지 않는다. 바꿔도 주행은 그대로다.
- VESC Tool 연결·백업·되돌리기 화면 위치는 [docs/archive/week14_CONTROL_old.md](week14_CONTROL_old.md) 4-2절, PID 설명은 5절.

</details>
