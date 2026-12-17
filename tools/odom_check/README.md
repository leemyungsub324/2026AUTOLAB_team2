# tools/odom_check

`/odom` 이 실제와 맞는지 bag 으로 확인한다. 거리(ERPM 게인), 회전(조향 게인), 저속 스톨을 본다.
절차와 기록표는 **[docs/archive/week14_CONTROL_old.md](../../docs/archive/week14_CONTROL_old.md)**. ROS 패키지가 아니다.

| 파일 | 하는 일 |
| --- | --- |
| `report.py` | bag → 표. `distance`, `circle`, `yaw`, `stall` 네 가지 |
| `speed_steps.sh` | `/drive` 로 0.3 → 0.4 → 0.5 → 0.6 → 0.8 m/s 를 3초씩 (RB 한 번으로 자율 ON 일 때만 움직임. 끝나면 RB 를 다시 눌러 끈다) |
| `analysis.py` | 계산 (numpy 만). 테스트 `test_odom_check.py` |
| `bag_io.py` | bag 읽기. vesc_msgs 없이 `/sensors/core`, `/sensors/imu` 를 직접 읽는다 |

```bash
cd ~/2026AUTOLAB_team2 && source install/setup.bash        # zsh 면 먼저 bash 입력
python3 tools/odom_check/report.py distance bags/dist_1 --actual 5.12 5.08 5.15
python3 tools/odom_check/report.py circle   bags/circle_2 --diameter 1.42 1.95 0 1.40
python3 tools/odom_check/report.py yaw      bags/1203_1727
python3 tools/odom_check/report.py stall    bags/stall_before
```

개발 PC 에서는 `PYTHONNOUSERSITE=1` 을 앞에 붙인다 (numpy 2 충돌).

최종 ERPM 게인은 **4200** 이다 (12/15, 13T 피니언, 줄자 직진 6회). 조향 게인은 −0.934 로 두었다. 아래 12/3 결과는 그 전 게인 기준이다.

<details>
<summary>2026-12-03 결과 (조향 게인, odom 거리, 스톨)</summary>

| bag | 녹화 당시 조향 게인 | 주행 중 odom yaw ÷ 자이로 | 게인 × 비율 |
| --- | --- | --- | --- |
| 1201_2024 | −1.2135 | 0.79 | −0.96 |
| 1203_1554 | −0.791 | 1.21 | −0.96 |
| 1203_1727 | −0.934 | 1.05 | −0.98 |

- 1203_1727 의 bag 전체 누적 회전은 odom −968°, 자이로 +6° 로 크게 달랐다. 하지만 자이로의 +933° 는 모두 모터 명령이 0 인 정지 중에 생겼다. 사람이 차를 들어 옮긴 것이다 (자이로 최대 190 °/s). 주행 중만 비교하면 4 % 차이라서 odom 계산 문제가 아니다.
- 세 bag 이 모두 게인 약 −0.96 을 가리킨다. 다만 odom 속도가 9 % 길게 잰다(SLAM 1.089). 거리 게인을 고치면 odom yaw 도 9 % 줄어든다. 그러면 맞는 조향 게인은 약 −0.88 이 된다. **거리 게인을 먼저 고치고, 줄자 원돌이로 확정한다.**
- 스톨: 0.4 m/s 코너(1203_1554 71.7 s)에서 ERPM 이 ±350 흔들리고 전류가 73 A 까지 튄다. 0.8 m/s 이상은 대부분 ±200 안이다.

</details>
