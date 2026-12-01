# ⚙️ 12주차 모터·컨트롤 담당 TODO

> **목표**: "명령한 속도와 조향대로 정확히 움직이는 차"를 만든다. 그리고 그 근거(모터 상수 → 속도·가속 한계)를 Proposal에 낸다.
> **최종 기준 (12/17)**: 1 m/s 명령에 실제 속도 오차 **10% 이내**, 직진 5 m에서 좌우 편차 **10 cm 이내**

| 단계 | 어디서 | 결과물 | 마감 |
| --- | --- | --- | --- |
| 1. VESC Tool 설치 (권장) | 노트북 | VESC Tool 실행 | 11/21 |
| 2. VESC 설정 확인·백업 | 노트북 + 차 | 설정 XML 백업, 서보 출력 켬, 전류 제한 기록 | 11/22 |
| 3. 서보 센터·게인 맞추기 | 차 | `motor_3300.yaml` 의 서보 값 | 11/22 |
| 4. 무부하 속도 계단 | 차 (바퀴 띄움) | `bags/noload_*`, `min_speed` | 11/22 |
| 5. ERPM 게인 | 차 (바닥 5 m) | `speed_to_erpm_gain` | 11/24 |
| 6. 직진·조향 한계 | 차 (바닥) | 오프셋 확인, `max_steer_deg`, `wheelbase` | 11/24 |
| 7. 속도 함수 + 모터 비교표 | 노트북 | `speed_from_*`, `v_max`, `a_max` 구현, 비교표 | 11/25 |

참고 자료: 교안 **ECAD 1–3주차** (kE, kT, v_max, a_max), **AILAB 3주차** (VESC, ERPM 게인 캘리브레이션),
[docs/261119_todo.md](../docs/261119_todo.md) 3절, [docs/car_bringup.md](../docs/car_bringup.md) 4절

### 이 문서에서 고치는 파일

| 파일 | 값 | 지금 |
| --- | --- | --- |
| [motor_3300.yaml](../src/bringup/config/motor_3300.yaml) | `speed_to_erpm_gain` | 4614 (f1tenth 기본값, 측정 전) |
| 〃 | `steering_angle_to_servo_gain` | −1.2135 (〃) |
| 〃 | `steering_angle_to_servo_offset` | 0.5304 (〃) |
| [vesc.yaml](../src/bringup/config/vesc.yaml) | `wheelbase` | 0.25 |
| [safe.yaml](../src/bringup/config/safe.yaml) | `min_speed`, `max_steer_deg`, `lane_follow.wheelbase` | 0.3, 20.0, 0.25 |

```text
 차가 받는 명령                    VESC 로 가는 값
 속도 v (m/s)     ──►  ERPM  = speed_to_erpm_gain × v + speed_to_erpm_offset
 조향각 δ (rad)   ──►  서보  = steering_angle_to_servo_gain × δ + steering_angle_to_servo_offset   (0~1, 0.5 근처가 가운데)
                                                                     왼쪽이 δ +
```

---

## 1. Ubuntu에 VESC Tool 설치하기 (권장, 필수 아님)

VESC Tool은 VESC(모터 컨트롤러)의 설정을 보고 바꾸는 프로그램이다. 모터 디텍션, 전류 제한, 서보 출력 켜기를 여기서 한다.
**ROS만으로도 3~6절은 할 수 있으므로**, 설치가 막히면 3절로 넘어간다.

> [!NOTE]
> 공식 Linux 배포판은 보통 x86_64(일반 노트북)용이다. **차(Jetson, arm64)가 아니라 노트북에 설치**하고, VESC USB 케이블을 노트북에 꽂아 쓴다.

1. 웹브라우저로 [vesc-project.com](https://vesc-project.com) → 회원가입·로그인 → **VESC Tool** 무료 버전을 장바구니에 담아 0원 결제 → 다운로드 페이지에서 **Linux** zip을 받는다.
2. 터미널에서:

```bash
cd ~/Downloads
unzip vesc_tool_*.zip -d ~/vesc_tool          # 압축 풀기. 파일 이름은 버전마다 다르다
cd ~/vesc_tool
ls                                            # vesc_tool_<버전> 실행 파일이 보인다
chmod +x vesc_tool_*                          # 실행 권한 주기
sudo usermod -aG dialout $USER                # USB 시리얼 장치를 쓸 권한. 한 번만 하고, 로그아웃 후 다시 로그인
```

3. 실행: `~/vesc_tool/vesc_tool_<버전>` (버전 부분은 `ls` 에 나온 이름 그대로)

| 문제 | 해결 |
| --- | --- |
| 연결 목록에 VESC가 안 보인다 | `ls /dev/ttyACM*` 로 장치가 있는지 본다. 없으면 케이블·VESC 전원(배터리) 확인 |
| 보이는데 연결이 바로 끊긴다 | Ubuntu의 ModemManager가 장치를 가로챈다. `sudo systemctl stop ModemManager` 후 다시 연결 |
| `Permission denied` | 2번의 `usermod` 후 **로그아웃/로그인**을 했는지 확인 |

---

## 2. VESC Tool로 설정 확인·백업

**준비**: 차 배터리 연결, **바퀴를 띄운다**, 차(Orin)에서 드라이버를 끈다(VESC 포트는 한 프로그램만 쓸 수 있다), VESC USB를 노트북에 꽂는다.

1. **연결**: 왼쪽 위 연결 화면에서 `AutoConnect` (또는 목록의 `ttyACM0` 선택 후 Connect)
2. **펌웨어 업데이트 안내가 떠도 누르지 않는다.** 펌웨어를 바꾸면 ROS 드라이버와 안 맞을 수 있다. 바꿀 일이 생기면 팀과 먼저 얘기한다.
3. **백업**: 모터 설정(Motor Settings)과 앱 설정(App Settings)을 각각 XML 파일로 저장한다 (설정 화면 오른쪽의 저장 아이콘. 버전마다 위치가 조금 다르다). 파일은 공유 드라이브에 올린다.
4. **서보 출력 켜기**: `App Settings → General → Enable Servo Output` 가 **True** 인지 본다. False면 True로 바꾸고 **Write App Configuration**(쓰기 버튼)을 누른다. 이게 꺼져 있으면 조향 서보가 전혀 움직이지 않는다.
5. **전류 제한 기록**: `Motor Settings → General → Current` 의 `Motor Current Max` ____ A, `Battery Current Max` ____ A
   → `tools/motor_sim/vehicle.yaml` 의 `i_max` 에 쓴다 (모터 비교표의 가속도 계산에 들어간다).
6. **모터 디텍션** (3300 kV 모터를 새로 달았을 때만): `Motor Settings` 의 설정 마법사(Setup Motors)로 한다. 디텍션은 **바퀴를 띄운 상태**에서만 하고, 끝나면 다시 XML로 백업한다.

> [!WARNING]
> VESC Tool 화면에서 모터를 직접 돌리는 버튼(Duty, Current, RPM)은 **바퀴를 띄운 상태**에서만 누른다.

---

## 3. 서보 센터 맞추기 (가장 먼저)

조향 명령 0일 때 앞바퀴가 정확히 앞을 보게 하는 값이 `steering_angle_to_servo_offset` 이다.
VESC의 서보 출력(0~1)을 **직접** 바꿔 보며 찾는다. 이 값이 ROS 드라이버가 쓰는 값과 같아서 결과를 그대로 옮길 수 있다.

> 2절의 VESC Tool 연결은 끊고, VESC USB를 다시 차(Orin)에 꽂는다. 바퀴는 띄운 채로 한다.

**T1** VESC 드라이버만 띄운다. `drivers.launch.py` 는 **끈다.** 켜 두면 조이스틱 노드가 서보 값을 계속 덮어쓴다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 run vesc_driver vesc_driver_node --ros-args --params-file install/bringup/share/bringup/config/vesc.yaml
```

**T2** 서보 값을 직접 보낸다. `data` 를 0.45 ~ 0.60 사이에서 0.01씩 바꿔 가며 반복한다 (`Ctrl+C` 후 숫자만 바꿔 다시 실행).

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 10 /commands/servo/position std_msgs/msg/Float64 "{data: 0.53}"   # 0.53 을 바꿔 가며
```

- 앞바퀴가 **차체와 평행**해 보이는 값을 찾는다. 차 앞에 자를 대거나, 바퀴 옆면에 긴 자를 대고 차체 옆선과 비교한다.
- [ ] 센터 서보 값 `s0` = ____ → `motor_3300.yaml` 의 `steering_angle_to_servo_offset`

### 3-1. 조향 게인과 부호

1. 같은 T2 명령으로 `s0 + 0.10` 을 보낸다. 앞바퀴가 **왼쪽/오른쪽** 어느 쪽으로 꺾이는지 본다: ____
2. 그때 꺾인 각도 δ를 잰다 (각도기, 또는 휴대폰 각도 앱을 바퀴 옆면에 댄다): ____ °
3. 게인 = 0.10 ÷ (δ를 rad로). **왼쪽으로 꺾였으면 +, 오른쪽이면 −** 를 붙인다.
   예: 오른쪽으로 4.7° 꺾였다 → 0.10 ÷ 0.082 = 1.22 → **−1.22**
- [ ] `steering_angle_to_servo_gain` = ____ → `motor_3300.yaml`

> [!CAUTION]
> `vesc.yaml` 의 `servo_min: 0.15`, `servo_max: 0.85` 밖으로는 보내지 않는다. 서보가 링크 끝에 걸린 채로 힘을 주면 서보가 탄다.
> 바퀴가 더 안 돌아가는데 서보에서 "지잉" 소리가 나면 바로 값을 가운데로 돌린다.

T1, T2를 `Ctrl+C` 로 끄고, 고친 yaml로 다음 절의 `drivers.launch.py` 를 띄운다.

---

## 4. 무부하 속도 계단 (바퀴 띄운 상태)

> 이하 4~6절은 [261119_todo.md](../docs/261119_todo.md) 3절과 같은 내용이다. 그날 못 한 항목을 여기서 끝낸다.

명령 속도마다 ERPM, 상전류, 배터리 전압이 어떻게 나오는지 본다. ECAD 무부하 시험과 비교할 자료다.

**T1** 드라이버 (끝까지 켜 둔다)

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 launch bringup drivers.launch.py use_camera:=false
```

**T3** 녹화 시작

```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh motor noload_1      # 끝낼 때 Ctrl+C 한 번
```

**T4** 속도 명령. **RB를 누르고 있는 동안만** 바퀴가 돈다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 0.5}}"
```

- RB를 5초 누르고 뗀다 → **RB를 먼저 떼고** T4를 `Ctrl+C` → `speed` 를 1.0, 1.5, 2.0으로 바꿔 반복
- 바퀴가 떨거나 소리가 이상하면 바로 RB를 뗀다
- [ ] 고르게 도는 가장 느린 속도 ____ m/s → `safe.yaml` 의 `mode_manager.min_speed`

| 명령 (m/s) | ERPM | 상전류 (A) | 배터리 (V) |
| --- | --- | --- | --- |
| 0.5 | 1792.5 | 10.41 | 11.6 |
| 1.0 | 3590.5 | 12.33 | 11.5 |
| 1.5 | 5388.0 | 13.84 | 12.4 |
| 2.0 | 7187.0 | 14.53 | 12.4 |

값은 녹화 중 다른 터미널에서 `ros2 topic echo /sensors/core --field state` 로 보거나, 나중에 bag에서 읽는다.

무부하 시험 표에는 구동 2.0~4.9초 구간의 중앙값을 넣었다. `0.50`과 `1.00 m/s`는 11/30, `1.50`과 `2.00 m/s`는 12/1의 기록이다. 구동 중 기록된 VESC 오류 코드는 `0`이었다.

- `0.50 m/s` (`bags/noload_050_20261130_230133.csv`)의 명령은 `1800 ERPM`이었다. 받침대는 안정적이었고, 출발할 때 큰 소리가 났다가 사라졌다. 모터 전류 피크는 출발 약 0.13초의 `34.85 A`였다.
- `1.00 m/s` (`bags/noload_100_20261130_230402.csv`)의 명령은 `3600 ERPM`이었다. 모터 전류 피크는 출발 약 0.10초의 `37.82 A`였다.
- `1.50 m/s` (`bags/noload_150_20261130_230652.csv`)의 명령은 `5400 ERPM`이었다. 모터 전류 피크는 출발 약 0.08초의 `52.16 A`였다. 정지 명령 이후 현장에서 바퀴 정지를 확인했다. Jetson의 VESC 측정값은 `5368 ERPM`에서 갱신이 멈췄고, 응답하지 않은 시험용 드라이버를 종료해 시리얼 포트를 해제했다. `2.00 m/s` 단계는 정지 명령 뒤 VESC 응답 경로를 확인한 다음 진행한다.
- 정지 상태에서 VESC 드라이버를 두 번 다시 실행했다. `/dev/sensors/vesc` 장치는 인식됐으나 펌웨어 버전 응답과 `/sensors/core` 측정값이 오지 않았다. 진단 노드는 종료했고, VESC 전원 재시작 후 속도 `0` 명령으로 측정값 갱신을 다시 확인해야 한다.
- USB 케이블을 다시 꽂자 Jetson 커널에 USB 연결 시도가 기록됐으나 장치 정보 읽기(`-32`)와 주소 설정(`-71`) 단계에서 실패했다. `/dev/ttyACM*`와 `/dev/sensors/vesc`가 생성되지 않았다.
- VESC USB 케이블을 다른 Jetson 포트로 옮겨도 같은 오류가 발생했다. VESC가 처음 연결됐던 포트에서는 F710 수신기가 X 모드로 인식됐다. VESC USB 데이터 케이블 교체 또는 차량 전원 재시작 뒤 USB 인식부터 다시 확인한다.
- 12/1 재접속 후 VESC USB 포트와 펌웨어 `7.0` 응답을 확인했다. 정지 상태에서 속도 `0` 명령을 세 차례 보냈고, 각 명령 뒤 1.2초 동안 시각이 다른 `/sensors/core` 측정값이 61개씩 들어왔다. 각 구간 마지막은 `0 ERPM`, 오류 코드는 `0`이었다. 원본은 `bags/vesc_zero_recovery_2026-12-01.csv`에 저장했다. 고속 구동 직후 정지 시의 측정값 갱신은 추가 확인이 필요하다.
- 12/1 USB 포트 변경 뒤 받침대에서 `0.40 m/s`에 해당하는 `1440 ERPM`을 약 1초간 명령했다. 측정 피크는 `1697 ERPM`이었다. 정지 명령 뒤 3초 동안 새 측정값이 151개 들어왔고, 최대 수신 간격은 21 ms, 마지막은 `1 ERPM`, 오류 코드는 `0`이었다. 시험용 드라이버를 종료하고 VESC 포트를 해제했다. 원본은 `bags/vesc_spin_stop_040_verified_2026-12-01.csv`다.
- 12/1 `1.50 m/s` 무부하 재시험은 VESC에 `5400 ERPM`을 약 5초간 직접 명령했다. 측정 중앙값은 `5388 ERPM`, 모터 전류 `13.84 A`, 배터리 `12.4 V`였다. 정지 명령 뒤 3초간 151개 측정값이 들어왔고 최대 수신 간격은 25 ms, 마지막은 `0 ERPM`, 오류 코드는 `0`이었다. 원본은 `bags/noload_150_retest_2026-12-01.csv`다.
- 12/1 `2.00 m/s` 무부하 시험은 VESC에 `7200 ERPM`을 약 5초간 직접 명령했다. 측정 중앙값은 `7187 ERPM`, 모터 전류 `14.53 A`, 배터리 `12.4 V`였다. 출발 전류 피크는 `50.52 A`였다. 정지 명령 뒤 3초간 측정값 150개를 받았고 최대 수신 간격은 25 ms, 마지막은 `0 ERPM`, 오류 코드는 `0`이었다. 원본은 `bags/noload_200_2026-12-01.csv`다.

---

## 5. ERPM 게인 (바닥, 5 m 직진)

ERPM 게인이 맞아야 `/odom` 속도를 믿을 수 있다. **AEB(자동 긴급 정지)가 이 속도를 쓴다.**

바닥에 테이프로 출발선과 5 m 지점을 표시한다. T3에서 녹화를 켜 둔다.

```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh motor erpm_1
```

**T4** 출발 전과 도착 후에 위치를 한 번씩 읽는다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic echo /odom --field pose.pose.position --once     # 출발 전 x, 도착 후 x
```

- LB + 스틱으로 천천히 직진해 5 m 선에서 멈춘다. 3번 반복한다
- odom이 간 거리 = 도착 x − 출발 x
- **새 게인 = 지금 게인(4614) × odom 거리 ÷ 실제 거리(5.0)**
  (odom이 5.5 m라고 하면 차는 덜 갔는데 더 갔다고 믿는 것이다 → 게인을 키운다)

| 회차 | odom 거리 (m) | 실제 거리 (m) | 새 게인 |
| --- | --- | --- | --- |
| 1 | ____ | 5.0 | ____ |
| 2 | ____ | 5.0 | ____ |
| 3 | ____ | 5.0 | ____ |

- [ ] 평균 게인 ____ → `motor_3300.yaml` 의 `speed_to_erpm_gain`. T1을 다시 띄우고 한 번 더 재서 오차 **10% 이내**인지 본다

---

## 6. 직진 확인과 조향 한계 (바닥)

### 6-1. 서보 오프셋 확인

- LB + **왼쪽 스틱만** (오른쪽 스틱은 건드리지 않고) 5 m 직진한다. 5 m에서 옆으로 벗어난 거리를 잰다
- 왼쪽으로 휘면 `steering_angle_to_servo_offset` 을 조금씩(0.01) 바꿔 가며 반복한다. 어느 쪽으로 바꿀지는 3-1의 게인 부호를 보고 정한다
- [ ] 오프셋 ____ (5 m에서 좌우 **10 cm 이내**) → `motor_3300.yaml`

### 6-2. 최대 조향각과 축간 거리

- [ ] 축간 거리(앞바퀴 축 ~ 뒷바퀴 축) L = ____ m → `vesc.yaml` 의 `wheelbase` 와 `safe.yaml` 의 `lane_follow.wheelbase` (**두 값이 같아야 한다**)
- [ ] 최대 조향각: LB + 오른쪽 스틱을 **왼쪽 끝**까지 민 채 아주 천천히 한 바퀴 돈다. 뒷바퀴 축 가운데가 그린 원의 지름 D = ____ m
      → **δ = atan(L ÷ (D/2))** = ____ ° → `safe.yaml` 의 `max_steer_deg` (모든 노드의 `max_steer_deg` 를 같이)
- [ ] 오른쪽 끝도 같은 방법으로 ____ °. 좌우가 많이 다르면 6-1의 오프셋이 틀린 것이다

config를 고쳤으면 T1을 `Ctrl+C` 후 다시 띄운다. `--symlink-install` 로 빌드했으면 빌드는 필요 없다. 고쳤는데 반영이 안 되면 `./scripts/build.sh --packages-select bringup`.

---

## 7. 코드: 속도 함수와 모터 비교표 (노트북)

### 7-1. 비어 있는 컨트롤 담당 함수

docstring에 구현 방법이 있다. 둘 다 한두 줄짜리다.

| 파일 | 함수 | 하는 일 |
| --- | --- | --- |
| [control/core/wall.py](../src/control/control/core/wall.py) | `speed_from_steer` | 많이 꺾을수록 느리게 (구간별 속도표) |
| [control/core/gap.py](../src/control/control/core/gap.py) | `speed_from_front` | 앞이 가까울수록 느리게 (`np.interp`) |
| [tools/motor_sim/limits.py](../tools/motor_sim/limits.py) | `v_max`, `a_max` | ECAD 3주차 식 |

ECAD 3주차 식
- `v_max = (V_bat / kE) / 기어비 × 바퀴 반지름`
- `a_max = kT × I_max × 기어비 / (질량 × 바퀴 반지름)`

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/control/test/test_wall.py src/control/test/test_gap.py -v -k speed   # 속도 함수만
python3 -m pytest tools/motor_sim -v                                                       # v_max, a_max
```

### 7-2. 모터 비교표 (Proposal 핵심 자료)

[tools/motor_sim/vehicle.yaml](../tools/motor_sim/vehicle.yaml) 의 "실측" 값을 채운다: 차 무게(배터리 포함) ____ kg, 바퀴 반지름 ____ m, 기어비 ____, 전류 제한(2절) ____ A, ECAD 결과기입란의 3300/4100 kV **kE, kT**.

```bash
cd ~/2026AUTOLAB_team2
python3 tools/motor_sim/compare.py            # 모터·기어비별 v_max, a_max, 3바퀴 시간을 마크다운 표로 출력
```

출력 표를 Proposal에 그대로 붙인다. "3300 kV를 고른 이유는?" 질문에 이 표로 답한다.

> [!TIP]
> `~/f1tenth_gym` 의 `dynamic_models.py` 는 ECAD 실습 때 고친 값(`GEAR_RATIO = 50`, `R_WHEEL = 0.01`)이라 시뮬 최고 속도가 약 0.77 m/s로 묶여 있다.
> 실측 기어비·바퀴 반지름을 정하면 그 파일에도 넣어 라이다 담당에게 알려 준다. 시뮬 속도 튜닝이 실차와 맞아진다.

---

## 8. 마무리: 커밋

```bash
cd ~/2026AUTOLAB_team2
git status                                         # 바꾼 파일 확인
git add src/bringup/config tools/motor_sim/vehicle.yaml
git commit -m "모터 보정: ERPM 게인, 서보 오프셋·게인, 조향 한계"
git push
```

bag(`bags/`)은 커밋하지 않고 공유 드라이브에 올린다. 각 bag 폴더의 `record_info.txt` 끝에 측정 메모를 적어 둔다.

---

## ✅ 체크리스트

- [ ] VESC Tool 설치 (또는 건너뜀)
- [ ] VESC 설정 XML 백업, 서보 출력 True, 전류 제한 ____ A
- [ ] 서보 센터 `s0` ____, 게인 ____
- [ ] 최저 속도 ____ m/s
- [ ] ERPM 게인 ____ (재측정 오차 ____ %)
- [ ] 직진 5 m 편차 ____ cm
- [ ] 최대 조향각 좌 ____ ° / 우 ____ °, 축간 거리 ____ m
- [ ] `speed_from_steer`, `speed_from_front`, `v_max`, `a_max` 구현, 테스트 failed 0
- [ ] `compare.py` 비교표 → Proposal
- [ ] config 커밋, bag 공유 드라이브 업로드

막히면: [FULLSTACK.md 문제 해결 표](../FULLSTACK.md#문제-해결)
