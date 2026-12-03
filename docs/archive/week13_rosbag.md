# 🎞️ 13주차 rosbag 다루기: 재생 → 확인 → 프레임 추출 → 라벨링 직전까지

> **누가**: 노트북으로 bag을 받은 사람 누구나. 카메라 담당은 끝까지 한다.
> **목표**: 차에서 녹화한 bag을 내 노트북에서 재생하고, 프레임을 png로 꺼내고, BEV가 맞는지 확인한다.
> 이 문서는 **라벨을 만들기 직전**에서 끝난다. 라벨부터 학습까지는 [week12_CAMERA.md](week12_CAMERA.md) 3-3절 이후를 본다.

| 단계 | 하는 일 | 결과 |
| --- | --- | --- |
| 0 | 준비 (처음 한 번) | ROS Humble, 레포 최신화 |
| 1 | 받은 bag 확인 | `ros2 bag info` 가 정상 |
| 2 | 터미널로 재생 | 토픽이 다시 나온다 |
| 3 | GUI로 보기 | 영상 창, 타임라인 |
| 4 | 프레임 추출 | `frames/<bag>/raw/*.png` |
| 5 | BEV 확인, pitch·높이 맞추기 | `safe.yaml` 의 카메라 값 |
| 6 | 라벨링 전 점검 | 쓸 구간 목록 |
| 7 | **카메라 담당 후속조치** (11/24 분석 결과) | 라벨러, 재녹화 |

---

## 0. 준비 (처음 한 번)

노트북에 Ubuntu 22.04와 ROS 2 Humble이 깔려 있어야 한다 (Windows면 WSL, [vscode_wsl.md](../setup/vscode_wsl.md)).
**차를 켜 둘 필요는 없다.** bag만 있으면 된다.

```bash
cd ~/2026AUTOLAB_team2
git pull                                                          # bag_to_frames.py 를 받는다
sudo apt install ros-humble-rqt-bag ros-humble-rqt-bag-plugins ros-humble-rqt-image-view   # GUI 도구
```

bag은 레포 안의 `bags/` 에 두는 것을 권한다. 이 폴더는 `.gitignore` 에 들어 있어서 실수로 커밋되지 않는다.
다른 곳(예: `~/2026AUTOLAB_bags/`)에 둬도 되고, 아래 명령의 경로만 바꾸면 된다.

```text
~/2026AUTOLAB_team2/bags/1124_2058/
├── 1124_2058_0.db3      ← 실제 데이터
├── metadata.yaml        ← 이게 없으면 재생이 안 된다 (1-2 참고)
├── record_info.txt      ← 녹화 시각, git 커밋. 주행 메모를 여기에 적는다
└── config/              ← 녹화할 때의 safe.yaml, ost.yaml 등
```

---

## 1. 받은 bag 확인

### 1-1. 복사가 끝났는지 본다

**복사가 끝나기 전에 열면 "database disk image is malformed" 오류가 나고, 파일이 깨진 것처럼 보인다.**
11/24에 실제로 겪었다. 차와 노트북에서 크기를 비교한다.

```bash
ssh car du -sb ~/2026AUTOLAB_team2/bags/1124_2058      # 차에 있는 bag 크기 (바이트)
du -sb ~/2026AUTOLAB_team2/bags/1124_2058              # 노트북에 받은 bag 크기. 둘이 같아야 한다
```

녹화도 같다. 차에서 `record_bag.sh` 를 **Ctrl+C 한 번**으로 끝내고 `저장 완료` 가 뜬 뒤에 복사한다.
pkill 로 끄거나 너무 빨리 복사하면 `metadata.yaml`, `config/`, `record_info.txt` 가 비어 있다.

### 1-2. 내용 확인

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
ros2 bag info bags/1124_2058          # 길이, 토픽별 메시지 수
```

정상이면 이렇게 나온다 (1124_2058 예시):

```text
Duration:          34.144351627s
Topic: /flir_camera/image_raw | Type: sensor_msgs/msg/Image | Count: 1262
Topic: /odom                  | Type: nav_msgs/msg/Odometry | Count: 914
...
```

| 확인할 것 | 기준 |
| --- | --- |
| `/flir_camera/image_raw` 의 Count | 0이 아니다. 길이(초) × 40 정도 |
| `/flir_camera/camera_info` | 있다 |
| `/odom`, `/teleop` | 있다 (속도와 조이스틱 명령) |

`metadata.yaml` 이 없다고 나오면 다시 만든다. db3 파일만 있으면 된다.

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
ros2 bag reindex bags/1124_2058 -s sqlite3      # db3 를 읽어 metadata.yaml 을 새로 만든다
```

---

## 2. 터미널로 재생

재생은 **녹화한 토픽을 그때와 똑같은 시간 간격으로 다시 내보내는 것**이다. 다른 노드 입장에서는 차가 지금 달리고 있는 것과 같다.

**터미널 1** 재생

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
ros2 bag play bags/1124_2058 --loop          # 끝나면 처음부터 반복. Ctrl+C 로 끝
```

**터미널 2** 토픽이 나오는지 본다

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
ros2 topic list                              # /flir_camera/image_raw 등이 보여야 한다
ros2 topic hz /flir_camera/image_raw         # 약 40 Hz. Ctrl+C 로 끝
```

### 자주 쓰는 재생 옵션

| 옵션 | 뜻 | 예 |
| --- | --- | --- |
| `--loop` | 반복 재생 | |
| `-r 0.3` | 0.3배속 (느리게) | 차선이 빨리 지나갈 때 |
| `--start-offset 10` | 10초부터 재생 | 정지 구간을 건너뛸 때 |
| `--topics /flir_camera/image_raw` | 이 토픽만 재생 | 영상만 필요할 때 |
| `--start-paused` | 일시정지 상태로 시작 | 첫 프레임부터 한 장씩 볼 때 |

### 재생 중 키보드 (터미널 1에 커서를 두고)

| 키 | 동작 |
| --- | --- |
| 스페이스 | 일시정지 / 다시 재생 |
| → | (일시정지 중) 메시지 하나 넘기기 |
| ↑ / ↓ | 재생 속도 올리기 / 내리기 |

> [!NOTE]
> → 는 "영상 한 장"이 아니라 "메시지 하나"를 넘긴다. 영상 사이에 `/odom`, `/joy` 메시지가 섞여 있어서 영상은 몇 번 눌러야 바뀐다.
> 영상만 한 장씩 넘기려면 `--topics /flir_camera/image_raw --start-paused` 로 재생한다.

> [!WARNING]
> **차와 같은 와이파이에서 차가 켜져 있으면** 재생한 `/ackermann_cmd`, `/teleop` 이 차로 갈 수 있다. 같은 도메인(2)이기 때문이다.
> 차가 켜져 있으면 `--topics /flir_camera/image_raw /flir_camera/camera_info` 로 영상만 재생한다.

---

## 3. GUI로 보기

### 3-1. rqt_image_view: 영상 창

bag을 재생하는 동안(2절 터미널 1) 다른 터미널에서 띄운다.

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
ros2 run rqt_image_view rqt_image_view /flir_camera/image_raw
```

| 화면 요소 | 쓰는 법 |
| --- | --- |
| 왼쪽 위 토픽 목록 | 볼 토픽을 고른다. 안 보이면 옆의 새로고침 버튼 |
| 💾 (Save) 버튼 | **지금 화면을 png로 저장.** 몇 장만 필요할 때 (Proposal 사진 등) |
| Zoom / Smooth scaling | 창 크기에 맞춰 늘리기 |
| 마우스 클릭 | 위쪽 체크박스를 켜면 클릭한 픽셀 좌표를 `/flir_camera/image_raw_mouse_left` 토픽으로 보낸다. 테이프 위치를 잴 때 쓴다 |

화면이 회색이고 아무것도 안 나오면: 터미널 1의 재생이 끝났거나 일시정지된 것이다. `--loop` 로 다시 재생한다.

### 3-2. rqt_bag: 타임라인으로 훑어보기

재생 없이 bag 파일을 직접 연다. **어느 구간에 무엇이 찍혔는지 훑어볼 때** 쓴다.

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
ros2 run rqt_bag rqt_bag bags/1124_2058
```

| 하고 싶은 것 | 방법 |
| --- | --- |
| 영상 미리보기 | 타임라인의 `/flir_camera/image_raw` 줄을 **오른쪽 클릭 → View (by topic) → Image** |
| 시간 이동 | 타임라인 위를 클릭하거나 빨간 세로선을 드래그 |
| 재생 / 정지 | 위쪽 ▶ ⏸ 버튼. ⏩ 로 빠르게 |
| 확대 / 축소 | 타임라인 위에서 마우스 휠 |
| 몇 초 지점인지 | 위쪽에 현재 시각과 시작부터 지난 초가 나온다. **4절에서 `--start`, `--end` 를 정할 때 이 숫자를 적어 둔다** |
| 메시지 내용 보기 | `/odom` 줄 오른쪽 클릭 → View → Raw |
| 다른 노드로 내보내기 | 토픽 줄 오른쪽 클릭 → Publish 를 켜고 재생. 보통은 2절의 `ros2 bag play` 가 더 편하다 |

### 3-3. 영상을 보며 적어 둘 것

bag을 처음 받으면 한 번 훑어보고 `record_info.txt` 끝에 적는다. 다음 사람이 bag을 다시 열지 않아도 된다.

```bash
cat >> bags/1124_2058/record_info.txt <<'EOF'
memo: 0-9초 정지(두 테이프 보임, pitch용) / 9-30초 차선 주행 / 30초 이후 차선 벗어남
EOF
```

---

## 4. 프레임별 이미지 추출

[training/bag_to_frames.py](../../training/bag_to_frames.py) 를 쓴다. ROS를 켤 필요는 없고 `source` 만 하면 된다.
Bayer 영상을 BGR로 바꾸는 것까지 해 준다.

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 training/bag_to_frames.py bags/1124_2058 --every 0.1   # 0.1초에 한 장 → frames/1124_2058/raw/
```

```text
1262 프레임 중 316 장 저장: /home/.../2026AUTOLAB_team2/frames/1124_2058
```

**학습용은 `--every 0.1` (10 Hz)을 쓴다.** 1 m/s로 달리면 이웃 프레임 사이에 10 cm를 움직여서, BEV 위의 테이프가 10 px씩 달라진다.

### 옵션

| 옵션 | 뜻 | 기본값 |
| --- | --- | --- |
| `--every 0.1` | 몇 초에 한 장. `0` 이면 모든 프레임 | 0.5 |
| `--start 9 --end 30` | 녹화 시작부터 9~30초만 | 전체 |
| `--bev` | BEV도 같이 저장 (5절) | 끔 |
| `--pitch 6.45 --height 0.221` | `safe.yaml` 대신 이 값으로 BEV | `safe.yaml` 값 |
| `--out 폴더` | 저장 위치 | `frames/<bag 이름>/` |

### 결과

```text
frames/1124_2058/
├── raw/000000.png  000020.png  000040.png ...   ← 원본 480×300. 번호 = bag 안의 프레임 번호
├── bev/000000.png ...                            ← --bev 일 때. 380×300 (세로 380 = 앞 3.8 m)
└── frames.csv                                    ← frame, t_s(시작부터 초), stamp_ns
```

- 파일 번호가 bag 안의 프레임 번호라서, 나중에 어느 bag의 몇 번째 영상인지 거꾸로 찾을 수 있다.
- 40 Hz의 이웃 프레임은 거의 같은 그림이다. 모든 프레임(`--every 0`)을 뽑아도 도움이 안 되고 용량만 4배가 된다.
- `frames/` 는 git에 올리지 않는다 (`.gitignore` 에 있다).

> [!TIP]
> Proposal용 사진 몇 장만 필요하면 3-1의 💾 버튼이 더 빠르다.

---

## 5. BEV 확인과 카메라 pitch·높이 맞추기

라벨은 BEV 위에서 만든다. **BEV가 틀리면 라벨이 전부 틀린다.** 그래서 라벨링 전에 이것부터 맞춘다.

### 5-1. 정지 구간의 BEV를 뽑는다

출발 전 정지 구간(1124_2058은 0~9초)에서 몇 장만 뽑는다.

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
python3 training/bag_to_frames.py bags/1124_2058 --start 0 --end 3 --every 1 --bev
```

`frames/1124_2058/bev/` 의 그림을 연다 (파일 탐색기에서 더블클릭).

| BEV에서 보이는 것 | 뜻 | 고칠 값 |
| --- | --- | --- |
| 두 테이프가 평행 | pitch가 맞다 | |
| 위(먼 곳)로 갈수록 **벌어진다** | pitch가 실제보다 작다 | `--pitch` 를 키운다 |
| 위로 갈수록 **좁아진다** | pitch가 실제보다 크다 | `--pitch` 를 줄인다 |
| 평행한데 간격이 실측과 다르다 | 높이가 틀렸다 | `--height` 를 바꾼다 |

11/24 결과: 테이프 안쪽 간격이 정확히 1.200 m인 `1124_2123` 의 정지 구간(0~14초)에서 **pitch 6.45°, 높이 0.221 m** 가 나왔다.
600 mm 타일 줄눈으로 따로 확인해도 한 칸이 0.605 m로 맞는다. 자세한 내용은 [docs/hardware.md](../hardware.md) "카메라 각도 결정".

> [!TIP]
> 차선 폭을 모르는 bag으로 높이를 구하면 틀린다. 처음에 `1124_2058` 을 차선 폭 0.8 m로 가정해 7°, 0.161 m를 냈는데 틀린 값이었다.
> **높이는 간격을 정확히 아는 테이프(또는 타일 줄눈) 앞에서 3초 이상 세워 둔 bag으로 구한다.**

### 5-2. pitch를 바꿔 가며 비교한다

```bash
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
for p in 6 7 8 9; do                                  # pitch 를 6, 7, 8, 9 도로 바꿔 가며 BEV 를 만든다
  python3 training/bag_to_frames.py bags/1124_2058 --start 0 --end 1 --every 1 --bev --pitch $p --out frames/pitch_$p
done
```

`frames/pitch_6/bev/`, `frames/pitch_7/bev/` … 을 나란히 놓고 두 테이프가 가장 평행한 값을 고른다.

### 5-3. 높이를 맞춘다

BEV는 **1픽셀 = 1 cm** 다. 두 테이프 가운데 사이의 픽셀 수가 곧 차선 폭(cm)이다.

1. 줄자로 트랙의 차선 폭(테이프 가운데~가운데)을 잰다.
2. BEV에서 두 테이프 사이의 픽셀 수를 센다. 그림판 같은 이미지 프로그램은 커서 위치의 픽셀 좌표를 보여 준다.
3. BEV 간격이 실측보다 넓으면 `--height` 를 줄이고, 좁으면 키운다. 간격은 높이에 비례한다.
   예: 안쪽 간격 실측 120 cm, pitch 6.45°·높이 0.177 m의 BEV에서 96 px → 0.177 × 120 / 96 ≈ 0.221 m
4. 바꾼 높이로 다시 뽑아서 간격이 실측과 같은지 본다: `--pitch 6.45 --height 0.221`

### 5-4. 찾은 값 넣기 (카메라 담당)

`src/bringup/config/safe.yaml` 의 `lane_detector` 아래를 고친다. 그 뒤 테스트를 돌린다.

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/bringup/test/test_mount.py     # 도면 값과 너무 다르면 경고한다 (부호, 마운트 확인)
```

| 값 | 지금 `safe.yaml` | 찾은 값 (11/24) |
| --- | --- | --- |
| `cam_pitch_deg` (아래가 +) | 6.0 | **6.45** |
| `cam_height_m` | 0.177 | **0.221** (줄자로 확인 후 넣는다. 7-1) |
| `lane_width_m` | 1.75 (임시) | ____ (시연 트랙 실측) |

`cam_height_m` 만 0.221로 바꾸면 `test_mount.py` 가 실패한다. 도면 값과 3 cm 넘게 다르기 때문이다. 하드웨어 담당이 `mount.yaml` 의 `plate.z` 를 실측값으로 고친 뒤에 함께 바꾼다 (7-1).

> [!WARNING]
> pitch·높이는 **카메라 마운트를 건드리면 다시 찾아야 한다.** 값을 바꾸면 이미 만든 BEV와 라벨도 다시 만든다.
> 그래서 이 단계를 라벨링보다 먼저 끝낸다.

---

## 6. 라벨링 전 점검

라벨 만들기(week12_CAMERA 3-3절의 `lane_mask`, `lane_waypoints`)로 넘어가기 전에 확인한다.

- [ ] bag마다 `ros2 bag info` 정상, `record_info.txt` 에 구간 메모 (3-3)
- [ ] 쓸 구간을 정했다. bag마다 `--start`, `--end` 를 적어 둔다

  | bag | 쓸 구간(초) | 내용 | train / val |
  | --- | --- | --- | --- |
  | 1124_2055 | ____ | 밝은 바닥 | |
  | 1124_2058 | 9 ~ 30 | 밝은 바닥, 차선 주행 | |
  | 1124_2123 | 0 ~ 14 정지, 15 ~ 23 주행 | 어두운 타일, 안쪽 1.2 m. **카메라 보정용** | 보정 |
  | 1124_2124 | 6 ~ 20 | 어두운 타일, 안쪽 1.2 m, 치우친 주행 | |

- [ ] 차선이 안 보이는 구간(차선 밖, 사람이 가림)은 뺐다
- [ ] 가운데 주행만 있지 않다. 왼쪽·오른쪽 치우침, 비스듬한 주행 bag도 있다
- [ ] pitch·높이를 맞춰서 정지 구간 BEV에서 두 테이프가 평행하고 간격이 실측과 같다 (5절)
- [ ] `safe.yaml` 에 값을 넣고 `test_mount.py` 통과
- [ ] train과 val을 **bag 단위**로 나눴다 (같은 bag의 이웃 프레임이 양쪽에 섞이면 검증 점수가 부풀려진다)

다음 단계: 7절.

---

## 7. 카메라 담당 후속조치 (11/24 분석 결과)

### 지금까지 정해진 것

| 항목 | 값 | 근거 |
| --- | --- | --- |
| 카메라 pitch | 6.45° | `1124_2123` 정지 구간, 두 테이프가 평행해지는 각도 |
| 카메라 높이 | 0.221 m | 안쪽 간격 1.200 m에 맞춤. 타일 줄눈으로 따로 확인(한 칸 0.605 m) |
| 크래들 | 6° 유지 | 3°·0°는 범퍼가 가까운 지면을 가린다 ([hardware.md](../hardware.md)) |
| 시연 차선 폭 | 1.5~2.0 m 예상 | 실측 전. `lane_width_m` 은 임시 1.75 |
| **waypoint** | **1.0~2.5 m의 7점** (0.5~2.0 m에서 옮김) | 폭 1.5~2.0 m 차선의 양쪽 테이프는 1.04~1.32 m부터 보인다 |
| pure pursuit lookahead | safe 1.5 m, fast 1.75 m | waypoint 범위 안. 넓은 차선은 멀리 봐도 된다 |
| 추출 간격 | 0.1초 (10 Hz) | 이웃 프레임이 10 cm 다르다 |

이미 뽑아 둔 프레임: `~/2026AUTOLAB_bags/output/1124_XXXX/` (raw + bev, BEV는 6.45°·0.221 m로 만들었다). 공유 드라이브로 받아서 바로 쓰면 된다.

### 7-1. 카메라 값 확정 (하드웨어 담당과 같이, 바로)

1. 차를 평평한 바닥에 두고 **바닥~렌즈 중심 높이**를 줄자로 잰다. 약 22 cm가 나와야 한다.
2. 하드웨어 담당이 `mount.yaml` 의 `plate.z` 를 고친다 (판 아랫면 높이. 추정 약 0.094 m).
3. `safe.yaml` 의 `cam_pitch_deg: 6.45`, `cam_height_m: <실측>` 으로 고치고 테스트한다.

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/bringup/test/test_mount.py src/bringup/test/test_config.py   # 실패 0 이어야 한다
```

### 7-2. 고전 검출 구현 (11/25~, 12/3 전 필수)

[lane.py](../../src/perception/perception/core/lane.py) 의 `lane_mask`, `lane_waypoints` 를 구현한다. docstring에 방법이 있다.

- **HSV 범위는 두 바닥 모두에서 맞춘다.** 밝은 바닥(`2055`, `2058`)과 어두운 타일(`2123`, `2124`)의 `bev/` 를 다 본다. 어두운 바닥에서는 테이프의 채도·밝기가 낮다.
- 차선이 넓어서 **한쪽 테이프만 보이는 프레임이 많다.** 0.3 m만 치우쳐도 먼 쪽 테이프가 1.4~1.6 m 앞에서부터 보인다. 한쪽 선에서 `lane_width_m / 2` 만큼 옮기는 경우를 꼭 처리한다.
- 테이프가 보이기 전 구간(1.0 m 근처)의 waypoint는 중심선을 차 쪽으로 늘려서 채운다.

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/perception/test/test_lane.py -v     # xfailed → xpassed 가 목표
```

> [!TIP]
> **자동 검산**: `1124_2123` 의 0~14초는 차가 차선 가운데에 똑바로 서 있다 (치우침 1 cm, yaw 0.1°).
> 이 구간 BEV로 `lane_waypoints` 를 돌리면 7점의 y가 모두 0 ± 2 cm여야 한다. 아니면 구현이나 HSV가 틀린 것이다.

### 7-3. 라벨 눈으로 확인과 Proposal 사진 (11/25)

`2124` 의 BEV 위에 waypoint 7점을 점으로 찍어 저장한다. 치우친 주행에서도 중심선 위에 점이 찍히는지 본다.
그중 3장을 Proposal(11/26)에 넣는다: 원본 → BEV → 라벨.

### 7-4. 데이터셋 스크립트 (`training/make_dataset.py`)

이미 뽑은 `output/<bag>/bev/*.png` 와 `frames.csv` 를 읽어 `lane_waypoints(lane_mask(bev))` 로 라벨을 붙인다.

- 결과: `dataset/bev/<bag>_<frame>.png`, `dataset/labels.csv` (bag, frame, t, x1, y1, …, x7, y7, num_lines)
- `valid=False` 인 프레임은 뺀다. 정지 구간은 몇 장만 남긴다 (같은 그림이다).
- pitch·높이를 바꾸면 BEV부터 다시 뽑는다 (`bag_to_frames.py --bev`).

### 7-5. 시연 폭으로 재녹화 (3주차, 11/30~)

**지금 연습 차선(안쪽 1.2 m)은 시연 예상 폭(1.5~2.0 m)보다 좁다.** 좁은 차선으로 학습하면 모델이 테이프 간격을 잘못 배운다.

- 600 mm 타일을 기준으로 **안쪽 1.8 m (타일 3칸)** 로 다시 붙인다. 줄눈에 맞추면 줄자 없이 정확하다.
- 모양: 직선 2.5 m 이상 + **좌회전 곡선** (시연 트랙은 반시계 방향이라 좌회전만 나온다). 곡선 반경은 시연 트랙을 재서 맞춘다.
- 녹화마다 **처음 3초는 차선 가운데에 똑바로 세워 둔다.** 이 구간으로 카메라 값이 변하지 않았는지 매번 확인한다 (7-2의 자동 검산).
- 주행: 가운데 / 왼쪽 치우침 / 오른쪽 치우침 / 지그재그 / 곡선 진입·탈출을 섞는다. 테이프 시작점 1 m 앞에서 출발한다.
- 목표: 0.1초 추출 기준 **2,000장 이상** (한 번 지나가는 데 10초면 20~25번). val용 bag 하나는 따로 둔다.
- 1.2 m bag도 버리지 않는다. 폭이 다른 데이터가 섞이면 시연 폭이 예상과 달라도 버틴다.

### 7-6. 녹화 직후 확인 (매번)

`1124_2123`, `2124` 는 녹화 중 최대 2초씩 끊겼다 (영상 26 Hz, 17 Hz). 차를 떠나기 전에 본다.

```bash
export ROS_DOMAIN_ID=2
source /opt/ros/humble/setup.bash
cd ~/2026AUTOLAB_team2
ros2 bag info bags/<이름> | grep -E "Duration|image_raw"     # Count ≈ Duration × 40 이어야 한다
```

크게 모자라면: 차에서 영상 창(rqt)·복사(scp)·VS Code를 끄고, `sudo nvpmodel -q` 로 전원 모드를 확인한 뒤 다시 뜬다. 하드웨어 담당에게 알린다.

### 7-7. 시연 트랙에서 잴 것 (기회가 생기면 바로)

| 값 | 넣을 곳 |
| --- | --- |
| 차선 폭 (좌우 테이프 **중심** 사이) | `safe.yaml` `lane_width_m` |
| 차선 구간 곡선의 반경 | 연습 차선 (7-5) |
| 테이프 폭 | 참고 (`lane_mask` 의 최소 크기) |
| 파이프 끝 ~ 테이프 시작 거리 | `lane_follow.lost_hold_s` (컨트롤 담당) |

폭이 2.0 m보다 넓으면 waypoint 범위(1.0~2.5 m)를 다시 본다. 폭 2.0 m에서 양쪽 테이프가 1.32 m부터 보이는데, 더 넓으면 첫 몇 점이 모두 추정값이 된다.

### 일정

| 날짜 | 할 일 | 끝난 기준 |
| --- | --- | --- |
| 11/25 | 7-1, 7-2 시작, 7-3 | Proposal 사진 3장 |
| 11/26 | Proposal 발표 | |
| ~11/29 | 7-2 완료, 7-4 | `test_lane.py` failed 0, 2123 자동 검산 통과 |
| 11/30~12/2 | 7-5 재녹화, 실차 고전 차선 추종 | 1.8 m 차선 직선+곡선 통과 |
| **12/3** | 완주 판단 | 못 하면 모델 중단, 고전 검출로 시연 |
| 12/3~ | 학습 ([week12_CAMERA.md](week12_CAMERA.md) 4절) | val 1.5 m 지점 횡오차 5 cm |

---

## 문제 해결

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| `database disk image is malformed` | 복사가 덜 됐다 | 1-1로 크기 비교 후 다시 복사 |
| `metadata.yaml` 이 없다는 오류 | 녹화를 강제로 끝냈다 | `ros2 bag reindex <bag> -s sqlite3` |
| `ros2 topic list` 에 아무것도 없다 | 터미널마다 도메인이 다르다 | 모든 터미널에서 `export ROS_DOMAIN_ID=2` |
| 영상에서 노란 테이프가 하늘색 | Bayer 변환 순서가 틀렸다 | `COLOR_BayerBG2BGR` 를 쓴다 (`bag_to_frames.py` 는 이미 맞다) |
| BEV 아래쪽 양 끝이 검정 | 카메라 화각 밖이다 | 정상 |
| `ModuleNotFoundError: rosbag2_py` | ROS 환경을 안 불렀다 | `source /opt/ros/humble/setup.bash` |
| `/odom` 속도가 음수인데 차는 앞으로 감 | ERPM 게인 부호 (1124 bag에서 확인됨) | 하드웨어 담당에게 전달. 영상에는 영향 없음 |
| 영상 Count가 길이 × 40보다 훨씬 적다 | 녹화 중 Jetson이 바빴다 (1124_2123, 2124) | 7-6 |
| 마스크에 천장 조명이 섞인다 | 주황색 조명이 노란색 범위에 든다 | BEV는 지평선 위를 버리므로 BEV에서 마스크를 만든다 |
