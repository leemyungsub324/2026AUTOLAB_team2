# 📷 12주차 카메라 담당 TODO

> **목표**: 우리 트랙 영상(rosbag) → BEV + waypoint 라벨 데이터셋 → PyTorch 모델 학습 → 차에서 실행
> **Proposal(11/26)에 넣을 것**: 우리 트랙 BEV 사진, 자동 라벨 결과 사진, "라벨러 = 백업 제어기" 구조 설명

| 단계 | 어디서 | 결과물 | 마감 |
| --- | --- | --- | --- |
| 1. rosbag 녹화 | 차(Orin) | `bags/lane_*` | 11/19 ✅ / 3주차 재수집 |
| 2. bag 옮기기 | 차 → 노트북 | 노트북의 `bags/` | 11/20 |
| 3. 카메라 높이·pitch 찾기 | 노트북 / Colab | `safe.yaml` 값 | 11/22 |
| 4. 고전 검출 함수 구현 | 노트북 | `lane.py`, `lane_ctrl.py` 테스트 통과 | 11/24 |
| 5. BEV + 라벨 만들기 | 노트북 / Colab | `dataset/` (BEV png + labels.csv) | 11/25 |
| 6. 학습 | Colab (GPU) | `model.onnx`, `meta.json` | 12/3 |
| 7. 차에서 실행 | 차 | `use_model:=true` 로 30 Hz 이상 | 12/10 |

> [!IMPORTANT]
> 12/3까지 한 바퀴 완주를 못 하면 모델(6~7단계)은 멈추고 **고전 검출(4단계)로 차선 구간을 통과**한다.
> 그래서 4단계가 6단계보다 중요하다. 고전 검출은 라벨러이면서 주행 백업이다.

참고 자료
- 교안: **IRCV 3주차 PDF** 25–39쪽 (rosbag, IPM, 자동 라벨링), **IRCV 2주차 PDF** Part 05 (Colab, waypoint 모델 학습)
- 수업 코드: [`github.com/jhcho-53/HYU_AEL_3week`](https://github.com/jhcho-53/HYU_AEL_3week). 실습 노트북 [`real_ipm_lab.ipynb`](https://colab.research.google.com/github/jhcho-53/HYU_AEL_3week/blob/main/notebooks/real_ipm_lab.ipynb)
- 우리 레포: [training/README.md](../../training/README.md) (학습 절차), [docs/interfaces.md](../interfaces.md) (좌표·토픽 약속)

---

## 1. rosbag으로 원본 영상 녹화하기 (차에서)

rosbag은 ROS 토픽(카메라 영상, 센서값)을 시간과 함께 파일로 저장하는 도구다. 나중에 차 없이도 그대로 다시 재생할 수 있다.

**터미널 1** 카메라 드라이버를 켠다. 끝날 때까지 켜 둔다.

```bash
export ROS_DOMAIN_ID=2                      # 2조 번호. 빠뜨리면 토픽이 안 보인다
cd ~/2026AUTOLAB_team2
source install/setup.bash                   # 우리 레포의 ROS 패키지를 쓰겠다는 뜻
ros2 launch bringup drivers.launch.py camera_serial:=25320907    # 카메라 + VESC + 조이스틱
```

**터미널 2** 영상이 나오는지 본다.

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic hz /flir_camera/image_raw                                # 약 40 Hz면 정상. Ctrl+C 로 끝
ros2 run rqt_image_view rqt_image_view /flir_camera/image_raw       # 영상 창
```

**터미널 3** 녹화한다. `lane_1` 은 bag 이름이고, 바꿔 가며 여러 개 뜬다.

```bash
cd ~/2026AUTOLAB_team2
./scripts/record_bag.sh camera lane_1       # 끝낼 때 Ctrl+C 한 번
```

### 녹화 요령

- **출발 전 곧은 차선에서 두 테이프가 다 보이게 3초 이상 세워 둔다.** 3단계에서 카메라 pitch를 찾을 때 이 구간을 쓴다.
- LB를 누른 채 천천히 달린다. 한 번에 1~2분.
- `lane_2`, `lane_3` … 은 일부러 차선 안에서 **왼쪽·오른쪽으로 치우쳐서, 비스듬히** 달린다. 가운데로만 달린 데이터로 학습하면, 차가 벗어났을 때 어떻게 돌아와야 하는지 모델이 모른다.
- 가능하면 조명이 다른 시간대에도 한 번 뜬다.

### 어디에 저장되나

```text
~/2026AUTOLAB_team2/bags/
├── lane_1/
│   ├── lane_1_0.db3        ← 실제 데이터 (sqlite3 형식)
│   ├── metadata.yaml       ← 토픽 목록, 메시지 개수, 길이
│   └── record_info.txt     ← 녹화할 때의 설정(config)과 git 커밋. 주행 메모를 끝에 적는다
├── lane_2/
└── ...
```

- 저장 토픽: `/flir_camera/image_raw` (원본 영상, `bayer_rggb8`), `/flir_camera/camera_info`, `/odom`, `/drive` 등
- 크기 감: 480×300 해상도, 40 Hz면 **1분에 약 350 MB**. 녹화 전 `df -h ~` 로 남은 용량을 본다.
- **bag은 git에 올리지 않는다** (`bags/` 는 `.gitignore` 에 있다). 공유 드라이브로 주고받는다.

녹화가 잘 됐는지 확인:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 bag info bags/lane_1                   # /flir_camera/image_raw 의 Count 가 0 이 아니어야 한다
```

---

## 2. bag을 노트북으로 옮기기

차와 노트북이 같은 와이파이에 있으면 노트북에서:

```bash
mkdir -p ~/2026AUTOLAB_team2/bags
scp -r <차 사용자이름>@<차 IP>:~/2026AUTOLAB_team2/bags/lane_1 ~/2026AUTOLAB_team2/bags/   # 차의 bag 폴더를 통째로 복사
```

차 IP는 차 터미널에서 `hostname -I` 로 본다. [vscode_ubuntu.md](../setup/vscode_ubuntu.md) 대로 `car` 접속 설정을 해 두었으면 `scp -r car:~/2026AUTOLAB_team2/bags/lane_1 ~/2026AUTOLAB_team2/bags/` 로 짧게 쓸 수 있다.
와이파이가 없으면 USB 메모리로 옮긴다.
Colab에서 학습할 거면 bag 폴더를 **구글 드라이브**에 올린다.

---

## 3. bag → 학습용 이미지로 바꾸기

### 3-1. 전체 흐름

교안 IRCV 3주차 33쪽의 7단계와 같다. 우리 레포에는 이미 2~5단계 함수가 있다.

```text
 bag 읽기 ─► Bayer → BGR ─► 왜곡 보정 + IPM(BEV) ─► 차선 마스크 ─► 중심선 waypoint 7점 ─► 저장
 rosbags     cv2 변환        camera.py: bev_maps    lane.py:       lane.py:                dataset/
                                                    lane_mask      lane_waypoints
```

| 단계 | 쓰는 것 | 주의 |
| --- | --- | --- |
| bag 읽기 | `pip install rosbags` (ROS 없이 읽는 파이썬 라이브러리. 수업 노트북과 같다) | Colab에서도 된다 |
| Bayer → BGR | `cv2.cvtColor(raw, cv2.COLOR_BayerBG2BGR)` | `BayerRG` 를 쓰면 노란 테이프가 하늘색이 된다 (교안 34쪽) |
| 왜곡 보정 + BEV | `perception/core/camera.py` 의 `bev_maps` 한 번 + `cv2.remap` | K, D는 `src/bringup/config/ost.yaml`. bag의 `camera_info` 는 믿지 않는다 |
| 라벨 | `lane_waypoints(lane_mask(bev))` | `valid=False` 이거나 선이 하나뿐인 프레임은 뺀다 |
| 프레임 줄이기 | 수업 `camsim/scripts/decimate_bag.py` (0.5초에 한 장) | 40 Hz의 이웃 프레임은 거의 같은 그림이라 많아도 도움이 안 된다 |

### 3-2. 먼저 할 것: 카메라 높이와 pitch 찾기

IPM은 카메라 높이와 아래로 숙인 각도(pitch)를 정확히 알아야 한다. 틀리면 BEV에서 두 테이프가 평행하지 않다.

1. 수업 노트북 `real_ipm_lab.ipynb` 를 Colab에서 연다. bag 경로만 우리 `lane_1` 로 바꾼다.
2. 5.2절: 정지 구간 프레임으로 **두 테이프가 가장 평행해지는 pitch** 를 찾는다.
3. 5.3절: **실측 차선 폭**(테이프 가운데~가운데)으로 높이를 구한다.
4. 결과를 `src/bringup/config/safe.yaml` 의 `lane_detector` 아래에 넣는다.

| 값 | 지금(도면 기준) | 찾은 값 |
| --- | --- | --- |
| `cam_pitch_deg` (아래가 +) | 6.0 | ____ |
| `cam_height_m` | 0.177 | ____ |
| `lane_width_m` | 0.8 | ____ |

> [!WARNING]
> 수업 노트북의 pitch는 부호가 반대일 수 있다 (교안 예시 θ = −4.25°). 우리 약속은 **아래로 숙이면 +** 다 ([interfaces.md](../interfaces.md)).
> 값을 넣은 뒤 `python3 -m pytest src/bringup/test/test_mount.py` 가 도면 값과 너무 다르다고 하면, 마운트가 움직였거나 부호가 틀린 것이다.

### 3-3. 고전 검출 함수 구현 (카메라 담당 몫)

라벨을 만드는 함수가 아직 비어 있다. 이 셋을 구현하면 **라벨러와 주행 백업이 동시에 생긴다**.
각 함수의 docstring에 구현 방법이 적혀 있다. 수업 `camsim/real.py` 의 `label_frame` 과 순서가 같다.

| 파일 | 함수 | 하는 일 |
| --- | --- | --- |
| [lane.py](../../src/perception/perception/core/lane.py) | `lane_mask` | BEV에서 노란 테이프만 흰색(255)으로. HSV 범위는 `safe.yaml` 의 `hsv_low`, `hsv_high` |
| [lane.py](../../src/perception/perception/core/lane.py) | `lane_waypoints` | 마스크 → 왼쪽/오른쪽 선 → 중심선 → 1.0~2.5 m의 7점 |
| [lane_ctrl.py](../../src/control/control/core/lane_ctrl.py) | `pure_pursuit` | waypoint → 조향각 |

```bash
cd ~/2026AUTOLAB_team2
python3 -m pytest src/perception/test/test_lane.py src/control/test/test_lane_ctrl.py -v   # ROS 없이 돈다
```

`xfailed`(아직 안 함) → `xpassed`(구현했고 맞음)로 바뀌면 된다. `failed` 는 구현했는데 틀린 것이다.

### 3-4. 데이터셋 폴더 형식 (제안)

```text
dataset/
├── bev/000000.png ...      ← 380×300 BGR BEV (모델 입력)
└── labels.csv              ← bag, frame, t, x1, y1, …, x7, y7, num_lines
```

> [!NOTE]
> bag → `dataset/` 로 바꾸는 스크립트(`training/make_dataset.py`)는 아직 없다. 카메라 담당이 만든다.
> `training/` 은 ROS 패키지가 아니므로, `sys.path` 에 `src/perception` 을 넣으면 `perception.core.camera`, `perception.core.lane` 을 그대로 import 할 수 있다.
> 이렇게 하면 라벨과 실제 주행이 **같은 코드**를 쓴다.

---

## 4. PyTorch로 학습하기 (Colab)

교안 IRCV 2주차 Part 05와 같은 흐름이다. 다른 점은 [training/README.md](../../training/README.md) 의 표에 정리돼 있다.

| 항목 | 수업 | 우리 |
| --- | --- | --- |
| 입력 | BEV 380×300, BGR 0~1 | 같다 |
| 출력 | 1.0 m 앞의 한 점 (x, y) | **7점 = 숫자 14개** `[x1, y1, …, x7, y7]` |
| 모델 | `camsim/model.py` 의 `WaypointNet` | 마지막 층만 `Linear(256, 14)` 로 바꾼다 |

순서
1. Colab → 런타임 → 런타임 유형 변경 → **GPU**
2. 구글 드라이브를 연결하고 `dataset/` 를 올린다
3. **train / val 은 시간 구간으로 나눈다.** 예: `lane_1`~`lane_3` 은 train, `lane_4` 는 val. 프레임을 무작위로 섞으면 거의 같은 이웃 프레임이 양쪽에 들어가 점수가 부풀려진다.
4. 조명·밝기 augmentation을 쓴다 (`ColorJitter` 등). **좌우 뒤집기를 할 거면 라벨의 y 부호도 같이 뒤집는다.**
5. 평가: 1 m 지점 횡오차(y)의 평균. 목표 **5 cm 이내**. 사람 눈으로도 BEV 위에 점을 찍어 본다 (교안: 정량·정성 평가).
6. ONNX로 내보내고 모델 폴더를 만든다.

```text
models/current/
├── model.onnx    입력 (1, 3, 380, 300) float32 BGR 0~1, 출력 (1, 14)
└── meta.json     {"bev_size": [300, 380], "waypoint_dists_m": [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5], "norm_m": 1.0}
```

`waypoint_dists_m` 이 `safe.yaml` 과 다르면 차가 모델을 쓰지 않는다. `models/` 는 git에 올리지 않는다.

---

## 5. 차에서 모델 돌리기

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
pip3 install onnxruntime                                       # 처음 한 번
ros2 launch bringup race.launch.py camera_serial:=25320907 force_mode:=LANE use_model:=true
```

다른 터미널에서:

```bash
export ROS_DOMAIN_ID=2
cd ~/2026AUTOLAB_team2
source install/setup.bash
ros2 topic hz /lane_waypoints_model                            # 목표 30 Hz 이상
ros2 run rqt_image_view rqt_image_view /lane_bev               # 차가 보는 BEV
```

모델이 고전 검출과 15 cm 넘게 다르면 `lane_follow` 가 자동으로 고전 경로를 쓴다. 모델이 죽어도 차는 계속 달린다.
TensorRT FP16으로 빠르게 돌리는 방법은 [training/README.md](../../training/README.md) 마지막 절에 있다.

---

## ✅ 체크리스트

- [ ] `lane_1` ~ `lane_N` bag 녹화 (가운데 / 왼쪽 치우침 / 오른쪽 치우침 / 다른 조명)
- [ ] bag을 노트북·구글 드라이브로 옮김
- [ ] 해상도 확정 ____ × ____ (**한 번 정하면 바꾸지 않는다.** 바꾸면 라벨과 모델을 다시 만든다)
- [ ] `cam_pitch_deg`, `cam_height_m`, `lane_width_m` 을 `safe.yaml` 에 반영
- [ ] `lane_mask`, `lane_waypoints`, `pure_pursuit` 구현, 테스트 `failed` 0개
- [ ] 우리 트랙 BEV + 자동 라벨 사진 3장 이상 (Proposal용)
- [ ] `training/make_dataset.py` 로 `dataset/` 생성, 프레임 수 ____
- [ ] Colab 학습, val 1 m 횡오차 ____ cm
- [ ] `models/current` 로 차에서 30 Hz 이상

막히면: [FULLSTACK.md 문제 해결 표](../../FULLSTACK.md#문제-해결)
