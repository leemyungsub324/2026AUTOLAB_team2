# lane_viewer: 차선 인지 실시간 확인 화면

카메라가 들어오는지, 노란 테이프를 잡는지, 고전 검출과 모델이 어떤 waypoint 를 내는지,
실제로 어느 경로로 조향하는지를 한 화면에서 본다. 웹 페이지로 띄우므로 VS Code 안에서 볼 수 있다.

| 위치 | 내용 |
| --- | --- |
| 왼쪽 | 카메라 원본 (`/flir_camera/image_raw`). 안 들어오면 `NO CAMERA` |
| 가운데 | BEV (`/lane_bev`). 자홍 = HSV 로 잡힌 노란 테이프, 초록 = 고전 waypoint (`/lane_state`), 하늘 = 모델 waypoint (`/lane_waypoints_model`), 회색 세로선 = 차 중심 |
| 오른쪽 | 상태. 빨간 줄이 문제다 |

<details>
<summary>오른쪽 상태 글자 읽는 법</summary>

| 글자 | 뜻 | 빨간색이면 |
| --- | --- | --- |
| `camera: 0.1s ago` | 마지막 영상이 들어온 뒤 지난 시간 | 1초 넘게 안 들어옴. 카메라 드라이버 확인 |
| `/lane_bev`, `/lane_state`, `/lane_waypoints_model` | 각 토픽이 들어온 뒤 지난 시간 | 해당 노드가 안 돌고 있음. 모델은 `use_model:=true` 로 띄웠는지 확인 |
| `mode: LANE` | mode_manager 가 고른 모드 | LANE 이 아님. 차선 대신 라이다(WALL/GAP)로 달리는 중 |
| `classic: OK lines=2` | 고전 검출 결과와 보이는 테이프 수 | 고전 검출이 차선을 못 찾음 |
| `yellow px: 1543 (min 200)` | HSV 로 잡힌 노란 픽셀 수 | 기준(`min_pixels`)보다 적음. 조명/HSV 범위 문제 |
| `classic-model dev: 0.08 m (limit 0.15)` | 두 결과의 최대 차이 | 기준보다 벌어져서 모델을 버리고 고전을 씀 |
| `path used: model` / `classic` | `select_path` 가 실제로 고른 경로 | `NONE` 이면 차선을 잃음 → 마지막 조향으로 천천히 가다 멈춤 |
| `steer: +12.3 deg (left +)` | `pure_pursuit` 조향각 | |

</details>

## 1. 실차에서 보기 (Jetson)

차를 띄운 상태에서 **새 터미널**을 하나 더 열고 실행한다.

```bash
export ROS_DOMAIN_ID=2                      # 2조 도메인. 없으면 토픽이 안 보인다
cd ~/2026AUTOLAB_team2 && source install/setup.bash
python3 tools/lane_viewer/lane_viewer.py    # 확인 화면: http://localhost:8080
```

차 띄우는 명령 (다른 터미널, 모델까지 볼 때):

```bash
export ROS_DOMAIN_ID=2
ros2 launch bringup race.launch.py profile:=safe use_model:=true model_dir:=models/current
```

<details>
<summary>VS Code 에서 화면 띄우기 (Remote-SSH, 포트 전달)</summary>

1. VS Code 왼쪽 아래 `><` 버튼 → **Remote-SSH: Connect to Host** → Jetson 에 접속한다.
2. VS Code 터미널(Ctrl+`)에서 위 `lane_viewer.py` 명령을 실행한다.
3. VS Code 가 8080 포트를 자동으로 노트북에 연결한다 (아래 **포트** 탭에 8080 이 보인다).
   안 보이면 포트 탭 → **포트 전달** → `8080` 입력.
4. **Ctrl+Shift+P** → `Simple Browser: Show` → `http://localhost:8080` 입력.

같은 Wi-Fi 의 노트북·휴대폰 브라우저에서 `http://<Jetson IP>:8080` 으로 봐도 된다.
Jetson IP 는 `hostname -I` 로 확인한다.

모니터가 Jetson 에 연결돼 있으면 (캘리브레이션 때처럼) 영상만 바로 볼 수도 있다:

```bash
export ROS_DOMAIN_ID=2
ros2 run rqt_image_view rqt_image_view /flir_camera/image_raw
```

</details>

## 2. 녹화한 bag 으로 보기 (노트북, ROS 없이)

bag 을 차량과 같은 순서(BEV → 고전 검출 → 모델 → 경로 선택)로 다시 돌린다. 실차에서 무슨 일이 있었는지 되짚을 때 쓴다.
bag 안의 `config/safe.yaml` 과 `config/ost.yaml` 을 그대로 쓴다.

```bash
python -m pip install opencv-python-headless pyyaml rosbags onnxruntime   # 처음 한 번
python tools/lane_viewer/lane_viewer.py --bag bags/1201_2023 --model models/current --loop
```

그다음 VS Code 에서 **Ctrl+Shift+P** → `Simple Browser: Show` → `http://localhost:8080`.

| 옵션 | 뜻 |
| --- | --- |
| `--bag` | rosbag 폴더. 없으면 실차 모드 |
| `--model` | bag 모드에서 돌릴 `model.onnx`, `meta.json` 폴더. 없으면 고전 검출만 |
| `--loop` | bag 을 반복 재생 |
| `--speed 0.5` | 느리게 재생 |
| `--fps 5` | 화면 갱신 횟수. Jetson 이 버거우면 줄인다 |
| `--port 8081` | 8080 을 다른 프로그램이 쓰고 있을 때 |

주의

- bag 모드는 현재 체크아웃한 브랜치의 `lane.py` 를 쓴다. `lane_waypoints` 가 비어 있는 브랜치면 `classic: NONE lines=n/a` 로 나온다.
  차량과 똑같이 보려면 차에 올린 브랜치(main)에서 실행한다.
- 모델의 하늘색 점은 차선이 없는 화면에서도 나온다. 모델은 신뢰도를 내지 않는다.
  하늘색 점이 있다고 해서 모델이 차선을 본 것은 아니다.
