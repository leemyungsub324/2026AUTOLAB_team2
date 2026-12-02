# 테스트 샘플

rosbag에서 뽑은 작은 스캔과 이미지다. pytest에서 쓰고, 레포에 커밋한다. rosbag 원본은 커밋하지 않는다.

```bash
python3 scripts/extract_samples.py bags/lap1 --every 20 --max 30
```

**ROS 도메인**: 샘플 추출은 bag 파일만 읽으므로 도메인과 상관없다. 기록은 `scripts/record_bag.sh` 가 도메인 2로 맞춘다. bag을 우리 노드에 다시 넣어 볼 때는 도메인을 맞춘다. 센서 토픽만 재생해야 기록된 `/drive` 가 차로 나가지 않는다.

```bash
export ROS_DOMAIN_ID=2
ros2 bag play bags/lap1 --topics /scan /flir_camera/image_raw /odom
```

| 파일 | 형식 | 읽는 법 |
| --- | --- | --- |
| `<bag>/scan_0000.npy` | (N, 2) 배열, 각 행은 [거리 m, 각도 rad] | `ranges, angles = np.load(path).T` |
| `<bag>/image_0000.png` | 카메라 원본을 BGR 로 바꾼 것 (BEV 가 아니다) | `img = cv2.imread(path)` |

기본값은 `/scan_filtered` 를 저장하므로 스캔은 REP-103 좌표이고 무효 빔은 NaN이다.

`sim_autolab/` 은 rosbag 이 아니라 f1sim_ms autolab 시뮬에서 `/scan_filtered` 한 장을 바로 저장한 것이다. 형식은 같다.

| 파일 | 상황 |
| --- | --- |
| `sim_autolab/scan_kink_stuck.npy` | 2026-12-02, (5.30, 1.31) 101°. 오른쪽 덕트 통로의 왼쪽 꺾임에서 바깥 덕트에 붙어 AEB 로 멈추고 풀리지 않았다 (앞 0.58 m). `test_recover.py` |
| `sim_autolab/scan_kink_approach.npy` | 같은 꺾임 0.9 m 앞, (5.19, 0.46) 73°. 예전 wall 계획(정면 목표점)으로 다가가던 순간. ROS 없는 하네스(`tools/sim_check`)에서 저장. `test_wall.py` |

아직 실제 트랙 데이터가 없어서 지금 테스트는 `perception/core/synth.py` 의 가짜 스캔을 쓴다.
