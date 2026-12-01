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

스캔 테스트는 대부분 `perception/core/synth.py` 의 가짜 스캔을 쓴다 (11/24 bag 에 `/scan` 이 없다).

| 폴더 | 내용 | 쓰는 테스트 |
| --- | --- | --- |
| `1124_2058/drive.npz` | 명령 속도와 odom (34초) | `test_drive_stats.py` |
| `1124_bev/*.png` | 11/24 bag 의 BEV 4장 (380 × 300, 1 cm/px). 밝은 바닥, 어두운 바닥, 반사광, 테이프 없음 | `test_tape.py` |

`1124_bev` 는 `~/2026AUTOLAB_bags/output/<bag>/bev/` 에서 골라 복사했다. 이 BEV 는 추정 카메라 값(pitch 6.45°, 높이 0.221 m)으로 만들어져서 두 테이프 간격이 1.2~1.3 m 로 나온다.

2026-12-01 실차 bag 에서 고른 스캔 (`/scan_filtered`, 형식은 위와 같다). 검은 덕트 벽 때문에 빔의 절반 이상이 NaN 이다.

| 파일 | 장면 | 쓰는 테스트 |
| --- | --- | --- |
| `1201_2018/scan_blind.npy` | 39.1초, 덕트 통로. 정면 ±30° 유효 빔 2.4% | `test_aeb.py` (LiDAR blind 판정) |
| `1201_2021/scan_aeb_edge.npy` | 23.3초, 왼쪽 30° 0.5 m 덕트에 AEB 작동 (조향 왼쪽 2.4°) | `test_aeb.py` (경로 TTC) |
