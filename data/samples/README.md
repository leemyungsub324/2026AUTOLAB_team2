# 테스트 샘플

rosbag에서 뽑은 작은 스캔과 이미지다. pytest에서 쓰고, 레포에 커밋한다. rosbag 원본은 커밋하지 않는다.

```bash
python3 scripts/extract_samples.py bags/lap1 --every 20 --max 30
```

| 파일 | 형식 | 읽는 법 |
| --- | --- | --- |
| `<bag>/scan_0000.npy` | (N, 2) 배열, 각 행은 [거리 m, 각도 rad] | `ranges, angles = np.load(path).T` |
| `<bag>/image_0000.png` | 컬러는 BGR, 모노는 흑백 | `img = cv2.imread(path, cv2.IMREAD_UNCHANGED)` |

기본값은 `/scan_filtered` 를 저장하므로 스캔은 REP-103 좌표이고 무효 빔은 NaN이다.

아직 실제 트랙 데이터가 없어서 지금 테스트는 `perception/core/synth.py` 의 가짜 스캔을 쓴다.
