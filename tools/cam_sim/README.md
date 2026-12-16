# cam_sim: 카메라 파라미터 시뮬레이터

녹화한 카메라 프레임에 노출 배율, HSV 범위, 최소 픽셀, 카메라 pitch·높이, BEV 범위를 바꿔 적용해 보고,
노란 테이프 검출과 waypoint, 조향각이 어떻게 달라지는지 브라우저에서 비교한다.
`perception/core/lane.py` 의 `lane_waypoints` 와 `pure_pursuit` 를 JavaScript 로 옮겼고,
같은 프레임에서 Python 코드와 같은 waypoint 가 나오는 것을 확인했다 (12/10 bag 프레임 6장).

| 파일 | 내용 |
| --- | --- |
| `index.html` | 화면과 설명 |
| `sim.js` | 차선 검출, waypoint, pure pursuit, 주행 시뮬레이션 |
| `cam.js` | 카메라 보정(`ost.yaml`)과 BEV 변환 |
| `extract_frames.py` | bag 에서 프레임을 뽑아 `cam_<이름>.json` 으로 만든다 |

## 실행

프레임 파일(`cam_1721.json` 약 9.5 MB, `cam_1724.json` 약 19.7 MB)은 커진 파일이라 커밋하지 않는다 (규칙 7).
bag 에서 직접 만든다. 아래 두 줄은 레포 루트에서 실행하고, 1210_1721 · 1210_1724 bag 폴더가 필요하다.

```bash
PYTHONNOUSERSITE=1 python3 tools/cam_sim/extract_frames.py ~/bags/1210_1721 4 1721
PYTHONNOUSERSITE=1 python3 tools/cam_sim/extract_frames.py ~/bags/1210_1724 4 1724
python3 -m http.server 8000 --directory tools/cam_sim
```

앞의 두 줄은 bag 에서 프레임을 뽑아 `tools/cam_sim/` 에 JSON 으로 저장하고, 마지막 줄은 이 폴더를 웹 서버로 띄운다.
그다음 브라우저에서 `http://localhost:8000` 을 연다. 다른 bag 을 쓰려면 `index.html` 의 bag 선택 목록에 같은 이름을 더한다.

<details>
<summary>알아 둘 것</summary>

- 테이프가 V 범위를 통과하는 비율은 1724 bag 에서 잰 바닥별 V 분포와 노출 배율로 계산한다. H·S 범위, 그림자, 반사, 모션 블러는 반영하지 않으므로 그 효과는 실제 프레임 화면에서 본다.
- 위에서 내려다보는 주행 시뮬레이션의 트랙 모양은 가정이다.
- 카메라 파라미터는 코드에 복사해 둔 값이다. `ost.yaml` 이나 `lane_detector` 값이 바뀌면 `sim.js`, `cam.js` 의 값도 맞춘다.

</details>
