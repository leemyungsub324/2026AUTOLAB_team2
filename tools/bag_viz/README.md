# tools/bag_viz

rosbag 하나를 파일 하나(`.viz.json.gz`)로 바꿔서 **2조 주행 로그 뷰어**(Claude 아티팩트)에 넣어 보는 도구다.
ROS 패키지가 아니다. bag 파일만 읽으므로 `ROS_DOMAIN_ID` 와 상관없다.

뷰어: https://claude.ai/artifact/MTj75zC5V4AdgWNDivzDD5 (처음에는 만든 사람만 열 수 있다. 팀원에게는 페이지의 Share 로 공유한다)

## 내보내기

```bash
cd ~/2026AUTOLAB_team2
bash -c 'source install/setup.bash && python3 tools/bag_viz/export_bag.py ~/2026AUTOLAB_bags/1201_2023'
# → ~/2026AUTOLAB_bags/1201_2023/1201_2023.viz.json.gz  (bag 700 MB 기준 약 1 MB, 30초)
```

만든 파일을 뷰어 페이지에 끌어다 놓거나 "bag 파일 열기"로 고른다. 파일은 브라우저 안에서만 읽는다.

| 옵션 | 기본 | 뜻 |
| --- | --- | --- |
| `-o 경로` | `<bag>/<이름>.viz.json.gz` | `.json` 으로 끝나면 압축하지 않는다 |
| `--scan-hz` | 10 | 라이다를 이 주기로 솎는다 (원본 20 Hz. 12/8 에 30 으로 바꿨지만 실제는 계속 20 Hz) |
| `--beam-step` | 1 | 빔을 이 간격으로 솎는다 (1 = 1261개 전부) |
| `--image-every` | 4 | 영상 N 장마다 1장 통계 |
| `--config` | `src/bringup/config` | 리플레이와 차선 재검출에 쓸 safe.yaml 폴더 |
| `--profile` | `fast` | mode_manager 리플레이 프로필. safe.yaml 위에 덮어쓴다 (launch 와 같은 순서). 12/10 전에는 safe 만 썼다 |

<details>
<summary>파일에 담기는 것</summary>

- 라이다 `/scan_filtered` 의 실제 거리 (mm, 0 = 무효 빔)
- `/mode`, `/drive`, `/ackermann_cmd`, `/odom`, VESC IMU 자이로 z, `/lane_state`, 조이스틱 RB·LB
- **지금 체크아웃된 코드**로 mode_manager core 를 다시 돌린 결과: 모드, 멈춘 이유, 벽·장애물 판단, 경로 TTC.
  녹화된 명령을 그대로 넣으므로 바뀐 판단 때문에 차가 다르게 움직이는 효과는 없다.
- 카메라는 영상 없이 통계만: 바닥 포화 비율, 밝기, 테이프 후보 픽셀, 지금 HSV 로 다시 돌린 차선 검출

</details>
