# tools/speed_profile

한 바퀴 경로로 **코스 위치 s 별 속도 상한 v(s)** 를 만들고, 지금 fast.yaml 방식과 랩타임을 비교한다.
계산은 `mode_manager/core/speed_profile.py` (순수 함수, 테스트 `test_speed_profile.py`) 에 있고, 이 폴더는 설계용 스크립트다.
최종 버전(12/17)에도 넣지 않았다. 아래 결과는 12/3 의 설계 기록이다.

```bash
cd ~/2026AUTOLAB_team2
PYTHONNOUSERSITE=1 python3 tools/speed_profile/plan.py ~/2026AUTOLAB_bags/slam/1554_lap1.npz
# → 표 출력, ~/2026AUTOLAB_bags/slam/1554_lap1_profile.png
```

경로는 `tools/slam_test` 의 SLAM 결과(npz) 나 `data/samples/1203_1554/slam_lap1_path.npy` 를 쓴다. 설계값은 `profile.yaml`.

<details>
<summary>속도표 만드는 법</summary>

1. 후진으로 되짚은 부분을 지우고, 0.1 m 간격으로 다시 찍어 1 m 이동평균으로 매끄럽게 한다.
2. 곡률 κ(s) → 코너 한계 `sqrt(a_lat / |κ|)`, 직선 한계 `v_max`.
3. 앞으로 한 번(가속 a_acc), 뒤로 한 번(감속 a_brake) 훑는다. 그래서 코너 **앞에서** 감속이 끝난다.
4. 주행 중에는 지금 s 부터 `preview_m`(측위 앞뒤 오차 0.8 m) 앞까지의 최솟값을 상한으로 쓴다.

반응형(wall/gap/DWA, ttc_cap, AEB)은 그대로 두고, 이 상한을 그 위에 min 으로만 얹는다.

</details>

<details>
<summary>2026-12-03 설계 결과 (1554_lap1 지도, 한 바퀴 26.2 m): 랩타임 비교와 읽는 법</summary>

기준 = 12/3 당시 fast.yaml 방식 (조향 10° 미만 2.5 / 10~20° 1.5 / 20° 이상 1.0 m/s, 차선 구간 1.5 m/s) 에
같은 가속·감속 한계를 건 값: **13.3 s/바퀴**. 실제 반응형은 코너를 본 뒤에야 줄이므로 이것보다 느리다.

| a_lat (m/s²) | v_max 2.5 | v_max 3.5 | v_max 5.0 |
| --- | --- | --- | --- |
| 2.0 | 12.2 s (−8 %) | 11.2 s (−16 %) | 11.1 s (−17 %) |
| 3.0 | 11.2 s (−16 %) | 9.7 s (−27 %) | 9.4 s (−29 %) |
| 4.0 | 10.7 s (−19 %) | 8.8 s (−34 %) | 8.4 s (−37 %) |

읽는 법

- **v_max 를 3.5 넘게 올려도 거의 안 빨라진다.** 가장 긴 직선이 약 4.5 m 라 가속하다 곧 감속한다.
- 효과가 큰 쪽은 **a_lat(코너에서 얼마나 빨리 돌 수 있나)** 이다. 아직 안 쟀다. 바닥 원돌이를 속도를 올려 가며
  미끄러지기 직전 속도 v 와 반경 r 로 `a_lat = v² / r` 을 잰다.
- v_max 2.5 를 그대로 두어도 코너 앞 감속·탈출 가속만으로 8~19 % 줄어든다.
- 이 값들은 "속도표를 완벽히 따라갈 때" 다. 덕트 2.5 m/s 에서 AEB 가 걸린 문제(fast.yaml 주석)는 이것으로 풀리지 않는다.

</details>
