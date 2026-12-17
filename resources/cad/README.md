# cad — 3D 출력 부품 (STL)

차에 단 미들섀시, 카메라 마운트, WiFi 안테나 마운트의 출력용 파일이다. 단위는 전부 mm 이고, 슬라이서에 100 % 배율로 넣으면 된다.

## 무엇을 출력하나

| 부품 | 파일 | 크기 (mm) | 개수 |
| --- | --- | --- | --- |
| 미들섀시 판 | [auto_lab_chassies_vertical_1209_logo.stl](auto_lab_chassies_vertical_1209_logo.stl) | 220 × 180 × 4 (판 3 + 글자·로고 1) | 1 |
| 카메라 타워 | [auto_lab_camera_mount_1209.stl](auto_lab_camera_mount_1209.stl) | 36 × 56 × 103.6 | 1 |
| 카메라 크래들 **6° (기본)** | [auto_lab_camera_cradle_print_pitch6deg.stl](auto_lab_camera_cradle_print_pitch6deg.stl) | 35.8 × 32 × 21.5 | 셋 중 1 |
| 카메라 크래들 3° | [auto_lab_camera_cradle_print_pitch3deg.stl](auto_lab_camera_cradle_print_pitch3deg.stl) | 35.6 × 32 × 20.0 | |
| 카메라 크래들 0° | [auto_lab_camera_cradle_print_pitch0deg.stl](auto_lab_camera_cradle_print_pitch0deg.stl) | 35.4 × 32 × 18.3 | |
| WiFi 안테나 마운트 | [wifi_mount/](wifi_mount/) 의 7종 | a3 는 67 × 40 × 3, 나머지는 [아래](#wifi-안테나-마운트) | 1 (실차는 **a3**) |

`1209` 는 12/9 에 고친 최종본이라는 뜻이다. 날짜가 없는 크래들은 11/17 에 만든 것을 그대로 쓴다.

## 조립

실차에 단 모습이다. 주황색이 이 폴더의 부품이다 (크래들은 흰색으로 뽑았다).

| 앞에서 | 위에서 (위쪽이 차 앞) |
| --- | --- |
| <img src="../photos/final_car_front_2026-12-17.jpg" alt="최종 차량을 앞에서 본 사진" width="420"> | <img src="../photos/final_car_top_2026-12-17.jpg" alt="최종 차량을 위에서 본 사진" width="300"> |

![미들섀시, 카메라 타워, 크래들 조립도와 분해도](figures/chassis_camera_assembly.png)

1. **판 ↔ 타워**: 타워 밑판(36 × 56)을 판 윗면의 얕은 홈(깊이 0.4)에 앉히고 M3 볼트·너트 4개로 조인다. 구멍 간격은 24 × 44 다.
2. **타워 ↔ 크래들**: 크래들의 혀(폭 9.9)를 타워 귀 사이(폭 10.0)에 끼우고, 옆에서 M3 볼트·너트 2개로 조인다. 구멍 간격은 8 이다.
3. **크래들 ↔ 카메라**: FLIR Blackfly S 바닥에 앞쪽 M3 2개(간격 20), 뒤쪽 M2 2개(간격 12)를 크래들 아래에서 끼운다. 카메라 나사산이 얕으니(M3 2.8, M2 2.5) 긴 나사를 쓰지 않는다.
4. **판 ↔ LiDAR**: YDLIDAR TEA 를 판 앞쪽 좌석에 M3 4개로 단다. 구멍 간격은 44 × 44 다. 케이블은 차 뒤쪽으로 뺀다.
5. **판 ↔ Jetson, VESC**: Jetson Orin Nano 는 판 가운데에 스탠드오프로 띄워 달고, VESC 6 MK VI 는 판 뒤쪽 좌석에 단다. VESC 양옆의 네모난 창으로 모터선과 전원선이 지나간다.
6. **판 ↔ 차체**: 판 둘레의 M3 구멍 6개에 스탠드오프를 세워 메인 섀시 위에 얹는다.

### 크래들 각도

각도는 카메라가 앞으로 숙이는 정도다. 세 파일은 타워에 끼우는 혀와 볼트 구멍이 같아서 크래들만 바꿔 끼우면 된다. 실차는 **6°** 를 쓴다. 3° 와 0° 는 범퍼가 가까운 지면을 가린다 (이유: [hardware.md](../../docs/hardware.md#카메라-각도-결정-2026-11-24)).

각도를 바꾸면 [mount.yaml](../../src/bringup/config/mount.yaml) 의 `camera_on_plate.pitch` 와 `safe.yaml` 의 `cam_pitch_deg` 를 고치고, 카메라 pitch 와 높이를 다시 추정한다.

## WiFi 안테나 마운트

SMA-IPX 케이블의 안테나 두 개를 차에 고정하는 브래킷이다. **실차에는 a3 를 달았다.** 미들섀시 판이 아니라 뒷축 서스펜션 마운트에 있는 간격 32 의 나사 자리에 M3 2개로 고정하고, 안테나는 차 뒤쪽에 세운다. 나머지 6종은 안테나 위치와 높이를 바꾼 후보다.

![WiFi 안테나 마운트 7종 비교](figures/wifi_mount_variants.png)

| 파일 (`wifi_mount_` 생략) | 모양 | l | s | h | 언제 쓰나 |
| --- | --- | --- | --- | --- | --- |
| [a1_flat_l12_s16](wifi_mount/wifi_mount_a1_flat_l12_s16.stl) | 평판 | 12 | 16 | – | 가장 작다 |
| [a2_flat_l20_s32](wifi_mount/wifi_mount_a2_flat_l20_s32.stl) | 평판 | 20 | 32 | – | 안테나를 조금 더 벌릴 때 |
| [a3_flat_l30_s56_wide](wifi_mount/wifi_mount_a3_flat_l30_s56_wide.stl) | 넓은 평판 | 30 | 56 | – | **실차 장착.** 안테나 간격이 가장 넓다. 가운데에 무게를 줄이는 구멍 |
| [b1_raised_h15_l22_s24](wifi_mount/wifi_mount_b1_raised_h15_l22_s24.stl) | 단차형 | 22 | 24 | 15 | 윗판 밑에 너트와 케이블이 지나갈 공간이 필요할 때 |
| [b2_raised_h25_l25_s32](wifi_mount/wifi_mount_b2_raised_h25_l25_s32.stl) | 단차형 | 25 | 32 | 25 | b1 보다 높게 |
| [c1_lwall_h12_s24](wifi_mount/wifi_mount_c1_lwall_h12_s24.stl) | L자 벽 | – | 24 | 12 | 안테나를 수평으로 꽂을 때 |
| [c2_lwall_h25_s32](wifi_mount/wifi_mount_c2_lwall_h25_s32.stl) | L자 벽 | – | 32 | 25 | c1 보다 높게 |

- `l` 나사 줄에서 안테나 구멍까지 거리, `s` 안테나 구멍 간격, `h` 바닥에서 윗판 밑면까지(b) 또는 안테나 구멍 중심까지(c) 높이.
- 공통: M3 구멍 Ø3.4 두 개(간격 32), 안테나 구멍 Ø7.0 두 개, 판 두께 3.
- 미들섀시 판에는 간격이 32 인 구멍 쌍이 없다. 다는 곳은 뒷축 서스펜션 마운트다.
- 평판(a)은 안테나 구멍 아래로 SMA 몸체가 내려간다. 실차처럼 안테나 구멍이 서스펜션 마운트 뒤로 나가게 단다.
- 안테나가 LiDAR 시야(앞쪽 300°)에 들어가면 스캔에 기둥처럼 찍힌다. LiDAR 뒤쪽에 단다.

## 출력 방향

| 부품 | 베드에 닿는 면 |
| --- | --- |
| 미들섀시 판 | 글자·로고 반대쪽. 베드가 220 × 180 이상이어야 한다 |
| 카메라 타워 | 밑판 |
| 크래들 | 카메라가 앉는 면. 파일이 이미 이 방향(혀가 위)이다 |
| WiFi 평판(a), L자 벽(c) | 바닥면. 서포트가 필요 없다 |
| WiFi 단차형(b) | 옆면으로 눕히면 서포트가 거의 필요 없다 (가운데 작은 리브만 뜬다) |

<details><summary>판의 구멍 위치와 11/16 도면에서 달라진 점</summary>

좌표는 STL 에서 잰 값이다. +x 가 차 앞, +y 가 왼쪽, z = 0 이 판 윗면이다.

| 자리 | 구멍 중심 (x, y) | 지름 |
| --- | --- | --- |
| LiDAR 좌석 | (49.5, ±22), (93.5, ±22) | 3.6 |
| 카메라 타워 | (11, ±22), (35, ±22) | 3.6 |
| Jetson Orin Nano (스탠드오프) | (−46.5, ±46), (11.5, ±46) | 3.2 |
| VESC 6 MK VI 좌석 (70.5 × 74.6) | (−103.1, ±33.8), (−64.1, ±33.8) | 5.8 |
| 메인 섀시 고정 (스탠드오프) | (−89, ±83), (−2, ±83), (85.5, ±34.5) | 3.6 |

[hardware.md](../../docs/hardware.md) 와 `mount.yaml` 의 도면 값은 11/16 조립 도면(`auto_lab_assembly.step`)에서 읽은 것이라, 이 폴더의 12/9 판과 조금 다르다.

| 항목 | 11/16 도면 | 12/9 STL |
| --- | --- | --- |
| 판 길이 (x) | 208 (−108 ~ +100) | 220 (−120 ~ +100) |
| LiDAR 좌석 중심 x | 70 | 71.5 |
| 카메라 타워 중심 x | 21 | 23 |

</details>

## 원본

미들섀시 판과 카메라 타워는 CATIA 로 설계했다. 원본(`.CATPart`)과 조립 도면(`.step`)은 커서 커밋하지 않는다. 모양을 고칠 때는 STL 이 아니라 원본을 고치고 다시 내보낸다.

WiFi 마운트 파일 이름은 [이름 규칙](../README.md)에 맞춰 소문자로 바꿨다 (`wifi_mount_A1_flat_L12_S16.stl` → `wifi_mount_a1_flat_l12_s16.stl`).
