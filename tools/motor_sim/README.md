# tools/motor_sim

모터(kV)와 기어비를 바꿨을 때 차의 최고 속도, 최대 가속도, 3바퀴 시간이 어떻게 달라지는지 계산하는 도구다. 모터 선택(Proposal)의 근거와 `safe.yaml`, `fast.yaml` 의 속도·가속 한계를 정하는 데 쓴다.

ROS 패키지가 아니다. 노드도 없고 Python 과 numpy 만 있으면 돈다.

## 폴더 구성

```text
tools/motor_sim/
├── vehicle.yaml        입력값: 배터리 전압, 전류 제한, 무게, 바퀴 반지름, 모터 상수, 기어비 후보
├── limits.py           모터 상수 → v_max, a_max  (담당: 하드웨어·컨트롤)
├── lap.py              점질량 랩타임 계산 (구현 완료)
├── compare.py          모터 × 기어비 표를 마크다운으로 출력
└── test_motor_sim.py   테스트
```

## 계산 흐름

```text
vehicle.yaml ──→ limits.py: v_max(모터, 기어비), a_max(모터, 기어비)
                        │
                        ▼
                 lap.py: 트랙 구간별 속도 상한 → 가속·제동 한계 안의 속도 분포 → 3바퀴 시간
                        │
                        ▼
                 compare.py: 모터 × 기어비 조합마다 (v_max, a_max, 시간) 표
```

## 실행

레포 루트에서 실행한다.

```bash
python3 tools/motor_sim/compare.py           # 비교표 출력
python3 -m pytest tools/motor_sim            # 테스트
```

최종 버전에서도 `limits.py` 의 `v_max`, `a_max` 는 stub 이다 (fast 의 한계는 실차 bag 으로 정했다). stub 이면 `compare.py` 는 표 대신 "아직 구현되지 않은 함수가 있습니다" 를 출력한다. 구현 방법은 함수의 docstring 에 있다 (ECAD 3주차 식).

## 값 바꾸기

`vehicle.yaml` 에서 "실측" 이라고 적힌 값(전류 제한, 무게, 바퀴 반지름, 기어비)과 모터 상수 `k_e`, `k_t` 를 차와 ECAD 실험 결과로 바꾼다. 지금 모터 상수는 kV 표기값으로 계산한 이론값이다.
