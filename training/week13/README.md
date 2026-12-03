# 11/24 녹화: 7점 자동 라벨 → ResNet-18 → ONNX

11/24 녹화의 **기존 실험을 재현하는 오프라인 코드**다. 학습 모델은 BEV 한 장에서
목표점 7개의 좌표를 직접 예측한다. 픽셀별 차선 마스크를 출력하는 모델은 아니다.
차량의 ROS 노드와 `src/`는 변경하지 않는다.

**현재 모델은 실차 주행용으로 검증되지 않았다.** 직선 위주 검증은 개선됐지만
편향 영상의 자동 라벨 대비 평균 좌표 오차는 v2에서도 약 40cm다.
Jetson 배포·TensorRT 엔진 생성·실차 주행은 하지 않았다.

## 포함한 코드

| 파일 | 역할 |
| --- | --- |
| `relabel_week13.py` | 제공된 raw/output ZIP에서 최신 거리의 자동 라벨·부분 마스크·검산 자료 생성 |
| `label_geometry/` | 위 라벨을 만들 때 사용한 순수 NumPy/OpenCV 기하 함수 스냅샷 |
| `build_review.py`, `review_template.html` | 원본/BEV/목표점을 보며 승인·제외·보류하는 로컬 검수 화면 |
| `export_week13_review.py` | 올바른 버전의 승인 기록 중 문서 선정 구간만 별도 추출 |
| `verify_dataset.py` | 라벨 형식·부분 마스크·원본 BEV 해시 확인 |
| `train_resnet18_week13.py` | ResNet-18 구조 및 v1 학습·평가·ONNX 내보내기 |
| `train_resnet18_masked_v2.py` | 부분 라벨 손실·좌우 반전·조명 변화로 v2 학습 |
| `download_resnet18.py` | 공식 ImageNet 초기 가중치 다운로드와 SHA256 검사 |
| `predict_resnet18_week13.py` | BEV 한 장의 ONNX 예측을 JSON으로 저장. 차량 명령 없음 |
| `results/` | 이미 실행한 v1/v2 실험의 작은 설정·평가 JSON과 결과 설명 |

`label_geometry`는 이 녹화의 재현용 구현이다. 차량용 `perception.core`를
구현·교체한 것이 아니며 주행 코드와의 최종 통합은 별도 작업이다.
수업 자료에서 참고한 코드의 라이선스는 `label_geometry/IRCV_LICENSE.txt`에 보존했다.

## 1. 환경 준비

아래 명령은 저장소 루트에서 실행한다. ROS를 실행할 필요가 없다.
학습은 PC에서 수행한다. 이 의존성 파일은 Jetson용 PyTorch/TensorRT 설치 안내가 아니다.

```bash
python -m venv .venv-camera7
```

Ubuntu/WSL:

```bash
source .venv-camera7/bin/activate
```

Windows PowerShell:

```powershell
.venv-camera7\Scripts\Activate.ps1
```

라벨 생성만 할 때:

```bash
python -m pip install -r training/week13/requirements-data.txt
```

학습·평가까지 할 때:

```bash
python -m pip install -r training/week13/requirements-train.txt
```

아래 `data/`와 `runs/`는 이 디렉터리의 `.gitignore`로 제외한다.
입력 ZIP·이미지·가중치·ONNX는 GitHub에 포함하지 않았다. 팀 공유 파일을 별도로 받는다.

## 2. 라벨 생성 및 검수

`261124_rosbag_raw.zip`, `261124_rosbag_output.zip`을
`training/week13/data/`에 둔다. 이미 `261124_week13_labels_v2`를 받았다면 생성은 생략한다.

```bash
python training/week13/relabel_week13.py --raw-zip training/week13/data/261124_rosbag_raw.zip --output-zip training/week13/data/261124_rosbag_output.zip --out training/week13/data/261124_week13_labels_v2
python training/week13/build_review.py --root training/week13/data/261124_week13_labels_v2
python training/week13/verify_dataset.py --root training/week13/data/261124_week13_labels_v2 --source-zip training/week13/data/261124_rosbag_output.zip
```

출력 폴더는 새 이름이어야 한다. 원본 ZIP을 변경하지 않고 제공 BEV PNG 바이트를 보존한다.
`review.html`을 열어 검수한 후 `새 검수 CSV 저장`으로 승인 기록을 내보낸다.

```bash
python training/week13/export_week13_review.py --root training/week13/data/261124_week13_labels_v2 --decisions review_decisions_week13.csv --out training/week13/data/reviewed_selected
```

이 명령은 **완전한 7점 라벨의 승인된 선정 구간만** 내보낸다. 부분 라벨을 승인하거나
새 검증 구간을 자동으로 추가하는 기능은 아니다. 내보낸 작은 폴더를 아래 재현 학습의
`--data-root`로 바로 넣으면 안 된다. 재현 학습은 `summary.json`, `all_valid/`, `dataset/`,
`partial/` 전체 구조를 사용하며, 당시의 미검수 자동 라벨을 사용한 실험이다.
새로 검토한 라벨로 학습하려면 선정 목록과 검토 상태를 반영하는 데이터 연결을 추가해야 한다.

### 라벨 규격과 기하 설정

- 버전: `week13-1.00-2.50-v2`
- CSV: `bag,frame,t,x1,y1,...,x7,y7,num_lines`
- 부분 CSV: 위 열에 `valid_1`~`valid_7` 추가. 안 보이는 좌표는 빈 값, 마스크는 0.
- 거리: `[1.0,1.25,1.5,1.75,2.0,2.25,2.5]`m
- 중심선의 후륜축 최근접점부터 호길이로 선정, x 전방/y 좌측, 단위 m
- BEV: 높이 380 × 너비 300, 1cm/픽셀, x=0.2~4.0m/y=-1.5~1.5m
- 녹화별 재현 설정: pitch 6.45도, 높이 0.221m, camera x 0.236m, 테이프 간격 1.25m

1.25m는 사용자 확인값이다. 나머지 장착값과 내부 보정의 실제 적합성은 별도 확인이 필요하다.
이 값들을 현재 차량의 `safe.yaml`에 자동 설치하지 않는다. 새로운 녹화에 재사용하려면
실측값·보정·구간 설정을 먼저 바꿔야 한다.

## 3. v2 재현 학습

```bash
python training/week13/download_resnet18.py
python training/week13/train_resnet18_masked_v2.py --data-root training/week13/data/261124_week13_labels_v2 --pretrained training/week13/pretrained/resnet18-f37072fd.pth --out training/week13/runs/resnet18_v2 --epochs 24
```

v2는 CPU 실행을 명시한 실험이다. 초기 가중치는 공식 ImageNet ResNet-18이며
torchvision 패키지 없이 같은 구조를 정의해 엄격하게 로드한다.

- 학습: 2058의 완전 라벨 64장 + 9~30초 부분 라벨 69장 = 133장
- 손실: 유효 좌표만 사용. 좌우 오차 가중치 2. 한 선 추정 라벨 가중치 0.35.
- 좌우 반전: 실제 픽셀 중심 규칙 `u'=299-u`와 목표점 y 부호 반전
- 밝기·대비·gamma 변화. 새 출력층 학습 후 마지막 ResNet 블록 미세조정.
- 대체 검증: 2123 주행 15~23초 22장. 정지 보정 0~14초 제외.
- 부분 평가: 2124의 6~20초 64장, 유효한 189점만 평가.
- 이웃 프레임을 무작위로 학습/검증에 나누지 않으며 이미지 해시 중복을 검사한다.

구간은 **이 녹화의 재현용으로 고정**돼 있다. 새 bag을 이 이름으로 바꾸어 넣지 않는다.
2124는 v1에서도 평가한 영상이므로 v2의 새로운 독립 테스트가 아니다.
최적 epoch를 고른 2123 점수 역시 최종 독립 테스트 점수가 아니다.

v1 비교 실험:

```bash
python training/week13/train_resnet18_week13.py --data-root training/week13/data/261124_week13_labels_v2 --pretrained training/week13/pretrained/resnet18-f37072fd.pth --out training/week13/runs/resnet18_v1 --epochs 36 --warmup 10 --threads 4
```

## 4. 결과물과 오프라인 예측

학습 후 `best.pt`, `config.json`, `history.json`, `metrics.json`, split CSV,
`model/model.onnx`, `model/meta.json`, 예측 미리보기를 만든다.
ONNX 검사 및 대체 검증 22장에서 PyTorch/ONNX 일치 검사를 수행한다.

```bash
python training/week13/predict_resnet18_week13.py --model-dir training/week13/runs/resnet18_v2/model --bev training/week13/data/261124_week13_labels_v2/all_valid/bev/1124_2123_000440.png --output-json training/week13/runs/prediction.json
```

입력 `bev`: float32 `[1,3,380,300]`, BGR 0~1. 색 변환과 정규화는 모델 내부에 있다.
출력 `waypoints`: `[1,14]` = `[x1,y1,...,x7,y7]`, `norm_m=1.0`。
원본 카메라 영상을 단순 크기 변경해서 넣지 않는다. 같은 보정/IPM의 BEV가 필요하다.
모델은 7점을 항상 출력하며 신뢰도/유효성 마스크는 추가 출력하지 않는다.
ONNX 파일을 만들었다는 것이 TensorRT 변환이나 실제 주행을 검증했다는 뜻은 아니다.

## 5. 실행 결과와 남은 일

이미 실행한 수치와 한계는 [RESULTS.md](RESULTS.md) 및 `results/*.json`을 본다.
12/01 녹화의 검수 라벨로 학습한 ResNet-18 v3와 U-Net v1은 [RESULTS_1201.md](RESULTS_1201.md)를 본다.
기록된 v2 실행은 14 epoch에서 조기 종료했고 대체 검증 최적값인 1 epoch를 선택했다.
수치는 자동 라벨과의 차이이며 실측 주행 오차가 아니다.

다음 작업은 실제 장착·보정 확인, 좌우 편향 복귀/좌우 커브 수동 주행 추가 녹화,
라벨 검토, 새 bag의 독립 평가, 이후 Jetson 통합과 실차 검증 순이다.

테스트:

```bash
python -m pytest training/week13/tests -q
```

ROS 환경의 pytest 플러그인이 간섭하면 앞에 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`을 설정한다.
v1/v2 실험 환경은 Python 3.12, PyTorch 2.15.0+cpu, NumPy 2.5.5,
OpenCV 5.1.0, ONNX 1.23.2, ONNX Runtime 1.32.0이었다. 다른 환경에서는 오차와 속도가 달라질 수 있다.
