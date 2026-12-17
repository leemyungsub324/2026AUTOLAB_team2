# 문서 지도

레포의 문서가 어디에 있고 언제 보는지 한 줄씩 적는다. 새 문서를 만들면 여기에 한 줄 추가한다.

## 자주 보는 것 (레포 루트)

| 문서 | 언제 보나 |
| --- | --- |
| [README.md](../README.md) | 처음. 최종 결과, 구조, 어디를 볼지 |
| [FULLSTACK.md](../FULLSTACK.md) | 실차를 띄워 달릴 때. 구동, 상태 확인, 녹화, 문제 해결 |
| [SIM_STACK.md](../SIM_STACK.md) | 차 없이 시뮬레이터로 우리 노드를 시험할 때 |
| [MS_STACK.md](../MS_STACK.md) | 주행 당일 복사해서 쓰는 명령 모음 (git 받기, 실행, 상태 화면, 녹화, 분석) |
| [AGENTS.md](../AGENTS.md) | 코드·문서 규칙 (core 순수 함수, 숫자는 yaml, 토픽 약속, 토글). AI 도구(Codex, Claude Code)가 읽는 안내 |
| [CLAUDE.md](../CLAUDE.md) | Claude Code 전용. AGENTS.md 를 불러오고 `/check` 같은 Claude 기능만 적는다 |
| [resources/](../resources/README.md) | 발표 자료(PDF), 차량 사진, 3D 모델(STL) 같은 코드 밖의 결과물 |
| [resources/cad/](../resources/cad/README.md) | 3D 출력 부품을 뽑거나 조립할 때. 부품 목록, 조립 순서, 출력 방향 |
| [LICENSE](../LICENSE) | MIT 라이선스, 팀원 4명 |
| 패키지·도구 README | 그 폴더의 코드를 고칠 때. `src/*/README.md`, `tools/*/README.md`, `training/README.md`, `data/samples/README.md` |

## docs/ (결과와 약속)

| 문서 | 내용 |
| --- | --- |
| [interfaces.md](interfaces.md) | 토픽 이름, 메시지, 좌표·부호 약속, AEB·RECOVER 약속. **바꾸려면 코드보다 먼저 고친다** |
| [hardware.md](hardware.md) | 센서 장착 치수의 출처와 파라미터. `mount.yaml` 과 같이 고친다 |
| [car_bringup.md](car_bringup.md) | 차를 처음 올릴 때의 체크리스트와 측정값 (고정 IP, VESC, LiDAR 방향, 게인) |
| [final_2026-12-17.md](final_2026-12-17.md) | **최종 시연 결과(44초, 43초, 전체 1등)와 확정된 값**, 12/11~12/17 변경, 남긴 것 |
| [mission_plan.md](mission_plan.md) | 최종 미션 전략, 점수, 역할 분배, 일정과 목표별 결과 |
| [changes_1210.md](changes_1210.md) | 12/10 총괄 변경 정리 (4c7308d ~ f6ad3a7). 그 뒤 변경은 final_2026-12-17.md |

## docs/setup/ (작업 환경 설정)

| 문서 | 내용 |
| --- | --- |
| [vscode_ubuntu.md](setup/vscode_ubuntu.md) | Ubuntu 노트북 VS Code 로 젯슨에 접속, 비밀번호 없이 git push |
| [vscode_wsl.md](setup/vscode_wsl.md) | Windows + WSL 에서 같은 것 |

## docs/archive/ (지난 계획과 기록)

다 끝난 일이라 고치지 않는다. 주차별 할 일(예전 `TODO/`)도 모두 여기 있다. 그때 무엇을 왜 했는지 찾을 때 본다.

| 문서 | 내용 |
| --- | --- |
| [plan_2026-11-08.md](archive/plan_2026-11-08.md) | 처음 프로젝트 계획서 (11/8) |
| [261119_todo.md](archive/261119_todo.md) | 11/19 첫 구동 할 일 |
| [week12_CAMERA.md](archive/week12_CAMERA.md) | 12주차 카메라: 녹화 → BEV·라벨 → 학습 → 차에서 모델 실행 (처음 하는 사람의 단계별 안내) |
| [week12_LIDAR.md](archive/week12_LIDAR.md) | 12주차 라이다: wall/gap 계획, f1tenth_gym 시뮬 (맵·장애물 만들기 4절) |
| [week12_MOTOR_CONTROL.md](archive/week12_MOTOR_CONTROL.md) | 12주차 모터·컨트롤: VESC Tool, 서보 센터, ERPM 게인 (서보 오프셋 방법 3절) |
| [week13_CONTROL.md](archive/week13_CONTROL.md) | 13주차 컨트롤: 직진, 스톨, 속도, lookahead (odom 부호 1절) |
| [week13_rosbag.md](archive/week13_rosbag.md) | 13주차 rosbag 재생, 확인, 프레임 추출 |
| [control_test_report_2026-11-30.md](archive/control_test_report_2026-11-30.md) | 11/26~12/1 차량 제어 실험 결과. 링크된 CSV 는 커밋하지 않는 `bags/` 에 있다 |
| [week14_CAMERA_old.md](archive/week14_CAMERA_old.md) | 14주차 카메라: 직각 코너 해결, 모델 waypoint 다듬기 (12/10 에 week15_PLANNING 으로 바꿈) |
| [week14_LIDAR_old.md](archive/week14_LIDAR_old.md) | 14주차 라이다: 시뮬 결과 정리, 실차 검증, 개선 후보 (12/10 에 week15_PLANNING 으로 바꿈) |
| [week14_CONTROL_old.md](archive/week14_CONTROL_old.md) | 14주차 컨트롤: 피니언, odom 거리, 원돌이 조향, VESC 저속, 속도 PID 설명(5절), 후진 |
| [week15_CONTROL_MS_old.md](archive/week15_CONTROL_MS_old.md) | 12/8 odom 거리·원돌이·직진 치우침 결과 (게인 그대로), 1.5 m/s 드드득 분석 |
| [week15_CONTROL_SW_old.md](archive/week15_CONTROL_SW_old.md) | 컨트롤 증상별 할 일 (구동계 미끄러짐, VESC 저속, PID). 12/10 에 week15_CONTROL(PID 하나)로 줄임 |
| [week15_PLANNING.md](archive/week15_PLANNING.md) | 15주차 라이다·카메라 공동: planning 강건화 (LANE 진동, GAP 감속, v_plan 깜빡임, 코너 2, CCW 덕트 입구) |
| [week15_CONTROL.md](archive/week15_CONTROL.md) | 15주차 컨트롤: VESC 속도 PID. 확정값은 final_2026-12-17.md |
