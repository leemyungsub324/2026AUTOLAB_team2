# 2026AUTOLAB_team2 — 자동차공학실험 2조 자율주행

AI 코딩 도구(Claude Code, Codex 등)가 이 레포에서 일할 때 지킬 것. 사람이 읽는 입구는 README.md 다.
Claude Code 는 CLAUDE.md 가 이 파일을 불러오고, Codex 는 이 파일을 바로 읽는다. 규칙은 여기 한 곳에서만 고친다.

## 환경
- 차량: Jetson Orin Nano Super, Ubuntu 22.04, ROS 2 Humble
- 센서: YDLIDAR TEA(이더넷), FLIR BFS-U3-23S3C-C(컬러, USB3, Spinnaker), VESC + 3300 kV 모터
- 레포 루트 = colcon 워크스페이스 루트. 패키지는 src/ 아래.
- ROS 도메인: ROS_DOMAIN_ID=2 (2조). launch 와 scripts/record_bag.sh 는 직접 지정한다. 값은 src/bringup/bringup/domain.py.
- 문서 지도: docs/README.md. 실차 절차: FULLSTACK.md. 시뮬레이터: SIM_STACK.md. 주행 당일 명령 모음: MS_STACK.md.
- **프로젝트 종료, 확정 버전 (2026-12-17)**: 시연 3바퀴 1차 44초, 2차 43초로 전체 1등. 지금 main 이 최종본이다. 요청 없이 파라미터나 알고리즘을 바꾸지 않는다. 결과와 확정된 값: docs/final_2026-12-17.md.
- 전략·계획: docs/mission_plan.md. 치수와 장착: docs/hardware.md. 토픽·부호 약속: docs/interfaces.md.
- 12/10 변경 정리: docs/changes_1210.md. 지난 계획·기록·주차 TODO: docs/archive/ (참고용, 고치지 않는다). TODO/ 폴더는 없앴다. 발표 자료·사진·STL: resources/.

## 빌드·실행
- 터미널마다 먼저: export ROS_DOMAIN_ID=2  (ros2 topic, ros2 run, rviz, 시뮬레이터에 필요)
- 처음 한 번: ./scripts/setup.sh  (외부 드라이버와 의존성 설치, 쉘 설정에 도메인 추가)
- 빌드: ./scripts/build.sh  (= colcon build --base-paths src --symlink-install --packages-skip f1tenth_stack)
- 개발 PC 빌드: ./scripts/build.sh --packages-up-to bringup  (드라이버 제외)
- 환경: source install/setup.bash  (zsh 는 install/setup.zsh. zsh 에서 setup.bash 를 source 하면 msgs 를 못 찾는다)
- 실차: ros2 launch bringup race.launch.py profile:=fast planner:=dwa camera_serial:=25320907
  - 기본값이 profile:=fast planner:=dwa 다 (12/8). safe 는 검증된 대비용이고, 튜닝과 시험은 fast.yaml 기준으로 한다.
  - 최종 조합: course:=ccw (시계 방향이면 cw) use_model:=true model_dir:=models/unet_v1
  - 인자: profile fast|safe|super_fast (super_fast 는 fast 위에 덮어쓰는 최고속 5.0, 시연에 쓰지 않음), planner dwa|wall_gap, course none|cw|ccw, force_mode AUTO|WALL|GAP|LANE, rb_toggle
- 시뮬레이터: ros2 launch bringup stack.launch.py profile:=sim force_mode:=AUTO
- 주행 상태 화면: python3 scripts/live_watch.py. 남은 노드 끄기: ./scripts/stop_stack.sh
- 녹화: ./scripts/record_bag.sh noimage <이름>  (프리셋 camera|lidar|motor|all|noimage)
- 테스트: python3 -m pytest  (ROS 없이 돈다)
- 개발 PC 에서 bag 분석 스크립트(scripts/*_report.py, tools/*)는 앞에 PYTHONNOUSERSITE=1 (사용자 site-packages 의 numpy 2 와 충돌)

## 구조
- bringup: launch(race = drivers + stack), config/safe.yaml(바탕) + fast.yaml(기본 프로필)|sim.yaml(덮어쓰기), super_fast.yaml(fast 위에 한 번 더), course_cw|ccw.yaml(코스 기억), mount.yaml(센서 위치) → static TF
- msgs: LaneState.msg (waypoint 배열), LocalPath.msg (LiDAR 목표점 + clearance)
- perception: scan_filter, lane_detector(영상 → BEV → 고전 waypoint), lane_model(BEV → 모델 waypoint), exposure_node(노출 제어. exposure.launch.py 로 따로 띄울 때만)
- local_planner: 계획만 하고 조향·속도는 정하지 않는다
  - planner:=dwa (기본): dwa_planner(core/dwa.py) + 코스 기억(core/course.py) → /path_dwa, /dwa_state. 두 추종 노드가 /path_dwa 를 따른다
  - planner:=wall_gap: wall_planner, gap_planner → /path_wall, /path_gap
- control: wall_follow, gap_follow (목표점 → pure pursuit/PID + 속도, core/tracking.py), lane_follow (경로 선택 + pure pursuit)
- mode_manager: LANE/WALL/GAP/STOP/RECOVER 선택, AEB, 조향 안전 필터, 속도 램프, /drive 발행. joy_toggle: RB 한 번에 자율 ON/OFF (/teleop, /autonomy)
- scripts/: 빌드·설치·점검·녹화·노드 끄기(.sh), 상태 화면(live_watch.py), bag 분석(*_report.py), 샘플 추출
- tools/ (ROS 패키지 아님): lane_viewer(차선 확인 화면), bag_viz(bag → 뷰어 파일), odom_check, slam_test, cam_sim(카메라 파라미터 시뮬레이터), speed_profile(최종 버전에 쓰지 않음), sim_check·sim_watch(시뮬 하네스), motor_sim
- training/: waypoint 모델 학습. training/week13/ 은 카메라 담당의 실험 기록이다
- data/samples/: pytest 가 쓰는 실차·시뮬 스캔과 주행 기록 (커밋한다)
- models/: 학습한 모델. 커밋하지 않는다
- src/external: vcs import 로 받는 외부 드라이버. 절대 수정하지 말 것

## 규칙 (반드시 지킬 것)
번호는 다른 문서와 코드 주석이 "규칙 N" 으로 가리킨다. 번호를 바꾸지 않는다. 새 규칙은 끝에 붙인다.

1. 알고리즘은 <pkg>/<pkg>/core/ 에 순수 함수로 작성한다. core/ 에서 rclpy import 금지. numpy, OpenCV만 사용 (test_core_rules.py 가 검사한다).
   파일을 읽는 코드(ost.yaml, meta.json)는 core 밖의 perception/calib_io.py 에 둔다.
2. ROS 노드는 메시지 ↔ numpy 변환, core 호출, publish만 한다. 50줄 안팎.
3. 숫자를 코드에 직접 쓰지 않는다. 모두 ROS 파라미터로 선언하고 config/*.yaml에 값을 둔다. 노드 코드에 기본값을 두지 않는다.
4. 스캔 좌표는 REP-103(x 전방, y 왼쪽, 각도 0 = 정면, 반시계 +). 장착 보정은 scan_filter에서만.
5. 토픽 이름과 메시지는 docs/interfaces.md의 약속을 따른다. 바꾸려면 먼저 문서를 고친다.
   waypoint 는 후륜축 기준 x 전방, y 왼쪽 +. 조향각은 왼쪽 +. 카메라 pitch 는 아래가 +.
6. core 함수를 추가·변경하면 data/samples/ 를 쓰는 pytest를 함께 작성한다.
7. bags/, models/ 와 큰 파일은 커밋하지 않는다.
8. ROS 명령을 안내하거나 문서에 쓸 때는 export ROS_DOMAIN_ID=2 를 함께 쓴다. md 의 bash 코드 블록에 `ros2 ` 가 있으면 그 블록 안에 export 가 있어야 한다.
   test_ros_domain.py 가 레포의 모든 .md 를 검사한다 (.gitignore 에 있는 파일도 디스크에 있으면 검사한다).
9. 센서 위치는 mount.yaml 한 곳에서 고친다. 도면 값(*_on_plate)과 실측 값(plate)을 섞지 않는다.

## 문서 쓰는 법
- 문서는 한국어. 처음 보는 팀원이 복사해 바로 실행할 수 있게 쓴다.
- 자주 보는 것(명령, 요약 표)만 펼쳐 두고, 긴 설명·옵션 표·결과 기록·문제 해결 표는 `<details><summary>내용이 보이는 제목</summary>` 토글로 접는다.
  `<summary>` 줄 다음과 `</details>` 앞에 빈 줄을 둔다. 없으면 안의 코드 블록과 표가 깨진다.
- 스크립트나 alias 로 줄인 명령은 그 아래 토글에 "대신 하는 원래 명령"을 적고 파일에 링크를 건다 (FULLSTACK.md 참고).
- 새 문서를 만들면 docs/README.md 지도에 한 줄 추가한다.
- 끝난 문서는 docs/archive/ 로 git mv 하고, 그 파일을 가리키던 상대 링크를 같이 고친다.
- 문서를 옮기거나 제목을 바꾸면 상대 링크와 `#제목` 앵커가 끊기지 않았는지 확인한다.

## 테스트 읽는 법
- xfailed = 아직 구현 안 함. xpassed = 구현했고 통과. failed = 구현했는데 틀림. failed 를 0으로 만드는 것이 목표다.
- 팀원 몫 core 함수는 대부분 구현됐다. stub(NotImplementedError)은 tools/motor_sim/limits.py 의 v_max, a_max 뿐이다. 요청 없이 구현하지 않는다. docstring이 구현 방법이다.
- 테스트의 기대값을 바꾸고 싶으면 부호와 약속(docs/interfaces.md)부터 확인한다.

## 팀원 도움 원칙
- 팀원 대부분은 ROS·Ubuntu·git이 처음이다. 명령어는 복사해 바로 실행할 수 있게 주고, 무엇을 하는지 한 줄로 설명한다.
- 한 번에 한 패키지, 한 파일만 바꾼다. 다른 팀원 담당 파일(training/week13/ 등)은 건드리지 않는다.
- 같은 네트워크의 실차가 도메인 2 를 쓴다. 시험하려고 도메인 2 에 /drive, /autonomy 같은 명령 토픽을 내보내지 않는다.
