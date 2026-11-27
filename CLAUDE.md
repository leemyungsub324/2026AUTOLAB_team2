# 2026AUTOLAB_team2 — 자동차공학실험 2조 자율주행

## 환경
- 차량: Jetson Orin Nano Super, Ubuntu 22.04, ROS 2 Humble
- 센서: YDLIDAR TEA(이더넷), FLIR BFS-U3-23S3C-C(컬러, USB3, Spinnaker), VESC + 3300 kV 모터
- 전략·일정: docs/mission_plan.md. 치수와 장착: docs/hardware.md. 옛 계획서: docs/plan_2026-11-08.md (참고용). 팀원별 할 일: TODO/
- 레포 루트 = colcon 워크스페이스 루트. 패키지는 src/ 아래.
- ROS 도메인: ROS_DOMAIN_ID=2 (2조). launch와 scripts/record_bag.sh 는 직접 지정한다. 값은 bringup/bringup/domain.py.

## 빌드·실행
- 터미널마다 먼저: export ROS_DOMAIN_ID=2  (ros2 topic, ros2 run, rviz, 시뮬레이터에 필요)
- 풀스택 구동 절차와 문제 해결: FULLSTACK.md
- 처음 한 번: ./scripts/setup.sh  (외부 드라이버와 의존성 설치, 쉘 설정에 도메인 추가)
- 빌드: ./scripts/build.sh  (= colcon build --base-paths src --symlink-install)
- 개발 PC 빌드: ./scripts/build.sh --packages-up-to bringup  (드라이버 제외)
- 환경: source install/setup.bash  (zsh는 setup.zsh)
- 실행: ros2 launch bringup race.launch.py profile:=safe   (safe | fast, use_model:=true 면 waypoint 모델 사용)
- 시뮬레이터: PYTHONNOUSERSITE=1 ros2 launch bringup stack.launch.py profile:=autolab mount_tf:=true  (절차: SIM_STACK.md)
  시뮬레이터(f1sim_ms)는 ~/.local 의 numpy 2, 우리 노드(cv_bridge)는 시스템 numpy 1 을 쓴다. 우리 launch 에만 PYTHONNOUSERSITE=1 을 붙인다. zsh 는 setup.zsh 를 source 한다.
- 테스트: python3 -m pytest  (ROS 없이 돌아간다)
- 모터 비교표: python3 tools/motor_sim/compare.py

## 구조
- bringup: launch, config/safe.yaml, config/fast.yaml, mount.yaml(센서 위치) → static TF
- msgs: LaneState.msg (waypoint 배열)
- perception: scan_filter, lane_detector(영상 → BEV → 고전 waypoint, 테이프 벽 점), lane_model(BEV → 모델 waypoint)
- local_grid: LiDAR + 테이프 점 → 360° 가상 스캔 /scan_int (GAP, WALL 이 본다. AEB 는 /scan_filtered 만)
- control: wall_follow, gap_follow, lane_follow(경로 선택 + pure pursuit)
- mode_manager: 모드 선택 + AEB, /drive 발행. 기본은 GAP 하나로 전 구간 (use_wall: false, 11/26). LANE 은 /scan_int 가 끊겼을 때의 백업
- tools/motor_sim: 모터 상수 → v_max, a_max, 랩타임. training/: 모델 학습 절차. 둘 다 ROS 패키지가 아니다.
- models/: 학습한 모델. 커밋하지 않는다.
- src/external: vcs import로 받는 외부 드라이버. 절대 수정하지 말 것.

## 규칙 (반드시 지킬 것)
1. 알고리즘은 <pkg>/<pkg>/core/ 에 순수 함수로 작성한다. core/ 에서 rclpy import 금지. numpy, OpenCV만 사용.
   파일을 읽는 코드(ost.yaml, meta.json)는 core 밖의 perception/calib_io.py 에 둔다.
2. ROS 노드는 메시지 ↔ numpy 변환, core 호출, publish만 한다. 50줄 안팎.
3. 숫자를 코드에 직접 쓰지 않는다. 모두 ROS 파라미터로 선언하고 config/*.yaml에 값을 둔다.
4. 스캔 좌표는 REP-103(x 전방, y 왼쪽, 각도 0 = 정면, 반시계 +). 장착 보정은 scan_filter에서만.
5. 토픽 이름과 메시지는 docs/interfaces.md의 약속을 따른다. 바꾸려면 먼저 문서를 고친다.
   waypoint 는 후륜축 기준 x 전방, y 왼쪽 +. 카메라 pitch 는 아래가 +.
9. 센서 위치는 mount.yaml 한 곳에서 고친다. 도면 값(*_on_plate)과 실측 값(plate)을 섞지 않는다.
6. core 함수를 추가·변경하면 data/samples/ 를 쓰는 pytest를 함께 작성한다.
7. bags/ 와 큰 파일은 커밋하지 않는다.
8. ROS 명령을 안내하거나 문서에 쓸 때는 export ROS_DOMAIN_ID=2 를 함께 쓴다. (test_ros_domain.py 가 검사한다)

## 테스트 읽는 법
- core 함수 중 팀원 몫(라이다, 카메라, 하드웨어·컨트롤 담당)은 아직 NotImplementedError 를 내는 stub이다. docstring이 구현 방법이다.
- xfailed = 아직 구현 안 함. xpassed = 구현했고 통과. failed = 구현했는데 틀림.
- 함수를 구현하면 그 테스트가 xfailed에서 xpassed나 failed로 바뀐다. failed를 0으로 만드는 것이 목표다.
- 테스트의 기대값을 바꾸고 싶으면 부호와 약속(docs/interfaces.md)부터 확인한다.

## 팀원 도움 원칙
- 팀원 대부분은 ROS·Ubuntu·git이 처음이다. 명령어는 복사해 바로 실행할 수 있게 주고, 무엇을 하는지 한 줄로 설명한다.
- 한 번에 한 패키지, 한 파일만 바꾼다. 다른 팀원 담당 파일은 건드리지 않는다.
