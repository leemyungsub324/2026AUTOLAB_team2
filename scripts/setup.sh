#!/usr/bin/env bash
# 외부 드라이버를 받고 ROS 의존성을 설치한다. 처음 한 번, 또는 dependencies.repos 가 바뀌면 실행한다.
# rosdep 이 apt 패키지를 설치하므로 sudo 비밀번호를 물어볼 수 있다.
set -e
cd "$(dirname "$0")/.."

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS 2 Humble이 없습니다. Ubuntu 22.04에 먼저 설치하세요." >&2
  echo "core 함수만 개발한다면 이 스크립트 대신: pip install -r requirements-dev.txt" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash

mkdir -p src/external
# --recursive: f1tenth_system 의 submodule(vesc, ackermann_mux, teleop_tools)까지 받는다.
vcs import --recursive src/external < dependencies.repos

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init  # 이 PC에서 rosdep을 처음 쓸 때 한 번만 필요하다
fi
rosdep update --rosdistro humble
# f1tenth_stack 은 빌드하지 않으므로(scripts/build.sh) 그 전용 의존성은 설치하지 않는다.
rosdep install --from-paths src --ignore-src -y -r --rosdistro humble \
  --skip-keys "urg_node sick_scan_xd rosbridge_server"

echo
echo "완료. 다음: ./scripts/build.sh"
