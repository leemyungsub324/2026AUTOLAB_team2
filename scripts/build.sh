#!/usr/bin/env bash
# 레포 루트에서 전체를 빌드한다. 추가 인자는 colcon에 그대로 넘어간다.
#   ./scripts/build.sh                                     전체 빌드 (차량)
#   ./scripts/build.sh --packages-up-to bringup            우리 패키지만 빌드 (개발 PC)
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash

# f1tenth_stack 은 Hokuyo/SICK용 launch 묶음이다. 우리는 bringup 으로 대체하므로 빌드하지 않는다.
# (그 아래 vesc, ackermann_mux, teleop_tools 는 그대로 빌드된다.)
# 인자로 --packages-skip 을 또 넘기면 이 값을 덮어쓴다. 그때는 f1tenth_stack 도 함께 적는다.
colcon build --base-paths src --symlink-install --packages-skip f1tenth_stack "$@"

echo
echo "빌드 완료. 환경 적용: source install/setup.bash  (zsh는 setup.zsh)"
