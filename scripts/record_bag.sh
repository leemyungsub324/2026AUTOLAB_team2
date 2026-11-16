#!/usr/bin/env bash
# rosbag을 bags/ 에 저장한다. 드라이버가 떠 있는 상태에서 실행하고, Ctrl-C로 끝낸다.
#   ./scripts/record_bag.sh               이름은 현재 시각
#   ./scripts/record_bag.sh lap1          bags/lap1 에 저장
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export ROS_DOMAIN_ID=2  # launch와 같은 도메인이어야 토픽이 보인다

NAME="${1:-$(date +%Y%m%d_%H%M%S)}"
mkdir -p bags
echo "저장 위치: bags/$NAME  (끝내려면 Ctrl-C)"
ros2 bag record -o "bags/$NAME" \
  /scan /scan_filtered \
  /flir_camera/image_raw /flir_camera/camera_info \
  /odom /teleop /ackermann_cmd \
  /drive /drive_wall /drive_gap /drive_lane /lane_state /lane_waypoints_model /mode
