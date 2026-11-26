#!/usr/bin/env bash
# 매핑(mapping.launch.py)이 떠 있는 동안 지도를 저장한다. 한 바퀴 돌아 루프가 닫힌 뒤 실행한다.
#   ./scripts/save_map.sh track1      → maps/track1/track1.pbstream, track1.png, track1.yaml
# Cartographer 는 궤적을 끝내고(finish_trajectory) 상태를 쓴다(write_state). 저장한 뒤에는 매핑을 다시 띄운다.
# slam_toolbox 로 매핑했으면 .pbstream 없이 png, yaml 만 생긴다.
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export ROS_DOMAIN_ID=2

NAME="${1:?지도 이름을 준다. 예: ./scripts/save_map.sh track1}"
DIR="$(pwd)/maps/$NAME"
if [ -e "$DIR" ]; then
  echo "이미 있습니다: $DIR  다른 이름을 쓰세요." >&2
  exit 1
fi
mkdir -p "$DIR"

if ros2 service list | grep -q /write_state; then
  ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
  ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '$DIR/$NAME.pbstream', include_unfinished_submaps: true}"
fi
# map_saver 는 /map 을 받아 png + yaml 로 쓴다 (trinary, 흰색 빈 칸, 검정 벽, 회색 모름)
ros2 run nav2_map_server map_saver_cli -f "$DIR/$NAME" --fmt png
cp "$DIR/$NAME.png" "$DIR/${NAME}_planner.png"
sed "s/$NAME.png/${NAME}_planner.png/" "$DIR/$NAME.yaml" > "$DIR/${NAME}_planner.yaml"
echo
ls -la "$DIR"
echo "다음: maps/$NAME/${NAME}_planner.png 에 차선 구간 테이프 경계를 검은 선으로 그린다 (docs/map_race.md 2절)"
