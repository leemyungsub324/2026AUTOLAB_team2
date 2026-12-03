#!/usr/bin/env bash
# run_slam.sh 로 만든 지도에 다른 bag 을 대고 측위만 한다 (slam_toolbox localization 모드).
#   ./tools/slam_test/run_loc.sh <측위할 bag> <지도 이름(…_map, 확장자 빼고)> "x, y, yaw(rad)" [배속]
# 결과는 <측위할 bag>_loc.npz. 시작 위치는 지도 좌표로 대략 넣어 준다 (스캔 매칭이 근처에서 맞춘다).
set -e
BAG=$(realpath "$1")
MAP=$(realpath "$2")
START=$3
RATE=${4:-1.0}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="${BAG%/}_loc.npz"

export ROS_DOMAIN_ID=2
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash

ros2 run slam_toolbox localization_slam_toolbox_node --ros-args \
  --params-file "$HERE/loc_params.yaml" -p use_sim_time:=true \
  -p map_file_name:="$MAP" -p "map_start_pose:=[$START]" > "${BAG%/}.loc.log" 2>&1 &
LOC=$!
python3 "$HERE/record_result.py" "$OUT" &
REC=$!
sleep 4
ros2 bag play "$BAG" --clock -r "$RATE" --qos-profile-overrides-path "$HERE/qos_overrides.yaml" > /dev/null 2>&1
sleep 3
kill -TERM $REC; wait $REC || true
pkill -TERM -P $LOC || true; kill -TERM $LOC 2>/dev/null || true; wait $LOC || true
echo "결과: $OUT"
