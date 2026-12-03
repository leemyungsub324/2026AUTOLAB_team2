#!/usr/bin/env bash
# make_slam_bag.py 로 만든 bag 을 slam_toolbox(sync) 에 넣고, 지도와 궤적을 <bag>.npz 로 저장한다.
#   ./tools/slam_test/run_slam.sh ~/2026AUTOLAB_bags/slam/1203_1554_slam [재생 배속, 기본 1.0]
# 끝나면 지도(pose graph)를 <bag>_map.posegraph/.data 로 저장한다. run_loc.sh 가 그것을 읽는다.
# 다른 PC·차와 섞이지 않게 ROS_LOCALHOST_ONLY=1 로 이 컴퓨터 안에서만 돈다.
set -e
BAG=$(realpath "$1")
RATE=${2:-1.0}
HERE=$(cd "$(dirname "$0")" && pwd)
OUT="${BAG%/}.npz"

export ROS_DOMAIN_ID=2
export ROS_LOCALHOST_ONLY=1
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash

ros2 run slam_toolbox sync_slam_toolbox_node --ros-args \
  --params-file "$HERE/slam_params.yaml" -p use_sim_time:=true > "${BAG%/}.slam.log" 2>&1 &
SLAM=$!
python3 "$HERE/record_result.py" "$OUT" &
REC=$!
sleep 3
ros2 bag play "$BAG" --clock -r "$RATE" --qos-profile-overrides-path "$HERE/qos_overrides.yaml" > /dev/null 2>&1
sleep 5                      # 마지막 스캔 처리와 지도 갱신을 기다린다
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '${BAG%/}_map'}" > /dev/null
# 스크립트의 백그라운드 프로세스는 SIGINT 를 무시하므로 SIGTERM 으로 끝낸다
kill -TERM $REC; wait $REC || true
pkill -TERM -P $SLAM || true; kill -TERM $SLAM 2>/dev/null || true; wait $SLAM || true
echo "결과: $OUT  (그림: python3 $HERE/plot_result.py $OUT)"
