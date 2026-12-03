#!/usr/bin/env bash
# rosbag을 bags/ 에 저장한다. 드라이버가 떠 있는 상태에서 실행하고, Ctrl-C로 끝낸다.
#   ./scripts/record_bag.sh camera lane1     카메라 데이터 (차선 모델 학습용)
#   ./scripts/record_bag.sh lidar pipe1      LiDAR 데이터 (wall/gap 튜닝, 샘플 추출)
#   ./scripts/record_bag.sh motor erpm1      모터·VESC 데이터 (ERPM 게인, 서보 오프셋)
#   ./scripts/record_bag.sh all lap1         위 전부 + 우리 노드 출력
#   ./scripts/record_bag.sh noimage lap1     all 에서 카메라 영상(image_raw)을 빼고 /rosout 을 더한다 (용량 절약)
#   ./scripts/record_bag.sh lap1             프리셋을 안 쓰면 all
# 이름을 빼면 <프리셋>_<현재 시각>. 끝나면 bag 폴더에 그때의 config/*.yaml 과 git 커밋을 함께 남긴다.
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export ROS_DOMAIN_ID=2  # launch와 같은 도메인이어야 토픽이 보인다

# 모든 bag 에 넣는다: 누가 어떤 명령을 냈는지와 실제 속도, 센서 위치
COMMON="/odom /teleop /ackermann_cmd /joy /autonomy /tf_static"
CAMERA="/flir_camera/image_raw /flir_camera/camera_info"
LIDAR="/scan /scan_filtered"
# vesc_driver 가 내는 원본: ERPM·전류·전압·듀티(core), 서보 명령. ackermann_to_vesc 가 낸 모터·서보 명령
MOTOR="/sensors/core /sensors/servo_position_command /sensors/imu \
/commands/motor/speed /commands/servo/position"
# 계획 결과도 남긴다: 목표점(/path_*)과 DWA 상태(/dwa_state: 고른 조향, 빈 거리, 코스 기억 goal).
# 1203_1726 에서 DWA 가 ±15° 로 튄 이유를 bag 으로 확인할 수 없었다
OURS="/drive /drive_wall /drive_gap /drive_lane /lane_state /lane_waypoints_model /mode \
/path_wall /path_gap /path_dwa /dwa_state"

PRESET=all
case "$1" in
  camera|lidar|motor|all|noimage) PRESET="$1"; shift ;;
esac
case "$PRESET" in
  camera) TOPICS="$CAMERA $COMMON" ;;
  lidar)  TOPICS="$LIDAR $COMMON" ;;
  motor)  TOPICS="$MOTOR $COMMON" ;;
  all)    TOPICS="$CAMERA $LIDAR $MOTOR $COMMON $OURS" ;;
  # /rosout: 노드 로그(경고·오류). bag 만으로 그때 무슨 경고가 떴는지 본다
  noimage) TOPICS="/flir_camera/camera_info $LIDAR $MOTOR $COMMON $OURS /rosout" ;;
esac

NAME="${1:-${PRESET}_$(date +%Y%m%d_%H%M%S)}"
OUT="bags/$NAME"
if [ -e "$OUT" ]; then
  echo "이미 있습니다: $OUT  다른 이름을 쓰세요." >&2
  exit 1
fi
mkdir -p bags

# 지금 안 나오는 토픽을 알려 준다. 녹화는 그래도 하고, 나중에 나오면 그때부터 담긴다.
LIVE=$(timeout 5 ros2 topic list 2>/dev/null)
if [ -z "$LIVE" ]; then
  echo "주의: 토픽이 하나도 안 보입니다. 드라이버(drivers.launch.py)를 먼저 띄웠는지 확인하세요." >&2
fi
MISSING=""
for t in $TOPICS; do
  echo "$LIVE" | grep -qx "$t" || MISSING="$MISSING $t"
done
[ -n "$MISSING" ] && echo "지금 안 나오는 토픽:$MISSING"
case "$PRESET" in
  lidar|all|noimage) echo "$MISSING" | grep -q '/scan_filtered' &&
    echo "  /scan_filtered 가 필요하면 scan_filter 를 띄운다 (docs/car_bringup.md 5절 터미널 2)" ;;
esac

echo "프리셋: $PRESET   저장 위치: $OUT   (끝내려면 Ctrl-C)"
trap ':' INT  # Ctrl-C 는 녹화만 끝내고, 아래 기록 남기기는 계속한다
ros2 bag record --storage sqlite3 \
  --qos-profile-overrides-path scripts/recording_qos.yaml \
  -o "$OUT" $TOPICS
trap - INT

if [ ! -d "$OUT" ]; then
  echo "bag 이 만들어지지 않았습니다." >&2
  exit 1
fi
# 이 bag 을 뜰 때의 설정. ERPM 게인이나 카메라 노출을 바꾼 뒤에도 어떤 값이었는지 알 수 있다.
mkdir -p "$OUT/config"
cp src/bringup/config/*.yaml "$OUT/config/"
{
  echo "preset: $PRESET"
  echo "date: $(date '+%Y-%m-%d %H:%M:%S')"
  echo "host: $(hostname)"
  echo "git: $(git rev-parse --short HEAD 2>/dev/null)$(git diff --quiet 2>/dev/null || echo ' (커밋 안 한 변경 있음)')"
} > "$OUT/record_info.txt"
echo
ros2 bag info "$OUT" | grep -E 'Duration|Messages|Topic:' | sed 's/^/  /'
echo "저장 완료: $OUT  (메모는 $OUT/record_info.txt 에 덧붙인다)"
