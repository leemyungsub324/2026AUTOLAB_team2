#!/usr/bin/env bash
# 속도 계단 시험: /drive 로 정해진 속도를 차례로 3초씩 보낸다. 조이스틱 RB 를 한 번 눌러 자율을 켜야 차가 움직인다 (RB 토글).
#   ./tools/odom_check/speed_steps.sh 0            # 직진. 0.3 → 0.4 → 0.5 → 0.6 → 0.8 m/s
#   ./tools/odom_check/speed_steps.sh 0.436        # 왼쪽 25° (라디안). 오른쪽은 -0.436
#   ./tools/odom_check/speed_steps.sh 0.436 0.8    # 속도를 직접 준다 (원돌이: 0.8 m/s 로만)
#   STEP_S=15 ./tools/odom_check/speed_steps.sh 0.436 0.8   # 한 속도를 15초 (원돌이 3바퀴 이상)
# 드라이버(drivers.launch.py 또는 race)가 떠 있어야 한다. 녹화는 다른 터미널에서 record_bag.sh 로.
# 끝나면 0 을 1초 보내서 세운다. 중간에 멈추려면 RB 를 한 번 더(자율 OFF), LB, 또는 Ctrl-C.
# 끝난 뒤에도 자율은 켜진 채다. RB 를 한 번 더 눌러 끈다. 켜 둔 채 다음 명령을 내면 바로 출발한다.
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export ROS_DOMAIN_ID=2

STEER="${1:-0}"
shift
SPEEDS="${*:-0.3 0.4 0.5 0.6 0.8}"
STEP_S="${STEP_S:-3}"

stop() {
  timeout 1 ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped \
    "{drive: {speed: 0.0, steering_angle: 0.0}}" > /dev/null
}
trap 'stop; exit 1' INT

echo "조향 ${STEER} rad, 속도 ${SPEEDS} m/s, 한 단계 ${STEP_S} 초. RB 를 한 번 눌러 자율을 켜세요. 멈추려면 RB 한 번 더 / LB / Ctrl-C."
for v in $SPEEDS; do
  echo "  $(date +%T) 속도 ${v} m/s"
  timeout "${STEP_S}" ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped \
    "{drive: {speed: ${v}, steering_angle: ${STEER}}}" > /dev/null
done
stop
echo "끝. 정지 명령을 보냈다. RB 를 한 번 더 눌러 자율을 끄세요 (켜 둔 채면 다음 명령에 바로 출발한다)."
