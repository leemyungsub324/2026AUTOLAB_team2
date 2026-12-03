#!/usr/bin/env bash
# 우리 launch 와 거기서 남은 노드를 모두 끈다. 터미널을 그냥 닫으면 노드가 고아로 남아
# 다음 실행과 같은 토픽에 겹쳐 쓴다 (2026-12-02 시뮬에서 겪었다: 이전 gap_follow 가 /drive_gap 에 계속 냈다).
#   ./scripts/stop_stack.sh          우리 노드만 (stack, race, drivers launch)
#   ./scripts/stop_stack.sh --sim    f1sim_ms 시뮬레이터도 같이
#   ./scripts/stop_stack.sh --dry    무엇을 끌지 보여 주기만 한다
# 끝에 ros2 데몬을 다시 띄운다. 데몬이 오래된 토픽 목록을 기억하고 있으면 ros2 topic list 가 엉뚱하게 나온다.
cd "$(dirname "$0")/.."
REPO="$(pwd)"
export ROS_DOMAIN_ID=2  # 데몬을 이 도메인으로 다시 띄운다

SIM=false
DRY=false
for arg in "$@"; do
  case "$arg" in
    --sim) SIM=true ;;
    --dry) DRY=true ;;
    *) echo "모르는 인자: $arg (--sim, --dry)"; exit 2 ;;
  esac
done

# launch 프로세스. 실행 파일 경로까지 넣어야 launch 를 감싼 셸(bash -c "... ros2 launch ...")이 안 잡힌다.
LAUNCH_PATTERNS=("bin/ros2 launch bringup ")
# launch 가 이미 죽고 남은 고아. 우리 노드는 모두 install/<패키지>/lib/ 아래 실행 파일이다.
ORPHAN_PATTERNS=("^([^ ]*python3 )?$REPO/install/[^ ]*/lib/")
if $SIM; then
  LAUNCH_PATTERNS+=("bin/ros2 launch f1tenth_gym_ros ")
  ORPHAN_PATTERNS+=("^([^ ]*python3 )?[^ ]*f1sim_ms/install/")
fi

descendants() {  # PID 의 모든 자손 PID
  local child
  for child in $(pgrep -P "$1"); do
    echo "$child"
    descendants "$child"
  done
}

LAUNCH_PIDS=()
for p in "${LAUNCH_PATTERNS[@]}"; do LAUNCH_PIDS+=($(pgrep -f -- "$p")); done
# map_server, rviz 처럼 /opt/ros 에서 온 자식은 이름으로 알 수 없어서, launch 를 끄기 전에 PID 로 모아 둔다.
TARGETS=("${LAUNCH_PIDS[@]}")
for pid in "${LAUNCH_PIDS[@]}"; do TARGETS+=($(descendants "$pid")); done
for p in "${ORPHAN_PATTERNS[@]}"; do TARGETS+=($(pgrep -f -- "$p")); done
TARGETS=($(printf '%s\n' "${TARGETS[@]}" | sort -un))

alive() {  # 인자 PID 중 아직 살아 있는 것
  local pid
  for pid in "$@"; do kill -0 "$pid" 2>/dev/null && echo "$pid"; done
}

if [ ${#TARGETS[@]} -eq 0 ]; then
  echo "끌 프로세스가 없다."
else
  ps -o pid=,args= -p "$(IFS=,; echo "${TARGETS[*]}")" | cut -c1-150
  $DRY && exit 0
  # launch 는 SIGINT 를 받으면 자식을 정리하고 끝난다. 그래서 launch 부터, 다음에 남은 것을 끈다.
  [ ${#LAUNCH_PIDS[@]} -gt 0 ] && kill -INT "${LAUNCH_PIDS[@]}" 2>/dev/null && sleep 3
  LEFT=($(alive "${TARGETS[@]}"))
  [ ${#LEFT[@]} -gt 0 ] && kill -INT "${LEFT[@]}" 2>/dev/null && sleep 2
  LEFT=($(alive "${TARGETS[@]}"))
  if [ ${#LEFT[@]} -gt 0 ]; then
    echo "SIGINT 로 안 꺼진 ${#LEFT[@]}개를 강제로 끈다: ${LEFT[*]}"
    kill -KILL "${LEFT[@]}" 2>/dev/null
  fi
  echo "모두 껐다."
fi
$DRY && exit 0

command -v ros2 >/dev/null || source /opt/ros/humble/setup.bash
ros2 daemon stop >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1 && echo "ros2 데몬을 도메인 $ROS_DOMAIN_ID 로 다시 띄웠다."
