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

# 새 터미널도 2조의 ROS 도메인을 쓰게 한다. 다른 값이 이미 있으면 바꾸지 않고 알려 준다.
for rc in "$HOME/.bashrc" "$HOME/.zshrc"; do
  if [ ! -f "$rc" ]; then
    continue
  elif ! grep -q 'ROS_DOMAIN_ID' "$rc"; then
    echo 'export ROS_DOMAIN_ID=2  # 2026AUTOLAB 2조' >> "$rc"
    echo "$rc 에 ROS_DOMAIN_ID=2 를 추가했습니다. 새 터미널부터 적용됩니다."
  elif ! grep -q 'ROS_DOMAIN_ID=2\b' "$rc"; then
    echo "주의: $rc 에 다른 ROS_DOMAIN_ID 가 있습니다. 2로 바꿔 주세요." >&2
  fi
done

mkdir -p src/external
# --recursive: f1tenth_system 의 submodule(vesc, ackermann_mux, teleop_tools)까지 받는다.
vcs import --recursive src/external < dependencies.repos

# 카메라 드라이버는 apt 버전을 쓴다 (dependencies.repos 주석 참고).
# 예전에 소스로 받은 flir_camera_driver 와 그 빌드 결과가 남아 있으면 apt 버전을 가려서 세그폴트가 난다.
# 지우지 않고 레포 밖으로 옮긴다.
BACKUP="$HOME/team2_backup_flir"
for d in src/external/flir_camera_driver \
         install/flir_camera_description install/flir_camera_msgs \
         install/spinnaker_camera_driver install/spinnaker_synchronized_camera_driver \
         build/flir_camera_description build/flir_camera_msgs \
         build/spinnaker_camera_driver build/spinnaker_synchronized_camera_driver; do
  if [ -e "$d" ]; then
    mkdir -p "$BACKUP/$(dirname "$d")"
    rm -rf "$BACKUP/$d"
    mv "$d" "$BACKUP/$d"
    echo "옮김: $d → $BACKUP/$d"
  fi
done
if [ "$(uname -m)" = aarch64 ]; then
  # 차(Orin)에서만 설치한다. Spinnaker SDK 가 함께 설치되고 usbfs 메모리도 설정된다.
  sudo apt-get install -y ros-humble-spinnaker-camera-driver

  # 차선 모델(lane_model, use_model:=true)용 GPU 추론. 12/10: 이게 없어서 lane_model 이 매번 켜지자마자 죽었다.
  # L4T 기본 OS 에는 CUDA·cuDNN·TensorRT 가 없다. JetPack 6.2 (L4T r36.x) 의 apt 저장소에서 받는다 (약 1.3 GB).
  sudo apt-get install -y nvidia-cuda nvidia-cudnn nvidia-tensorrt
  # PyPI 의 onnxruntime 은 CPU 전용이라 느리다 (12/10 Orin Nano: 한 장 116 ms, TensorRT FP16 은 4 ms).
  # Jetson 용 휠을 jetson-ai-lab 에서 받는다. --no-deps: 휠은 numpy>=1.21.6 을 요구하지만 시스템 numpy 1.21.5 로 잘 돈다.
  # 의존성까지 설치하면 numpy 2 로 올라가서 ROS(cv_bridge) 가 깨질 수 있다. 나머지 의존성은 아래에서 따로 설치한다.
  ORT_VERSION=1.23.0
  ORT_INDEX=https://pypi.jetson-ai-lab.io/jp6/cu126
  if python3 -c "import onnxruntime as o, sys; sys.exit(o.__version__ != '$ORT_VERSION')" 2>/dev/null; then
    echo "onnxruntime-gpu $ORT_VERSION 이미 있음"
  else
    pip3 install --user --no-deps "onnxruntime-gpu==$ORT_VERSION" --index-url "$ORT_INDEX"
    pip3 install --user --no-deps coloredlogs humanfriendly flatbuffers  # packaging, protobuf, sympy 는 apt 판이 이미 있다
  fi
fi

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init  # 이 PC에서 rosdep을 처음 쓸 때 한 번만 필요하다
fi
rosdep update --rosdistro humble
# f1tenth_stack 은 빌드하지 않으므로(scripts/build.sh) 그 전용 의존성은 설치하지 않는다.
rosdep install --from-paths src --ignore-src -y -r --rosdistro humble \
  --skip-keys "urg_node sick_scan_xd rosbridge_server"

echo
echo "완료. 다음: ./scripts/build.sh"
