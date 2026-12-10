#!/usr/bin/env bash
# 차량(Orin)에서 소프트웨어 설치와 하드웨어 연결을 한 번에 점검한다. 아무것도 바꾸지 않고 읽기만 한다.
#   ./scripts/check_car.sh
# 결과: [ OK ] 정상, [WARN] 확인 필요, [FAIL] 고쳐야 주행 가능
cd "$(dirname "$0")/.."
REPO="$(pwd)"
export ROS_DOMAIN_ID=2  # launch와 같은 도메인

ok()   { echo "  [ OK ] $*"; }
warn() { echo "  [WARN] $*"; }
fail() { echo "  [FAIL] $*"; FAILS=$((FAILS + 1)); }
FAILS=0

echo "== 1. OS와 ROS"
. /etc/os-release 2>/dev/null
[ "$VERSION_ID" = "22.04" ] && ok "Ubuntu $VERSION_ID" || warn "Ubuntu ${VERSION_ID:-?} (22.04 기준)"
echo "       아키텍처 $(uname -m)  (Orin 이면 aarch64)"
if [ -f /opt/ros/humble/setup.bash ]; then
  ok "ROS 2 Humble 설치됨"
  source /opt/ros/humble/setup.bash
else
  fail "ROS 2 Humble 없음 (/opt/ros/humble)"
fi
command -v vcs >/dev/null && ok "vcs 있음" || warn "vcs 없음 (setup.sh 에 필요: sudo apt install python3-vcstool)"

echo "== 2. ROS 도메인"
for rc in "$HOME/.bashrc" "$HOME/.zshrc"; do
  [ -f "$rc" ] || continue
  line=$(grep -E '^[^#]*ROS_DOMAIN_ID' "$rc" | tail -1)
  if [ -z "$line" ]; then warn "$rc 에 ROS_DOMAIN_ID 없음 → ./scripts/setup.sh 또는 직접 추가"
  elif echo "$line" | grep -q 'ROS_DOMAIN_ID=2\b'; then ok "$rc: $line"
  else fail "$rc 의 도메인이 2가 아님: $line"; fi
done

echo "== 3. 차에 이미 있는 다른 워크스페이스 (수업에서 깔아 둔 것)"
# 같은 패키지(vesc_driver 등)가 두 워크스페이스에 있으면, 나중에 source 한 쪽이 이긴다.
found=0
for ws in "$HOME"/*/ "$HOME"/*/*/; do
  ws="${ws%/}"
  [ -f "$ws/install/setup.bash" ] || continue
  [ "$(realpath "$ws")" = "$REPO" ] && continue
  pkgs=""
  for p in vesc_driver ackermann_mux joy_teleop f1tenth_stack ydlidar_ros2_driver spinnaker_camera_driver urg_node; do
    [ -d "$ws/install/$p" ] && pkgs="$pkgs $p"
  done
  [ -n "$pkgs" ] || continue
  found=1
  echo "       $ws:$pkgs"
done
[ $found = 1 ] && warn "위 워크스페이스는 수동 주행에 쓰던 것이다. 우리 레포와 동시에 source 하지 않는다" \
               || ok "f1tenth 관련 다른 워크스페이스 없음"
for rc in "$HOME/.bashrc" "$HOME/.zshrc"; do
  [ -f "$rc" ] || continue
  grep -nE '^[^#]*source .*/install/setup\.(bash|zsh)' "$rc" | while read -r l; do
    warn "$(basename "$rc") 가 워크스페이스를 자동 source 함 → $l"
  done
done

echo "== 4. 우리 레포 빌드 상태"
[ -d src/external/f1tenth_system/vesc ] && ok "외부 드라이버 받음 (src/external)" \
  || fail "src/external 이 비어 있음 → ./scripts/setup.sh"
if [ -f install/setup.bash ]; then
  source install/setup.bash
  ok "install/ 있음 (빌드됨)"
else
  fail "install/ 없음 → ./scripts/build.sh"
fi
for p in bringup perception local_planner control mode_manager msgs \
         ydlidar_ros2_driver spinnaker_camera_driver \
         vesc_driver vesc_ackermann vesc_msgs ackermann_mux joy joy_teleop ackermann_msgs; do
  prefix=$(ros2 pkg prefix "$p" 2>/dev/null)
  if [ "$p" = spinnaker_camera_driver ] && [ -n "$prefix" ] && [ "$prefix" != /opt/ros/humble ]; then
    # 소스 빌드본은 세그폴트가 난다 (dependencies.repos 주석). apt 버전이어야 한다.
    fail "$p 가 apt 버전이 아님: $prefix → ./scripts/setup.sh 가 치운다"
  elif [ -z "$prefix" ]; then
    [ "$p" = spinnaker_camera_driver ] && fail "패키지 $p 없음 → sudo apt install ros-humble-spinnaker-camera-driver" \
      || fail "패키지 $p 없음"
  elif [ "$prefix" = "$REPO/install/$p" ] || [ "$prefix" = /opt/ros/humble ]; then ok "$p"
  else warn "$p 가 다른 곳에서 잡힘: $prefix (우리 install/ 이 아님)"; fi
done
if [ -d install/ydlidar_sdk ] || ls /usr/local/lib/libydlidar_sdk* >/dev/null 2>&1; then
  ok "YDLidar-SDK"
else
  fail "YDLidar-SDK 없음 (install/ydlidar_sdk, /usr/local/lib 둘 다 없음)"
fi

echo "== 5. LiDAR (TEA, 이더넷 192.168.0.11)"
myip=$(ip -4 -o addr | awk '{print $2, $4}' | grep ' 192\.168\.0\.')
[ -n "$myip" ] && ok "고정 IP: $myip" || fail "192.168.0.x 주소인 이더넷이 없음 (예: 192.168.0.100/24 로 설정)"
ping -c 1 -W 1 192.168.0.11 >/dev/null 2>&1 && ok "TEA 응답함" || fail "TEA ping 실패 (전원 12 V, 케이블, IP 확인)"

echo "== 6. 카메라 (FLIR, USB3)"
cam=$(lsusb | grep -i -E '1e10:|flir|point grey')
[ -n "$cam" ] && ok "USB 인식: $cam" || fail "lsusb 에 FLIR 카메라 없음"
usbfs=$(cat /sys/module/usbcore/parameters/usbfs_memory_mb 2>/dev/null)
[ "${usbfs:-0}" -ge 1000 ] && ok "usbfs_memory_mb=$usbfs" \
  || warn "usbfs_memory_mb=${usbfs:-?} (1000 이상 권장. 작으면 프레임이 빠진다)"
lsusb -t 2>/dev/null | grep -q '5000M' && ok "USB3(5000M) 포트 있음" \
  || warn "USB3 연결이 안 보임. 파란 포트에 꽂았는지 확인"

echo "== 7. VESC와 조이스틱"
if [ -e /dev/sensors/vesc ]; then ok "/dev/sensors/vesc → $(readlink -f /dev/sensors/vesc)"
else
  acm=$(ls /dev/ttyACM* 2>/dev/null | tr '\n' ' ')
  fail "/dev/sensors/vesc 없음 (udev 규칙 필요). 보이는 장치: ${acm:-없음}"
fi
[ -e /dev/input/js0 ] && ok "조이스틱 /dev/input/js0" || fail "조이스틱 없음 (동글, 전원, 뒷면 스위치 X 모드)"
groups | grep -qw dialout && ok "dialout 그룹" || warn "dialout 그룹 아님 → sudo usermod -aG dialout \$USER 후 재로그인"

echo "== 8. 차선 모델 (use_model:=true 일 때만 필요. 없으면 lane_model 이 켜지자마자 죽고 고전 검출로만 달린다)"
# 12/10: onnxruntime 이 없어서 그때까지 모든 주행에서 모델이 한 번도 돌지 않았다. 설치는 ./scripts/setup.sh
ort=$(python3 -c "import onnxruntime as o; print(o.__version__, ' '.join(o.get_available_providers()))" 2>/dev/null)
if [ -z "$ort" ]; then warn "onnxruntime 없음 → ./scripts/setup.sh (Jetson 용 onnxruntime-gpu)"
elif echo "$ort" | grep -q TensorrtExecutionProvider; then ok "onnxruntime $ort"
else warn "onnxruntime 에 TensorRT 가 없음 (CPU 판이면 한 장 약 116 ms): $ort"; fi
# onnxruntime 은 라이브러리가 없어도 TensorRT 를 목록에 띄운다. 실제 라이브러리를 따로 본다.
for lib in libnvinfer.so.10 libcudnn.so.9 libcublas.so.12; do
  ldconfig -p | grep -q "$lib" && ok "$lib" || warn "$lib 없음 → sudo apt-get install nvidia-cuda nvidia-cudnn nvidia-tensorrt"
done
for m in models/unet_v1 models/resnet18_v3; do
  if [ -f "$m/model.onnx" ] && [ -f "$m/meta.json" ]; then
    ls "$m"/*.engine >/dev/null 2>&1 && ok "$m (TensorRT 엔진 있음)" \
      || ok "$m (엔진 없음: 처음 launch 때 약 1분 걸려 만든다)"
  else
    warn "$m 없음 (models/ 는 git 에 없다. 개발 PC 에서 복사)"
  fi
done

echo "== 9. 저장 공간 (bag 은 bags/ 에 쌓인다)"
avail=$(df -BG --output=avail "$REPO" | tail -1 | tr -dc 0-9)
[ "${avail:-0}" -ge 20 ] && ok "남은 공간 ${avail} GB" \
  || warn "남은 공간 ${avail} GB. 카메라 bag 은 분당 약 0.6 GB(640×400)"

echo
if [ $FAILS = 0 ]; then echo "FAIL 없음. 다음: docs/car_bringup.md 4절(바퀴 띄우고 VESC·조이스틱)"
else echo "FAIL $FAILS 개. 위에서부터 고친다."; fi
