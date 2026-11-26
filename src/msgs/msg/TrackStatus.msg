# track_follow 가 글로벌 경로를 따라가며 내는 상태. mode_manager 가 GB_TRACK 을 유지할지 판단한다.
std_msgs/Header header
bool    valid              # 위치(map → base_link TF)와 경로가 있어 계산했는가
uint32  index              # 가장 가까운 경로 점
float32 s                  # m, 그 점의 호길이
float32 lateral_error      # m, 경로에서 차까지. 차가 경로 왼쪽이면 +
float32 camera_dev         # m, 카메라 차선 중심선과 경로의 최대 차이. 차선이 안 보이면 NaN
bool    path_blocked       # 실제 LiDAR 점이 경로 위(앞쪽, 차 반폭 + 여유 안)에 있다
