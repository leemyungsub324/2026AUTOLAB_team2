std_msgs/Header header   # stamp = 계획에 쓴 스캔의 시각, frame_id = base_link
bool      valid          # 따라갈 경로가 있는가. false면 x, y 는 비어 있다
float32[] x              # m, 후륜축(base_link) 기준 전방. 가까운 점부터, 마지막 점이 목표점
float32[] y              # m, 왼쪽 +. x 와 길이가 같다
float32   clearance      # m, 정면으로 비어 있는 거리. 속도를 정하는 데 쓴다. 막힌 것이 없으면 inf
