std_msgs/Header header
bool    valid            # 차선을 발견했는가
float32 lateral_error    # m, 차선 중심 대비 차량 위치, 왼쪽 +
float32 heading_error    # rad, 차선 방향 대비 차량 방향, 반시계 +
uint8   num_lines        # 0, 1, 2 (보이는 테이프 선 수)
