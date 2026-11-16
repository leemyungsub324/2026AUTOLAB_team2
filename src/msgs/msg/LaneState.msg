std_msgs/Header header
bool      valid        # 경로를 믿을 수 있는가. false면 x, y 는 비어 있다
uint8     num_lines    # 보이는 테이프 선 수 0, 1, 2. 모델 출력에서는 항상 0
float32[] x            # m, 후륜축(base_link) 기준 전방. 가까운 점부터
float32[] y            # m, 왼쪽 +. x 와 길이가 같다
