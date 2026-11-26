# 글로벌 경로 (planner 가 만든 레이스라인). map 좌표, 닫힌 고리. 마지막 점 다음은 첫 점이다.
std_msgs/Header header     # frame_id = map
float32[] x                # m
float32[] y                # m
float32[] s                # m, 첫 점부터의 호길이
float32[] kappa            # 1/m, 왼쪽으로 굽으면 +
float32[] v                # m/s, 속도 프로파일 (구간 배율을 곱하기 전)
