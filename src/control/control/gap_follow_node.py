"""/path_gap → /drive_gap. 경로 계산은 local_planner/gap_planner, 추종은 core/tracking.py 에 있다."""
from control.path_follow import run


def main():
    run('gap_follow', '/path_gap', '/drive_gap')


if __name__ == '__main__':
    main()
