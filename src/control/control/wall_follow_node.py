"""/path_wall → /drive_wall. 경로 계산은 local_planner/wall_planner, 추종은 core/tracking.py 에 있다."""
from control.path_follow import run


def main():
    run('wall_follow', '/path_wall', '/drive_wall')


if __name__ == '__main__':
    main()
