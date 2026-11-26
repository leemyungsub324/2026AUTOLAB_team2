"""GB_TRACK(맵 경로 추종) 와 REACTIVE(기존 WALL/GAP/LANE) 사이의 선택. rclpy import 금지.

ForzaETH 상태 머신의 "글로벌 경로 추종 ↔ 회피" 를 단순화했다. 회피는 우리 반응형 스택(fsm.py)이 맡는다.
feat/reactive 를 merge 하면 REACTIVE 안의 모드가 WALL ↔ GAP (+ LANE 백업)으로 바뀌고, 이 파일은 그대로다.

GB_TRACK 을 쓰려면 아래가 모두 맞아야 한다. 하나라도 n_gb_exit 스캔 연속 깨지면 REACTIVE 로 간다.
돌아올 때는 모두 맞는 상태가 n_gb_enter 스캔 연속이어야 한다 (경계에서 깜빡이지 않게).
"""
import math


def gb_problem(now, quality, quality_t, status, status_t, p):
    """GB_TRACK 을 쓰면 안 되는 이유. 괜찮으면 빈 문자열.

    Args:
        quality: /loc_quality (0~1, nan = 측위 없음)
        status: (valid, lateral_error, camera_dev, path_blocked) 또는 None
        p: ManagerParams
    """
    if now - quality_t > p.status_timeout_s or not quality >= p.min_loc_quality:   # nan 도 걸린다
        return f'측위 품질 {quality:.2f}'
    if status is None or now - status_t > p.status_timeout_s or not status[0]:
        return '경로 추종 상태 없음'
    valid, lateral_error, camera_dev, blocked = status
    if abs(lateral_error) > p.max_lateral_error:
        return f'횡오차 {lateral_error:+.2f} m'
    if not math.isnan(camera_dev) and camera_dev > p.max_camera_dev:
        return f'카메라 차선과 경로 차이 {camera_dev:.2f} m'
    if blocked:
        return '경로 위 장애물'
    return ''


class GlobalSelector:
    """스캔마다 update 를 불러 GB_TRACK 여부를 정한다. 처음에는 REACTIVE 로 시작한다."""

    def __init__(self, n_enter, n_exit):
        self.n_enter = n_enter
        self.n_exit = n_exit
        self.active = False
        self.reason = '시작'
        self._count = 0

    def update(self, problem):
        """problem: gb_problem 의 결과. 바뀐 뒤의 active 를 돌려준다."""
        if problem:
            self.reason = problem
        wants_change = bool(problem) if self.active else not problem
        self._count = self._count + 1 if wants_change else 0
        if self._count >= (self.n_exit if self.active else self.n_enter):
            self.active = not self.active
            self._count = 0
        return self.active
