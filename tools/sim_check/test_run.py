"""sim_check 의 파라미터 읽기 테스트. 시뮬레이터(f1sim_ms) 없이 돈다."""
from control.core.tracking import TrackParams
from local_planner.core.wall import WallParams
from mode_manager.core.manager import ManagerParams
from sim_check.run import load_params


def test_profile_overrides_safe_like_the_launch():
    sim = load_params('mode_manager', ManagerParams, 'sim')
    safe = load_params('mode_manager', ManagerParams, 'safe')
    assert sim.odom_topic == '/ego_racecar/odom' and sim.recover_enable is True
    assert safe.odom_topic == '/odom' and safe.recover_enable is False


def test_every_node_used_by_the_harness_loads():
    assert load_params('wall_planner', WallParams, 'sim').heading_gain >= 0.0
    assert load_params('wall_follow', TrackParams, 'sim').max_speed > 0.0
