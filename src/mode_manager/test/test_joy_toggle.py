"""RB 토글 테스트."""
import pytest

from mode_manager.core.joy_toggle import JoyParams, JoyToggle

RB, LB = 5, 4
STOP = (0.0, 0.0)


def make():
    return JoyToggle(JoyParams(auto_button=RB, manual_button=LB, speed_axis=1, steer_axis=3,
                               speed_scale=2.0, steer_scale=0.34, joy_timeout_s=0.5,
                               publish_rate_hz=20.0))


def joy(t, rb=False, lb=False, speed=0.0, steer=0.0):
    buttons = [0] * 11
    buttons[RB], buttons[LB] = int(rb), int(lb)
    return [0.0, speed, 1.0, steer, 0.0, 1.0], buttons, t


def press_rb(toggle, t):
    toggle.on_joy(*joy(t, rb=True))
    toggle.on_joy(*joy(t + 0.05))


def test_starts_stopped():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    assert toggle.output(0.0) == STOP


def test_no_joy_yet_is_stop():
    assert make().output(0.0) == STOP


def test_rb_press_turns_on_and_stays_on_after_release():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    press_rb(toggle, 0.1)
    for t in (0.2, 0.3, 0.4):
        toggle.on_joy(*joy(t))
        assert toggle.output(t) is None


def test_holding_rb_does_not_flicker():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    for t in (0.1, 0.15, 0.2, 0.25):
        toggle.on_joy(*joy(t, rb=True))
    assert toggle.auto


def test_second_press_turns_off():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    press_rb(toggle, 0.1)
    press_rb(toggle, 0.3)
    assert toggle.output(0.4) == STOP


def test_rb_held_at_startup_needs_release_first():
    toggle = make()
    toggle.on_joy(*joy(0.0, rb=True))
    toggle.on_joy(*joy(0.05, rb=True))
    assert not toggle.auto
    toggle.on_joy(*joy(0.1))
    press_rb(toggle, 0.15)
    assert toggle.auto


def test_lb_takes_over_and_cancels_auto():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    press_rb(toggle, 0.1)
    toggle.on_joy(*joy(0.2, lb=True, speed=0.5, steer=-1.0))
    assert toggle.output(0.2) == pytest.approx((1.0, -0.34))
    toggle.on_joy(*joy(0.3))
    assert toggle.output(0.3) == STOP


def test_joy_timeout_stops_and_cancels_auto():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    press_rb(toggle, 0.1)
    assert toggle.output(0.5) is None
    assert toggle.output(0.7) == STOP
    toggle.on_joy(*joy(1.0))          # 다시 연결돼도 꺼진 채
    assert toggle.output(1.0) == STOP


def test_reconnect_with_rb_held_does_not_turn_on():
    toggle = make()
    toggle.on_joy(*joy(0.0))
    toggle.output(1.0)                # 끊김
    toggle.on_joy(*joy(1.1, rb=True))
    assert not toggle.auto


def test_short_buttons_array_is_not_pressed():
    toggle = make()
    toggle.on_joy([0.0], [], 0.0)
    assert toggle.output(0.0) == STOP
