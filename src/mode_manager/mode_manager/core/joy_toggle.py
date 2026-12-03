"""조이스틱 입력 → /teleop 명령. RB 한 번에 자율주행 켜고, 다시 누르면 끈다. rclpy import 금지.

joy_teleop 은 버튼을 누르고 있는 동안만 동작해서(데드맨) 토글을 못 한다. 그래서 이 로직을 따로 둔다.
출력은 ackermann_mux 의 /teleop 으로 간다. mux는 /teleop 이 0.2초 조용하면 /drive(자율)를 통과시킨다.

| 상태 | output() | 차 |
| --- | --- | --- |
| /joy 가 끊김 (joy_timeout_s) | (0, 0), 자율 해제 | 정지 |
| LB 누른 채 | 스틱 값, 자율 해제 | 수동 |
| 자율 켜짐 | None (아무것도 안 낸다) | /drive 통과 |
| 그 밖 | (0, 0) | 정지 |
"""
from dataclasses import dataclass


@dataclass
class JoyParams:
    auto_button: int        # 자율 토글 (F710 X 모드 RB = 5)
    manual_button: int      # 수동 데드맨 (LB = 4). 누르면 자율도 꺼진다
    speed_axis: int
    steer_axis: int
    speed_scale: float      # 스틱 끝까지 밀었을 때 m/s
    steer_scale: float      # rad
    joy_timeout_s: float    # /joy 가 이만큼 안 오면 자율을 끄고 정지
    publish_rate_hz: float


def _pressed(buttons, index):
    return 0 <= index < len(buttons) and bool(buttons[index])


def _axis(axes, index):
    return float(axes[index]) if 0 <= index < len(axes) else 0.0


class JoyToggle:

    def __init__(self, p: JoyParams):
        self.p = p
        self.auto = False
        self.last_joy = None
        # True 로 시작해서, 시동할 때 이미 RB 가 눌려 있으면 한 번 떼었다 눌러야 켜진다.
        self.prev_auto_btn = True
        self.manual = False
        self.manual_cmd = (0.0, 0.0)

    def on_joy(self, axes, buttons, now):
        """/joy 를 받을 때마다 부른다. 자율 상태가 바뀌면 True."""
        before = self.auto
        auto_btn = _pressed(buttons, self.p.auto_button)
        if auto_btn and not self.prev_auto_btn:
            self.auto = not self.auto
        self.prev_auto_btn = auto_btn

        self.manual = _pressed(buttons, self.p.manual_button)
        if self.manual:
            self.auto = False
            self.manual_cmd = (_axis(axes, self.p.speed_axis) * self.p.speed_scale,
                               _axis(axes, self.p.steer_axis) * self.p.steer_scale)
        self.last_joy = now
        return self.auto != before

    def joy_alive(self, now):
        return self.last_joy is not None and now - self.last_joy <= self.p.joy_timeout_s

    def output(self, now):
        """(speed, steer) 를 /teleop 으로 낸다. None 이면 아무것도 내지 않는다(자율 통과)."""
        if not self.joy_alive(now):
            self.auto = False
            self.manual = False
            self.prev_auto_btn = True  # 다시 연결됐을 때 눌린 채로 켜지지 않게
            return (0.0, 0.0)
        if self.manual:
            return self.manual_cmd
        if self.auto:
            return None
        return (0.0, 0.0)
