"""planner 노드가 같이 쓰는 ROS 보조 함수."""
from msgs.msg import LocalPath


def make_path(header, valid, xs, ys, clearance):
    """계획 결과를 LocalPath 메시지로 만든다. stamp 는 입력 스캔의 것을 그대로 쓴다."""
    msg = LocalPath()
    msg.header.stamp = header.stamp
    msg.header.frame_id = 'base_link'
    msg.valid = bool(valid)
    msg.x = [float(v) for v in xs]
    msg.y = [float(v) for v in ys]
    msg.clearance = float(clearance)
    return msg
