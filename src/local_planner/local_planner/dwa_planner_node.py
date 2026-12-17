"""/scan_filtered (+ /odom, /sensors/imu, /mode) → /path_dwa. 알고리즘은 core/dwa.py, core/course.py 에 있다.

DWA 로 원호를 고르고, 코스 기억(use_memory)이 켜져 있으면 "코스가 어디로 이어지는지"를 goal 로 준다.
stack.launch.py planner:=dwa 로 띄우면 wall_follow, gap_follow 가 /path_wall, /path_gap 대신 이 토픽을 따라간다.

코스 기억 입력
- 이동 거리: /odom 의 linear.x 를 적분
- 회전: yaw_source=imu 면 /sensors/imu (VESC IMU, z 축 deg/s, 정지 중 바이어스를 다시 잰다).
        odom 이면 /odom 의 angular.z (서보 명령으로 계산한 값이라 덜 정확하다)
- 덕트 입구: /mode 가 LANE 에서 WALL 또는 GAP 으로 바뀌는 순간 처음부터 다시 맞춘다.
  단 LANE 에서 reset_min_lane_m 이상 달렸을 때만 (시작 직후 첫 번은 늘). core/course.py reset_allowed
상태는 /dwa_state (std_msgs/String) 로 낸다: ros2 topic echo /dwa_state
덕트 끝까지 남은 거리는 /course_remaining (std_msgs/Float32) 으로 낸다. mode_manager 가 출구에서 LANE 으로 빨리 넘어가는 데 쓴다.
"""
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from local_planner.core import course as C
from local_planner.core.dwa import DwaParams, despike_plan, plan_terms, select, smooth_plan, speed_to_clearance
from local_planner.ros_utils import make_path
from msgs.msg import LocalPath
from perception.ros_utils import load_params, scan_to_numpy, spin_node


class DwaPlannerNode(Node):

    def __init__(self):
        super().__init__('dwa_planner', automatically_declare_parameters_from_overrides=True)
        self.p = load_params(self, DwaParams)
        self.cp = load_params(self, C.CourseParams)
        self.ip = load_params(self, C.CourseInputParams)
        legs = np.reshape(np.asarray(self.ip.legs, dtype=float), (-1, 3)).tolist()
        self.course = C.course_from_legs(legs) if self.ip.use_memory and legs else None
        self.mem, self.mode, self.reset = C.CourseState(), '', bool(self.ip.reset_on_start)
        self.speed, self.ds, self.dyaw, self.prev_steer = None, 0.0, 0.0, 0.0
        self.odo, self.lane_odo, self.started = 0.0, 0.0, False   # 달린 거리 합, LANE 들어올 때의 값, 맞춘 적 있나
        self.bias, self.t_odom, self.t_imu = float(self.ip.gyro_bias), None, None
        self.pub = self.create_publisher(LocalPath, '/path_dwa', 10)
        self.pub_state = self.create_publisher(String, '/dwa_state', 10)
        self.pub_remaining = self.create_publisher(Float32, '/course_remaining', 10)
        # 큐 1: 계산이 스캔 주기보다 길면 묵은 스캔을 쌓지 않고 가장 새 스캔만 계산한다 (12/10, 큐 5 로 최대 300 ms 밀렸다)
        latest_scan = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, latest_scan)
        self.n_scan = 0
        self.v_prev, self.t_prev = None, None   # smooth_plan
        self.plan_hist = []                     # despike_plan
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/mode', self.on_mode, 10)
        if self.course is not None and self.ip.yaw_source == 'imu':
            from vesc_msgs.msg import VescImuStamped  # 드라이버가 있는 차에서만 필요하다
            self.create_subscription(VescImuStamped, '/sensors/imu', self.on_imu, qos_profile_sensor_data)
        self.get_logger().info(
            f'코스 기억 {"켜짐: 구간 " + str(len(legs)) + "개" if self.course else "꺼짐 (DWA 만)"}')

    def on_odom(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        v = msg.twist.twist.linear.x
        if self.t_odom is not None:
            self.ds += v * (t - self.t_odom)
            self.odo += abs(v) * (t - self.t_odom)
            if self.ip.yaw_source == 'odom':
                self.dyaw += msg.twist.twist.angular.z * (t - self.t_odom)
        self.speed, self.t_odom = v, t

    def on_imu(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        z = msg.imu.angular_velocity.z
        if self.speed is not None and abs(self.speed) < self.ip.still_speed:
            self.bias += self.ip.bias_alpha * (z - self.bias)     # 서 있을 때 바이어스를 다시 잰다
        elif self.t_imu is not None:
            self.dyaw += (z - self.bias) * self.ip.gyro_scale * (t - self.t_imu)
        self.t_imu = t

    def on_mode(self, msg):
        if self.mode != 'LANE' and msg.data == 'LANE':
            self.lane_odo = self.odo
        if self.mode == 'LANE' and msg.data in ('WALL', 'GAP'):  # 카메라 구간 → 덕트 입구
            lane_dist = self.odo - self.lane_odo
            if C.reset_allowed(self.started, lane_dist, self.ip):
                self.reset = True
            else:
                self.get_logger().info(f'코스 기억: LANE {lane_dist:.1f} m 뒤 {msg.data} — 덕트 입구가 아니라고 보고 유지')
        self.mode = msg.data

    def on_scan(self, msg):
        self.n_scan += 1
        if self.mode == 'LANE' and self.n_scan % max(self.p.lane_every_n, 1):
            return  # 차선 구간: DWA 출력은 넘어갈 때 신선하기만 하면 된다 (lane_every_n)
        ranges, angles = scan_to_numpy(msg)
        goal = None
        if self.course is not None:
            wall = C.corridor_pose(ranges, angles, self.p.lidar_x)
            if self.reset:
                self.mem = C.course_reset(self.course, *((wall[0], wall[2]) if wall else (0.0, 0.0)),
                                          scale=self.mem.scale)
                self.reset, self.started = False, True
                self.get_logger().info('코스 기억: 덕트 입구에서 다시 맞춤')
            elif self.mem.active:
                k = self.mem.k
                self.mem = C.course_step(self.mem, self.course, self.ds, self.dyaw, wall, self.cp)
                self.mem = C.course_corner_fix(self.mem, self.course, ranges, angles, self.p.lidar_x, self.cp)
                if self.mem.k != k:
                    self.get_logger().info(f'코스 기억: 꼭짓점 {k} 지남 (s={self.mem.s:.2f} m)')
            self.ds = self.dyaw = 0.0
            goal = C.course_goal(self.mem, self.course, self.cp)
        r = select(ranges, angles, self.p, self.prev_steer, self.speed, goal=goal)
        corner = C.course_corner_ahead(self.mem, self.course, self.cp) if self.course is not None else None
        terms = plan_terms(r, self.p, corner, self.speed or 0.0)   # 고속(fast)만. safe 는 빈 dict → inf
        raw = min(terms.values()) if terms else float('inf')
        clean, self.plan_hist = despike_plan(terms, self.plan_hist if r.valid else [], self.p)
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v_plan = smooth_plan(clean, self.v_prev, 0.0 if self.t_prev is None else now - self.t_prev, self.p)
        self.v_prev, self.t_prev = (v_plan if r.valid else None), now
        bind = min(terms, key=terms.get) if terms else '-'
        if r.valid:
            self.prev_steer = r.steer
            xs, ys = r.target[:1], r.target[1:2]
        else:
            xs, ys = np.empty(0), np.empty(0)
        self.pub.publish(make_path(msg.header, r.valid, xs, ys, speed_to_clearance(v_plan, r.clearance, self.p)))
        remaining = C.course_remaining(self.mem, self.course) if self.course is not None else float('nan')
        self.pub_remaining.publish(Float32(data=remaining))
        st = self.mem
        self.pub_state.publish(String(data=(
            f'valid={r.valid} steer={np.degrees(r.steer):+.1f}deg free={r.free_len:.2f}m '
            f'mem={"on" if st.active else "off"} s={st.s:.2f} d={st.d:+.2f} psi={np.degrees(st.psi):+.0f}deg '
            f'k={st.k} goal={None if goal is None else np.round(goal, 2).tolist()} '
            f'v_plan={v_plan:.2f} raw={raw:.2f} by={bind} corner={None if corner is None else round(corner, 2)}')))


def main():
    spin_node(DwaPlannerNode)


if __name__ == '__main__':
    main()
