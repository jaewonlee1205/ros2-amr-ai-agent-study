"""오도메트리 누적 오차 시험 (KPI 보조: 오도메트리 드리프트).

오도메트리만 보고 한 변 side m 정사각형을 laps 바퀴 돈 뒤, 출발점 기준 오차를 Ground Truth 와 비교한다.
오도메트리상으로는 출발점에 돌아왔지만 실제로는 떨어져 있는 거리가 바퀴 슬립·적분 오차다.
AMCL 이 이 오차를 지도로 보정하므로, 드리프트가 크면 위치 추정이 자주 흔들린다.

ros2 run amr_eval odom_drift --ros-args -p use_sim_time:=true -p side:=1.0 -p laps:=2 -p label:=default
ros2 run amr_eval odom_drift --ros-args -p use_sim_time:=true -p speed:=0.25 -p turn_speed:=1.5 -p label:=fast
결과: 화면 출력, ~/results/kpi_odom_drift.csv
현장에서는 바퀴 지름·바퀴 간격 보정(캘리브레이션) 전후에 같은 시험을 해서 비교한다.
주의: 지도·AMCL 없이 오도메트리만 쓴다. 사방 1.5 m 이상 빈 곳(창고 서쪽, 도크 1 앞)에서 실행한다.
"""
import datetime
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from amr_eval.csv_log import append_row


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def square_plan(side, laps, turn=math.pi / 2):
    """[('fwd', m), ('turn', rad), ...]  왼쪽으로 도는 정사각형."""
    plan = []
    for _ in range(int(laps) * 4):
        plan += [('fwd', side), ('turn', turn)]
    return plan


def drift_summary(start_odom, end_odom, start_gt, end_gt, distance):
    """출발·도착의 오도메트리, GT 자세 (x, y, yaw) 와 주행 거리로 오차 요약."""
    odom_gap = math.hypot(end_odom[0] - start_odom[0], end_odom[1] - start_odom[1])
    gt_gap = math.hypot(end_gt[0] - start_gt[0], end_gt[1] - start_gt[1])
    yaw_err = abs(angle_diff(angle_diff(end_gt[2], start_gt[2]), angle_diff(end_odom[2], start_odom[2])))
    return {'distance_m': round(distance, 2), 'odom_gap_m': round(odom_gap, 3), 'gt_gap_m': round(gt_gap, 3),
            'drift_pct': round(100.0 * abs(gt_gap - odom_gap) / max(distance, 1e-6), 2),
            'yaw_err_deg': round(math.degrees(yaw_err), 1)}


class OdomDrift(Node):

    def __init__(self):
        super().__init__('odom_drift')
        for n, v in [('side', 1.0), ('laps', 1), ('speed', 0.15), ('turn_speed', 0.5), ('label', ''),
                     ('csv', '~/results/kpi_odom_drift.csv')]:
            self.declare_parameter(n, v)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.odom = self.gt = None
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(Odometry, 'ground_truth', self.on_gt, 20)
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.plan = square_plan(p('side'), p('laps'))
        self.step, self.ref, self.start, self.done, self.distance = 0, None, None, False, 0.0
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'정사각형 {p("side")} m x {p("laps")} 바퀴 시작 (오도메트리만 보고 주행)')

    @staticmethod
    def pose(m):
        return m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)

    def on_odom(self, m):
        self.odom = self.pose(m)

    def on_gt(self, m):
        self.gt = self.pose(m)

    def cmd(self, v, w):
        c = TwistStamped()
        c.header.stamp = self.get_clock().now().to_msg()
        c.header.frame_id = 'base_link'
        c.twist.linear.x, c.twist.angular.z = v, w
        self.pub.publish(c)

    def tick(self):
        if self.done or self.odom is None or self.gt is None:
            return
        if self.start is None:
            self.start = (self.odom, self.gt)
        if self.step >= len(self.plan):
            self.cmd(0.0, 0.0)
            self.report()
            return
        kind, amount = self.plan[self.step]
        if self.ref is None:
            self.ref = self.odom
        if kind == 'fwd':
            d = math.hypot(self.odom[0] - self.ref[0], self.odom[1] - self.ref[1])
            if d >= amount:
                self.distance += d
                self.step, self.ref = self.step + 1, None
                self.cmd(0.0, 0.0)
            else:
                self.cmd(self.get_parameter('speed').value, 0.0)
        else:
            if abs(angle_diff(self.odom[2], self.ref[2])) >= amount - 0.02:
                self.step, self.ref = self.step + 1, None
                self.cmd(0.0, 0.0)
            else:
                self.cmd(0.0, self.get_parameter('turn_speed').value)

    def report(self):
        self.done = True
        s = drift_summary(self.start[0], self.odom, self.start[1], self.gt, self.distance)
        print('\n===== 오도메트리 누적 오차 =====')
        print(f'주행 거리                 : {s["distance_m"]} m')
        print(f'오도메트리상 출발점 거리  : {s["odom_gap_m"]} m')
        print(f'실제(GT) 출발점 거리      : {s["gt_gap_m"]} m')
        print(f'드리프트 (거리 대비)      : {s["drift_pct"]} %')
        print(f'방향 오차                 : {s["yaw_err_deg"]} 도')
        append_row(self.get_parameter('csv').value, {'time': datetime.datetime.now().isoformat(timespec='seconds'),
                                                     'label': self.get_parameter('label').value,
                                                     'speed': self.get_parameter('speed').value, **s})


def main():
    rclpy.init()
    node = OdomDrift()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.cmd(0.0, 0.0)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
