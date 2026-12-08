"""위치 추정 오차 측정 (KPI: 위치 추정 오차).

AMCL 이 추정한 위치(amcl_pose)와 시뮬레이터의 실제 위치(ground_truth, 월드 좌표)를 비교한다.
amcl_pose 는 계산에 쓴 스캔의 시각을 header 에 담고 있으므로, 같은 시각의 실제 위치와 비교한다
(가장 최근 실제 위치와 비교하면 주행 속도 × 지연 시간만큼 오차가 부풀려진다).
ros2 run amr_eval loc_error --ros-args -p use_sim_time:=true -p label:=default
Ctrl+C 로 끝내면 평균·최대 오차를 출력하고 ~/results/kpi_localization.csv 에 한 줄 남긴다.
지도 좌표계가 월드 좌표계와 다르면 map_origin_in_world 로 지도 원점의 월드 위치를 준다.
"""
import bisect
import collections
import datetime
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry

from amr_eval.csv_log import append_row


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def nearest(history, t):
    """history = [(t, pose), ...] (시각 오름차순) 에서 t 에 가장 가까운 항목 (dt, pose). 비었으면 None."""
    if not history:
        return None
    times = [h[0] for h in history]
    i = bisect.bisect_left(times, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(history)), key=lambda j: abs(times[j] - t))
    return abs(times[best] - t), history[best][1]


def pose_error(est, gt):
    """est, gt = (x, y, yaw) → (거리 오차 m, 방향 오차 rad 절대값)."""
    d = math.hypot(est[0] - gt[0], est[1] - gt[1])
    a = abs(math.atan2(math.sin(est[2] - gt[2]), math.cos(est[2] - gt[2])))
    return d, a


class LocError(Node):

    def __init__(self):
        super().__init__('loc_error')
        self.declare_parameter('map_origin_in_world', [0.0, 0.0, 0.0])
        self.declare_parameter('label', '')
        self.declare_parameter('csv', '~/results/kpi_localization.csv')
        self.declare_parameter('max_time_diff', 0.1)     # 비교할 실제 위치와의 최대 시각 차이 (s)
        self.gt = collections.deque(maxlen=400)           # (시각 s, (x, y, yaw)) 20 Hz × 20 s
        self.samples = []
        amcl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, 'ground_truth', self.on_gt, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, amcl_qos)
        self.create_timer(2.0, self.report)

    def on_gt(self, msg):
        ox, oy, oyaw = self.get_parameter('map_origin_in_world').value
        p = msg.pose.pose
        wx, wy = p.position.x, p.position.y
        c, s = math.cos(-oyaw), math.sin(-oyaw)        # 월드 → 지도 좌표
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.gt.append((t, (c * (wx - ox) - s * (wy - oy), s * (wx - ox) + c * (wy - oy),
                            yaw_of(p.orientation) - oyaw)))

    def on_amcl(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        m = nearest(list(self.gt), t)
        if m is None or m[0] > self.get_parameter('max_time_diff').value:
            return
        p = msg.pose.pose
        d, a = pose_error((p.position.x, p.position.y, yaw_of(p.orientation)), m[1])
        self.samples.append((d, a))

    def report(self):
        if not self.samples:
            self.get_logger().info('amcl_pose, ground_truth 를 기다리는 중 (AMCL 은 로봇이 움직여야 갱신된다)')
            return
        d, a = self.samples[-1]
        self.get_logger().info(f'위치 오차 {d * 100:5.1f} cm, 방향 오차 {math.degrees(a):4.1f} deg '
                               f'(표본 {len(self.samples)})')

    def summary(self):
        if not self.samples:
            print('표본 없음')
            return
        ds = [s[0] for s in self.samples]
        aa = [s[1] for s in self.samples]
        row = {'time': datetime.datetime.now().isoformat(timespec='seconds'),
               'label': self.get_parameter('label').value, 'samples': len(ds),
               'mean_err_m': round(sum(ds) / len(ds), 4), 'max_err_m': round(max(ds), 4),
               'mean_yaw_err_deg': round(math.degrees(sum(aa) / len(aa)), 2),
               'max_yaw_err_deg': round(math.degrees(max(aa)), 2)}
        print(f"위치 추정 오차: 평균 {row['mean_err_m'] * 100:.1f} cm, 최대 {row['max_err_m'] * 100:.1f} cm, "
              f"방향 평균 {row['mean_yaw_err_deg']} deg (표본 {row['samples']})")
        print('기록:', append_row(self.get_parameter('csv').value, row))


def main():
    rclpy.init()
    node = LocError()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
