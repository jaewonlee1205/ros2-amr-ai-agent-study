"""오도메트리 방향(yaw)과 IMU 각속도 적분 방향을 비교한다.

구독  odom  nav_msgs/Odometry
      imu   sensor_msgs/Imu
출력  1초마다 로그, 종료 시 ~/results/odom_imu.csv
"""
import csv
import math
import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """쿼터니언에서 z축 회전각(yaw)을 구한다."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def angle_diff(a: float, b: float) -> float:
    """a - b 를 (-pi, pi] 로 정규화."""
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


class OdomImuCompare(Node):

    def __init__(self):
        super().__init__('odom_imu_compare')
        self.declare_parameter('csv_path', os.path.expanduser('~/results/odom_imu.csv'))
        self.odom_yaw = None
        self.imu_yaw = None
        self.last_imu_t = None
        self.rows = []
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_timer(1.0, self.on_timer)

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.odom_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        if self.imu_yaw is None:           # 첫 값을 맞춰 놓고 이후 차이를 본다
            self.imu_yaw = self.odom_yaw

    def on_imu(self, msg: Imu):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_t is not None and self.imu_yaw is not None:
            dt = t - self.last_imu_t
            if 0.0 < dt < 0.5:
                self.imu_yaw = angle_diff(self.imu_yaw + msg.angular_velocity.z * dt, 0.0)
        self.last_imu_t = t

    def on_timer(self):
        if self.odom_yaw is None or self.imu_yaw is None:
            self.get_logger().info('odom, imu 를 기다리는 중')
            return
        diff = math.degrees(angle_diff(self.odom_yaw, self.imu_yaw))
        now = self.get_clock().now().nanoseconds * 1e-9
        self.rows.append((round(now, 2), round(math.degrees(self.odom_yaw), 2),
                          round(math.degrees(self.imu_yaw), 2), round(diff, 2)))
        self.get_logger().info(f'odom yaw {math.degrees(self.odom_yaw):7.2f} deg | '
                               f'imu yaw {math.degrees(self.imu_yaw):7.2f} deg | 차이 {diff:+.2f} deg')

    def save(self):
        path = self.get_parameter('csv_path').value
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time_s', 'odom_yaw_deg', 'imu_yaw_deg', 'diff_deg'])
            w.writerows(self.rows)
        print(f'저장: {path} ({len(self.rows)}행)')


def main():
    rclpy.init()
    node = OdomImuCompare()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
