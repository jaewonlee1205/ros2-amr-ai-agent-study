"""TF 를 코드로 조회한다 (tf2_ros Buffer / TransformListener).

1초마다 출력
  - odom -> base_footprint : 로봇의 현재 위치 (움직이면 바뀜)
  - base_footprint -> <sensor_frame> : 센서 장착 위치 (고정)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from amr_perception.odom_imu_compare import yaw_from_quaternion


class FrameProbe(Node):

    def __init__(self):
        super().__init__('frame_probe')
        self.declare_parameter('fixed_frame', 'odom')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('sensor_frames', ['base_scan', 'camera_rgb_optical_frame', 'imu_link'])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(1.0, self.on_timer)

    def lookup(self, target, source):
        # Time() = 가장 최근 변환
        return self.buffer.lookup_transform(target, source, Time())

    def on_timer(self):
        fixed = self.get_parameter('fixed_frame').value
        robot = self.get_parameter('robot_frame').value
        try:
            t = self.lookup(fixed, robot).transform
            yaw = math.degrees(yaw_from_quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            self.get_logger().info(f'{fixed} -> {robot}: x={t.translation.x:+.3f} '
                                   f'y={t.translation.y:+.3f} yaw={yaw:+.1f} deg')
        except TransformException as e:
            self.get_logger().warn(f'{fixed} -> {robot} 조회 실패: {e}')
            return
        for frame in self.get_parameter('sensor_frames').value:
            try:
                s = self.lookup(robot, frame).transform.translation
                self.get_logger().info(f'    {robot} -> {frame}: ({s.x:+.3f}, {s.y:+.3f}, {s.z:+.3f}) m')
            except TransformException as e:
                self.get_logger().warn(f'    {robot} -> {frame} 조회 실패: {e}')


def main():
    rclpy.init()
    node = FrameProbe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
