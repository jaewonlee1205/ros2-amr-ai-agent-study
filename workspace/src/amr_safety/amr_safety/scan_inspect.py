"""스캔 한 장을 받아 원시 측정값을 REP-117 기준으로 분류해 보여 준다.

ros2 run amr_safety scan_inspect                       # /scan 한 장
ros2 run amr_safety scan_inspect --ros-args -p topic:=/robot1/scan -p count:=10
ros2 run amr_safety scan_inspect --ros-args -p mask_deg:="[150.0, -150.0]"   # 뒤쪽 60도 가리기 시험

새 LiDAR 를 붙였거나 드라이버를 바꿨을 때, 지도에 이상한 점이 찍힐 때 가장 먼저 보는 값이다.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from amr_safety import scan_quality as sq


class ScanInspect(Node):

    def __init__(self):
        super().__init__('scan_inspect')
        self.declare_parameter('topic', 'scan')
        self.declare_parameter('count', 1)
        self.declare_parameter('mask_deg', [0.0, 0.0])       # [시작, 끝] 도. 같으면 가리지 않음
        self.left = int(self.get_parameter('count').value)
        self.create_subscription(LaserScan, self.get_parameter('topic').value, self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        if self.left <= 0:
            return
        self.left -= 1
        c = sq.classify(msg.ranges, msg.range_min, msg.range_max)
        n = len(msg.ranges)
        print(f'\n--- {msg.header.frame_id}  빔 {n}개, 각도 {math.degrees(msg.angle_min):.0f}~'
              f'{math.degrees(msg.angle_max):.0f}도, 거리 범위 {msg.range_min:.2f}~{msg.range_max:.1f} m')
        for k, v in c.items():
            print(f'  {k:10s} {v:4d} ({v / max(1, n):5.1%})')
        cleaned = sq.clean_ranges(msg.ranges, msg.range_min, msg.range_max)
        a, b = self.get_parameter('mask_deg').value
        if a != b:
            cleaned = sq.mask_sectors(cleaned, msg.angle_min, msg.angle_increment, [(math.radians(a), math.radians(b))])
            print(f'  가린 구간 {a:.0f}~{b:.0f}도')
        st = sq.scan_stats(cleaned, msg.angle_min, msg.angle_increment)
        print(f'  가장 가까운 점 {st.nearest:.2f} m, 방향 {math.degrees(st.nearest_angle):.0f}도')
        cl = sq.aisle_clearance(cleaned, msg.angle_min, msg.angle_increment)
        print('  전방 {front:.2f} m, 왼쪽 {left:.2f} m, 오른쪽 {right:.2f} m, 좌우 폭 {width:.2f} m'.format(**cl))


def main():
    rclpy.init()
    node = ScanInspect()
    try:
        while rclpy.ok() and node.left > 0:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
