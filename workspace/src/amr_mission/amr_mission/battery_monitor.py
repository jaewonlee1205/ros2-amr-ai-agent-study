"""배터리 감시 노드.

구독  battery_state  sensor_msgs/BatteryState
발행  battery_low    std_msgs/Bool  (TRANSIENT_LOCAL, 상태가 바뀔 때와 1초마다)
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

from amr_mission.battery_model import next_low_state


class BatteryMonitor(Node):

    def __init__(self):
        super().__init__('battery_monitor')
        self.declare_parameter('low_threshold', 20.0)
        self.declare_parameter('recover_threshold', 30.0)
        self.is_low = False
        self.last_percent = None

        latched = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Bool, 'battery_low', latched)
        self.create_subscription(BatteryState, 'battery_state', self.on_battery, latched)
        self.create_timer(1.0, self.publish_state)

    def on_battery(self, msg: BatteryState):
        percent = msg.percentage * 100.0
        low = next_low_state(percent, self.is_low,
                             self.get_parameter('low_threshold').value,
                             self.get_parameter('recover_threshold').value)
        if low != self.is_low:
            if low:
                self.get_logger().warn(f'저전력: {percent:.1f}%')
            else:
                self.get_logger().info(f'저전력 해제: {percent:.1f}%')
            self.is_low = low
            self.publish_state()
        self.last_percent = percent

    def publish_state(self):
        self.pub.publish(Bool(data=self.is_low))


def main():
    rclpy.init()
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
