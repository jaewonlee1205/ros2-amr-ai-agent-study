"""속도 명령 안전 가드 노드.

구독  cmd_vel_in   geometry_msgs/TwistStamped  (입력 명령. Twist 를 쓰는 프로그램이면 input_stamped:=false)
      estop        std_msgs/Bool               (TRANSIENT_LOCAL: 나중에 켜진 가드도 마지막 비상 정지 상태를 받음)
      speed_scale  std_msgs/Float32            (최고 속도 비율 0~1. 감속 구역 등)
발행  cmd_vel      geometry_msgs/TwistStamped  (로봇으로 가는 최종 명령. 주기적으로 발행)
      cmd_vel_guard/state  std_msgs/String     (상태가 바뀔 때: 정상, 속도 제한 적용, 명령 시간 초과, 비상 정지)

ros2 run amr_safety cmd_vel_guard
ros2 run amr_safety cmd_vel_guard --ros-args -p max_linear:=0.15 -p timeout:=0.3

TurtleBot3 Jazzy 시뮬레이션은 cmd_vel 을 TwistStamped 로 받는다. 타입이 다르면 토픽 이름이 같아도
로봇이 움직이지 않는다. ros2 topic info /cmd_vel -v 로 발행자·구독자의 타입을 먼저 확인한다.
"""
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, String

from amr_safety.guard_core import GuardConfig, VelocityGuard


class CmdVelGuard(Node):

    def __init__(self):
        super().__init__('cmd_vel_guard')
        for name, default in [('max_linear', 0.26), ('max_angular', 1.0), ('max_linear_acc', 0.5),
                              ('max_angular_acc', 2.0), ('timeout', 0.5), ('rate_hz', 20.0),
                              ('input_stamped', True)]:
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.guard = VelocityGuard(GuardConfig(g('max_linear'), g('max_angular'), g('max_linear_acc'),
                                               g('max_angular_acc'), g('timeout')))
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        in_type = TwistStamped if g('input_stamped') else Twist
        self.create_subscription(in_type, 'cmd_vel_in', self.on_cmd, 10)
        self.create_subscription(Bool, 'estop', self.on_estop, latched)
        self.create_subscription(Float32, 'speed_scale', self.on_scale, 10)
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'cmd_vel_guard/state', latched)
        self.dt = 1.0 / g('rate_hz')
        self.last_reason = ''
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'가드 시작: 최고 {g("max_linear")} m/s, 워치독 {g("timeout")} s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        t = msg.twist if isinstance(msg, TwistStamped) else msg
        self.guard.on_command(t.linear.x, t.angular.z, self.now())

    def on_estop(self, msg):
        self.guard.set_estop(msg.data)

    def on_scale(self, msg):
        self.guard.speed_scale = max(0.0, min(1.0, msg.data))

    def tick(self):
        lin, ang = self.guard.update(self.now(), self.dt)
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.twist.linear.x, out.twist.angular.z = lin, ang
        self.pub.publish(out)
        if self.guard.reason != self.last_reason:
            self.get_logger().info(f'상태: {self.last_reason or "-"} -> {self.guard.reason}')
            self.last_reason = self.guard.reason
            self.state_pub.publish(String(data=self.guard.reason))


def main():
    rclpy.init()
    node = CmdVelGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
