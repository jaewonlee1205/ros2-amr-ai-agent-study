"""배터리 시뮬레이터 노드.

발행    battery_state   sensor_msgs/BatteryState  (TRANSIENT_LOCAL: 늦게 구독해도 마지막 값을 받음)
구독    odom            nav_msgs/Odometry         (주행 거리 계산. 없으면 시간에 따른 소모만 적용)
서비스  battery/reset   std_srvs/Trigger          (잔량을 initial_percent 로 되돌림)
액션    battery/charge  amr_interfaces/Charge     (목표 잔량까지 충전, 진행률 피드백)
"""
import math
import time

import rclpy
from amr_interfaces.action import Charge
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from amr_mission import battery_model as bm


class BatterySim(Node):

    def __init__(self):
        super().__init__('battery_sim')
        self.declare_parameter('initial_percent', 100.0)
        self.declare_parameter('idle_drain_per_sec', 0.05)
        self.declare_parameter('drain_per_meter', 0.5)
        self.declare_parameter('charge_per_sec', 2.0)
        self.declare_parameter('publish_rate_hz', 2.0)

        self.percent = float(self.get_parameter('initial_percent').value)
        self.charging = False
        self.pending_distance = 0.0
        self.last_xy = None
        self.last_time = self.get_clock().now()
        self.add_on_set_parameters_callback(self.on_set_parameters)

        latched = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(BatteryState, 'battery_state', latched)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_service(Trigger, 'battery/reset', self.on_reset)

        cb = ReentrantCallbackGroup()
        self.action_server = ActionServer(
            self, Charge, 'battery/charge',
            execute_callback=self.execute_charge,
            goal_callback=self.on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=cb)

        rate = float(self.get_parameter('publish_rate_hz').value)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(f'battery_sim 시작: {self.percent:.1f}%')

    # ---- 파라미터 ----
    def on_set_parameters(self, params):
        for p in params:
            rates = ('idle_drain_per_sec', 'drain_per_meter', 'charge_per_sec')
            if p.name in rates and p.value < 0:
                return SetParametersResult(successful=False, reason=f'{p.name} 는 0 이상')
            if p.name == 'publish_rate_hz':
                return SetParametersResult(successful=False, reason='publish_rate_hz 는 실행 중 변경 불가')
        return SetParametersResult(successful=True)

    # ---- 구독 ----
    def on_odom(self, msg: Odometry):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self.last_xy is not None:
            step = math.hypot(x - self.last_xy[0], y - self.last_xy[1])
            if step < 1.0:      # 순간이동(시뮬레이터 리셋 등)은 무시
                self.pending_distance += step
        self.last_xy = (x, y)

    # ---- 타이머: 잔량 갱신과 발행 ----
    def on_timer(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return
        if self.charging:
            self.percent = bm.charge(self.percent, dt, self.get_parameter('charge_per_sec').value)
        else:
            self.percent = bm.drain(self.percent, dt, self.pending_distance,
                                    self.get_parameter('idle_drain_per_sec').value,
                                    self.get_parameter('drain_per_meter').value)
        self.pending_distance = 0.0

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.percentage = self.percent / 100.0            # BatteryState 는 0~1 범위
        msg.present = True
        msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if self.charging
                                   else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        self.pub.publish(msg)

    # ---- 서비스 ----
    def on_reset(self, _req, res):
        self.percent = float(self.get_parameter('initial_percent').value)
        res.success = True
        res.message = f'잔량을 {self.percent:.1f}% 로 초기화'
        self.get_logger().info(res.message)
        return res

    # ---- 액션 ----
    def on_goal(self, goal):
        if not 0.0 < goal.target_percent <= 100.0:
            self.get_logger().warn(f'거부: target_percent={goal.target_percent}')
            return GoalResponse.REJECT
        if self.charging:
            self.get_logger().warn('거부: 이미 충전 중')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute_charge(self, goal_handle):
        target = goal_handle.request.target_percent
        self.get_logger().info(f'충전 시작: {self.percent:.1f}% -> {target:.1f}%')
        self.charging = True
        feedback = Charge.Feedback()
        result = Charge.Result()
        try:
            while rclpy.ok() and self.percent < target:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.message = '충전 취소'
                    break
                feedback.percent = self.percent
                goal_handle.publish_feedback(feedback)
                time.sleep(0.2)
            else:
                goal_handle.succeed()
                result.success = True
                result.message = '충전 완료'
        finally:
            self.charging = False
        result.final_percent = self.percent
        self.get_logger().info(f'{result.message}: {self.percent:.1f}%')
        return result


def main():
    rclpy.init()
    node = BatterySim()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
