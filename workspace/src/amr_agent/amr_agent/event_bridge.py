"""인식 -> 플릿 연동 노드 (Perception -> Decision -> Execution). 14회차.

  구독  semantic_objects  (SemanticObjectArray, TRANSIENT_LOCAL)  색상 검출 + 시맨틱 매퍼 결과 (5회차)
  발행  /fleet/inject     (std_msgs/String JSON)  통로 막힘/해제를 Fleet Manager 에 반영
        /agent/notice     (std_msgs/String)       작업자 알림 문장

실행:
  ros2 run amr_agent event_bridge --ros-args -p use_sim_time:=true -p labels:="['red']"
통로 위에 지정 라벨(기본 red) 물체가 시맨틱 지도에 올라오면 그 간선을 막힘으로 등록한다.
시맨틱 지도는 물체를 지우지 않으므로 해제는 운영자가 현장 확인 후 한다:
  ros2 topic pub --once /fleet/inject std_msgs/String "{data: '{\"op\": \"unblock\", \"edge\": \"aisle_B_west-aisle_B_mid\"}'}"
실제 운영에서는 /fleet/inject 대신 관제 시스템의 '통로 상태' API 를 호출한다.
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from amr_agent.obstacle_core import ObstacleTracker
from amr_nav.layout import Layout
from amr_interfaces.msg import SemanticObjectArray


class EventBridge(Node):
    def __init__(self):
        super().__init__("event_bridge")
        self.declare_parameter("clear_after", 20.0)
        self.declare_parameter("labels", ["red"])
        self.tracker = ObstacleTracker(Layout.load(), float(self.get_parameter("clear_after").value),
                                       list(self.get_parameter("labels").value))
        self.objects = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SemanticObjectArray, "semantic_objects", self.on_objects, latched)
        self.pub = self.create_publisher(String, "/fleet/inject", 10)
        self.pub_notice = self.create_publisher(String, "/agent/notice", 10)
        self.create_timer(1.0, self.tick)

    def on_objects(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9          # 지도에 있는 동안은 계속 관측 중으로 본다
        self.objects = [(o.label, o.position.x, o.position.y, now) for o in msg.objects]

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        for op, edge, why in self.tracker.update(self.objects, now):
            self.pub.publish(String(data=json.dumps({"op": op, "edge": edge})))
            text = (f"통로 {edge} 에 {why} 감지: 해당 구간을 막힘으로 등록했습니다. 지나갈 로봇은 우회합니다."
                    if op == "block" else f"통로 {edge} 막힘 해제 ({why}).")
            self.pub_notice.publish(String(data=text))
            self.get_logger().warn(text)


def main():
    rclpy.init()
    node = EventBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
