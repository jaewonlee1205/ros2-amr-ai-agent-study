"""에이전트 ROS 노드: /agent/command 서비스로 자연어 지시를 받아 Fleet Manager 에 작업을 낸다.

  서비스 /agent/command (amr_interfaces/AgentCommand)
  발행   /agent/log     (std_msgs/String, 지시·답변·trace JSON)  -> rosbag 으로 기록해 사후 분석
  파라미터 llm: mock | openai,  model, base_url (OpenAI 호환), fleet: ros | http://주소

실행:
  ros2 run amr_agent agent_node --ros-args -p llm:=mock
  ros2 service call /agent/command amr_interfaces/srv/AgentCommand "{text: '1호기 포장대로 보내'}"

LLM 호출은 수 초가 걸릴 수 있으므로 서비스 콜백과 Fleet 상태 구독을 다른 콜백 그룹·스레드로 분리한다
(2회차 실행기·콜백 그룹 실습과 같은 원리).
"""
import json

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from amr_agent.agent_core import Agent
from amr_agent.fleet_client import HttpFleetClient
from amr_agent.llm import make_llm
from amr_nav.layout import Layout
from amr_interfaces.srv import AgentCommand


class AgentNode(Node):
    def __init__(self):
        super().__init__("amr_agent")
        self.declare_parameter("llm", "mock")
        self.declare_parameter("model", "")
        self.declare_parameter("base_url", "")
        self.declare_parameter("fleet", "ros")
        layout = Layout.load()
        fleet = self.get_parameter("fleet").value
        if fleet == "ros":
            from amr_fleet.backends import RosBackend
            client = RosBackend(self, layout)       # 구독·클라이언트는 이 노드에 붙고 기본 그룹에서 처리
        else:
            client = HttpFleetClient(fleet)
        kind = self.get_parameter("llm").value
        kw = {} if kind == "mock" else {"model": self.get_parameter("model").value or None,
                                         "base_url": self.get_parameter("base_url").value or None}
        self.agent = Agent(make_llm(kind, layout, **kw), client, layout)
        self.pub = self.create_publisher(String, "/agent/log", 10)
        self.create_service(AgentCommand, "/agent/command", self.on_command,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f"에이전트 준비: llm={kind}, fleet={fleet}")

    def on_command(self, req, res):
        r = self.agent.run(req.text, confirm=req.confirm)
        res.reply, res.executed = r.reply, bool(r.executed)
        res.needs_confirmation, res.trace_json = r.needs_confirmation, r.to_json()
        self.pub.publish(String(data=json.dumps({"text": req.text, "reply": r.reply, "trace": r.trace},
                                                ensure_ascii=False)))
        self.get_logger().info(f"[지시] {req.text} -> {r.reply}")
        return res


def main():
    rclpy.init()
    node = AgentNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
