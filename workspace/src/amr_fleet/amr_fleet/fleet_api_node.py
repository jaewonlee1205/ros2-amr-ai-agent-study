"""관제 REST API 실행기.

ROS 연동 (fleet_manager 노드가 실행 중일 때):
  ros2 run amr_fleet fleet_api --ros-args -p port:=8080
단독 실행 (ROS 없이 Fleet 엔진 내장, 노트북에서 에이전트 개발할 때):
  ros2 run amr_fleet fleet_api --standalone --port 8080 --scale 5
브라우저: http://localhost:8080/  (간이 관제 화면),  http://localhost:8080/docs  (API 문서)
"""
import argparse
import sys
import threading

import uvicorn

from amr_nav.layout import Layout
from amr_fleet.api_app import create_app


def run_standalone(port: int, scale: float, robots: int, traffic: bool):
    from amr_fleet.backends import EngineBackend
    from amr_fleet.scenario import build_fleet

    backend = EngineBackend(build_fleet(robots, traffic), time_scale=scale)
    print(f"단독 실행: 로봇 {robots}대, 배속 {scale}, http://localhost:{port}/")
    uvicorn.run(create_app(backend), host="0.0.0.0", port=port, log_level="warning")


def run_ros():
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    from amr_fleet.backends import RosBackend

    rclpy.init()
    node = rclpy.create_node("fleet_api")
    node.declare_parameter("port", 8080)
    backend = RosBackend(node, Layout.load())
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    port = int(node.get_parameter("port").value)
    node.get_logger().info(f"관제 API http://localhost:{port}/")
    try:
        uvicorn.run(create_app(backend), host="0.0.0.0", port=port, log_level="warning")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    if "--standalone" in sys.argv:
        ap = argparse.ArgumentParser()
        ap.add_argument("--standalone", action="store_true")
        ap.add_argument("--port", type=int, default=8080)
        ap.add_argument("--scale", type=float, default=1.0)
        ap.add_argument("--robots", type=int, default=3)
        ap.add_argument("--no-traffic", action="store_true")
        a, _ = ap.parse_known_args()
        run_standalone(a.port, a.scale, a.robots, not a.no_traffic)
    else:
        run_ros()


if __name__ == "__main__":
    main()
