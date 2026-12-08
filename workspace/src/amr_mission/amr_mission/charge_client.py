"""충전 액션 클라이언트.

사용법: ros2 run amr_mission charge_client --target 80 [--cancel-after 3]
"""
import argparse
import sys

import rclpy
from amr_interfaces.action import Charge
from rclpy.action import ActionClient
from rclpy.node import Node


def main():
    parser = argparse.ArgumentParser(description='battery/charge 액션 호출')
    parser.add_argument('--target', type=float, default=80.0, help='목표 잔량 (%%)')
    parser.add_argument('--cancel-after', type=float, default=0.0,
                        help='이 시간(초) 뒤 취소 요청. 0 이면 취소하지 않음')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = Node('charge_client')
    client = ActionClient(node, Charge, 'battery/charge')
    if not client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error('battery/charge 액션 서버가 없습니다. battery_sim 을 먼저 실행하세요.')
        sys.exit(1)

    def on_feedback(fb):
        print(f'  진행: {fb.feedback.percent:5.1f}%', flush=True)

    goal = Charge.Goal(target_percent=args.target)
    send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, send_future)
    handle = send_future.result()
    if not handle.accepted:
        print('목표 거부됨 (범위 0~100 밖이거나 이미 충전 중)')
        sys.exit(2)
    print(f'목표 수락: {args.target:.1f}% 까지 충전')

    if args.cancel_after > 0:
        timer_holder = {}

        def cancel():
            print('취소 요청')
            handle.cancel_goal_async()
            timer_holder['t'].cancel()
        timer_holder['t'] = node.create_timer(args.cancel_after, cancel)

    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    res = result_future.result().result
    print(f'결과: success={res.success} final={res.final_percent:.1f}% message={res.message}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
