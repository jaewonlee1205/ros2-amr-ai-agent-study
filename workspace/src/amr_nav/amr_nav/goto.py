"""장소 이름으로 Nav2 목표를 보낸다.

ros2 run amr_nav goto aisle_A_mid
ros2 run amr_nav goto aisle_A_mid --places ~/my_places.yaml
"""
import argparse
import sys

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from amr_nav.nav_util import wait_for_nav2
from amr_nav.places import load_places, to_pose_stamped


def main():
    ap = argparse.ArgumentParser(description='장소로 이동')
    ap.add_argument('place')
    ap.add_argument('--places', default=None, help='places.yaml (기본: amr_bringup/config/places.yaml)')
    a, ros_args = ap.parse_known_args()
    places = load_places(a.places)
    if a.place not in places:
        print(f'없는 장소: {a.place}. 가능한 장소: {", ".join(places)}')
        sys.exit(1)

    rclpy.init(args=ros_args)
    nav = BasicNavigator()
    wait_for_nav2(nav)                 # AMCL 과 bt_navigator 가 활성화될 때까지 기다림
    goal = to_pose_stamped(places[a.place], 'map', nav.get_clock().now().to_msg())
    t0 = nav.get_clock().now()
    nav.goToPose(goal)
    k = 0
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        k += 1
        if fb and k % 30 == 0:
            print(f'  남은 거리 {fb.distance_remaining:.2f} m, 복구 동작 {fb.number_of_recoveries}회')
    dt = (nav.get_clock().now() - t0).nanoseconds * 1e-9
    result = nav.getResult()
    names = {TaskResult.SUCCEEDED: '성공', TaskResult.CANCELED: '취소', TaskResult.FAILED: '실패'}
    print(f'{a.place}: {names.get(result, result)} (시뮬레이션 시간 {dt:.1f} s)')
    rclpy.shutdown()
    sys.exit(0 if result == TaskResult.SUCCEEDED else 2)


if __name__ == '__main__':
    main()
