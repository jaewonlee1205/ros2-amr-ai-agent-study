"""여러 장소를 차례로 방문한다 (Nav2 navigate_through_poses 대신 한 곳씩 보내 결과를 따로 기록).

ros2 run amr_nav patrol aisle_B_west aisle_B_mid aisle_B_east aisle_A_east aisle_A_mid dock_1
"""
import argparse

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from amr_nav.nav_util import wait_for_nav2
from amr_nav.places import load_places, to_pose_stamped


def main():
    ap = argparse.ArgumentParser(description='장소 순서대로 방문')
    ap.add_argument('places', nargs='+')
    ap.add_argument('--places-file', default=None)
    ap.add_argument('--loops', type=int, default=1)
    a, ros_args = ap.parse_known_args()
    table = load_places(a.places_file)
    for p in a.places:
        if p not in table:
            raise SystemExit(f'없는 장소: {p}')
    rclpy.init(args=ros_args)
    nav = BasicNavigator()
    wait_for_nav2(nav)
    ok = 0
    total = 0
    for loop in range(a.loops):
        for p in a.places:
            total += 1
            t0 = nav.get_clock().now()
            nav.goToPose(to_pose_stamped(table[p], 'map', t0.to_msg()))
            while not nav.isTaskComplete():
                pass
            res = nav.getResult()
            dt = (nav.get_clock().now() - t0).nanoseconds * 1e-9
            ok += res == TaskResult.SUCCEEDED
            print(f'[{loop + 1}/{a.loops}] {p:14s} {"성공" if res == TaskResult.SUCCEEDED else "실패"} {dt:6.1f} s')
    print(f'방문 성공 {ok}/{total}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
