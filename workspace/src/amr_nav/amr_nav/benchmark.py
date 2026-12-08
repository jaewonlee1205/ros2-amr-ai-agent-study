"""주행 벤치마크 (KPI: 주행 성공률, 경로 효율).

정해진 순서로 장소를 방문하며 목표마다 결과·시간·계획 경로 길이·실제 이동 거리·복구 횟수를 기록한다.

ros2 run amr_nav benchmark --label navfn_mppi --loops 3
ros2 run amr_nav benchmark --label astar_mppi --loops 3 --route dock_1 aisle_A_mid aisle_B_east front_mid dock_1
결과: ~/results/kpi_nav.csv 에 목표마다 한 줄 (label 로 조건 구분), 끝에 요약 출력

비교 규칙: 같은 route, 같은 loops, 같은 시작 위치(도크 1)에서 설정 하나만 바꾼다.
실제 이동 거리는 ground_truth 누적 거리로 잰다 (오도메트리는 미끄러짐만큼 틀리다).
"""
import argparse
import datetime
import math
import time

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry

from amr_eval.csv_log import append_row
from amr_nav.bench_core import summarize
from amr_nav.nav_util import wait_for_nav2
from amr_nav.places import load_places, path_length, to_pose_stamped

DEFAULT_ROUTE = ['aisle_B_west', 'aisle_B_mid', 'aisle_B_east', 'aisle_A_east', 'aisle_A_mid', 'packing',
                 'front_mid', 'dock_1']
RESULT_NAME = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.FAILED: 'FAILED', TaskResult.CANCELED: 'CANCELED'}


def main():
    ap = argparse.ArgumentParser(description='주행 벤치마크')
    ap.add_argument('--route', nargs='+', default=DEFAULT_ROUTE)
    ap.add_argument('--loops', type=int, default=1)
    ap.add_argument('--label', required=True, help='조건 이름 (예: astar_mppi)')
    ap.add_argument('--timeout', type=float, default=120.0, help='목표 하나의 제한 시간 (s)')
    ap.add_argument('--csv', default='~/results/kpi_nav.csv')
    ap.add_argument('--places-file', default=None)
    a, ros_args = ap.parse_known_args()
    table = load_places(a.places_file)
    for p in a.route:
        if p not in table:
            raise SystemExit(f'없는 장소: {p}')

    rclpy.init(args=ros_args)
    nav = BasicNavigator(node_name='benchmark')
    gt = {'last': None, 'dist': 0.0}

    def on_gt(m):
        p = (m.pose.pose.position.x, m.pose.pose.position.y)
        if gt['last'] is not None:
            step = math.hypot(p[0] - gt['last'][0], p[1] - gt['last'][1])
            if step < 0.5:                       # 순간 이동(시험용 set_pose)은 거리로 세지 않는다
                gt['dist'] += step
        gt['last'] = p

    nav.create_subscription(Odometry, 'ground_truth', on_gt, 20)
    wait_for_nav2(nav)
    rows = []
    for loop in range(a.loops):
        for name in a.route:
            goal = to_pose_stamped(table[name], 'map', nav.get_clock().now().to_msg())
            plan = nav.getPath(goal, goal, use_start=False)      # 현재 위치 -> 목표 계획 (기준 거리)
            planned = path_length([(p.pose.position.x, p.pose.position.y) for p in plan.poses]) if plan else float('nan')
            d0 = gt['dist']
            t0 = time.monotonic()
            nav.goToPose(goal)
            recoveries = 0
            timed_out = False
            while not nav.isTaskComplete():
                fb = nav.getFeedback()
                if fb is not None:
                    recoveries = max(recoveries, fb.number_of_recoveries)
                if time.monotonic() - t0 > a.timeout:
                    nav.cancelTask()
                    timed_out = True
            res = nav.getResult()
            dt = time.monotonic() - t0
            end = time.monotonic() + 0.3
            while time.monotonic() < end:
                rclpy.spin_once(nav, timeout_sec=0.05)
            error = ''
            try:
                r = nav.result_future.result().result
                error = f'{r.error_code}:{r.error_msg}' if r.error_code else ''
            except Exception:  # noqa: BLE001  (Nav2 버전에 따라 필드가 없을 수 있다)
                pass
            row = {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'label': a.label,
                   'loop': loop + 1, 'goal': name,
                   'result': 'TIMEOUT' if timed_out else RESULT_NAME.get(res, str(res)),
                   'time_s': round(dt, 1), 'planned_m': round(planned, 2), 'traveled_m': round(gt['dist'] - d0, 2),
                   'recoveries': recoveries, 'error': error}
            append_row(a.csv, row)
            rows.append(row)
            print(f'[{loop + 1}/{a.loops}] {name:14s} {row["result"]:9s} {row["time_s"]:6.1f} s  '
                  f'계획 {row["planned_m"]:5.2f} m  실제 {row["traveled_m"]:5.2f} m  복구 {recoveries}  {error}')
    s = summarize(rows)[a.label]
    print(f'\n[{a.label}] 주행 성공률 {s["success_rate"]:.0%}, 경로 효율 {s["path_efficiency"]:.3f}, '
          f'p50 {s["time_p50_s"]} s, p90 {s["time_p90_s"]} s, 목표당 복구 {s["recoveries_per_goal"]}')
    rclpy.shutdown()
