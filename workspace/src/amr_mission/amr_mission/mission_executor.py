"""임무 실행 노드 (ExecuteMission 액션 서버). 10회차.

mission_core.MissionRunner 에 Nav2 기반 hooks 를 연결한다.
  이동      route_core 로 통로 단위 경로를 정하고 -> Nav2 NavigateThroughPoses (경유점 주행)
  막힘 판단 Nav2 실패 + 남은 경로의 간선이 전역 코스트맵에서 막힘 -> BLOCKED (재계획 정책 대상)
  위치 실패 localization/status == LOST -> LOC_LOST (복구하지 않고 정지)
  비상 정지 estop == true -> ESTOP
  점검      점검 지점에서 스캔 여러 장으로 앞뒤 1.5 m 구간의 최소 통로 폭·앞 거리 측정 -> inspect_core
  충전      도크로 이동 -> battery/charge 액션 (2회차 battery_sim)
  기록      ~/results/mission_events.csv (KPI 계산), 토픽 mission/events (JSON 문자열)

ros2 run amr_mission mission_executor --ros-args -p use_sim_time:=true
ros2 action send_goal /execute_mission amr_interfaces/action/ExecuteMission "{mission_name: aisle_patrol}" --feedback
로봇 여러 대: --ros-args -r __ns:=/robot1  (모든 토픽·액션 이름이 상대 이름이다)
"""
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, String

from amr_eval.csv_log import append_row
from amr_interfaces.action import Charge, ExecuteMission
from amr_mission.inspect_core import judge_aisle, scan_sample, scan_to_points
from amr_mission.mission_core import MissionRunner, MissionSpec, Outcome
from amr_nav.layout import Layout
from amr_nav.route_core import RouteConditions, edge_key, first_blocked_edge, nearest_edge, plan_route, split_avoid
from amr_safety.scan_quality import aisle_clearance, clean_ranges


def make_pose(stamp, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = stamp
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Nav2Hooks:
    """MissionHooks 의 Nav2 구현."""

    def __init__(self, node):
        self.n = node
        self.nav = node.nav
        self.lay = node.layout

    def current_place(self):
        x, y, _ = self.n.pose
        return self.lay.nearest_node(x, y, '1F')

    @staticmethod
    def conditions(avoid):
        zones, edges = split_avoid(avoid)
        return RouteConditions(closed_zones=zones, blocked_edges=edges)

    def route_length(self, start, goal, avoid):
        r = plan_route(self.lay, start, goal, self.conditions(avoid))
        return r.length if r else 1e6

    def battery(self):
        return self.n.battery

    def blocked_zone(self):
        """막힌 곳 = 코스트맵에서 막힌 간선 (없으면 로봇이 지금 지나던 간선).
        통로(구역) 전체를 닫으면 통로 안의 목표에 갈 수 없게 되므로 간선 하나만 막는다."""
        if self.n.last_blocked:
            return edge_key(*self.n.last_blocked)
        x, y, _ = self.n.pose
        e = nearest_edge(self.lay, x, y)
        return edge_key(*e) if e else None

    def find_blocked(self, nodes):
        """남은 경로에서 전역 코스트맵상 막힌 첫 간선."""
        cm = self.n.costmap
        if cm is None:
            return None
        grid, origin, res = cm
        x, y, _ = self.n.pose
        here = self.lay.nearest_node(x, y)
        rest = nodes[nodes.index(here):] if here in nodes else nodes
        return first_blocked_edge(self.lay, rest, grid, origin, res)

    def route_poses(self, nodes, target):
        """그래프 노드 목록 -> 경유점. 중간 점은 다음 점을 바라보게, 마지막은 장소의 방향."""
        stamp = self.nav.get_clock().now().to_msg()
        poses = []
        for i, k in enumerate(nodes[1:], start=1):
            n = self.lay.nodes[k]
            if k == target:
                yaw = self.lay.places[k].yaw
            else:
                nxt = self.lay.nodes[nodes[i + 1]]
                yaw = math.atan2(nxt.y - n.y, nxt.x - n.x)
            poses.append(make_pose(stamp, n.x, n.y, yaw))
        return poses

    def navigate(self, target, avoid):
        if self.n.estop:
            return Outcome(False, 'ESTOP', '비상 정지 중')
        if self.n.loc_state == 'LOST':
            return Outcome(False, 'LOC_LOST', '출발 전 위치 추정 실패')
        start = self.current_place()
        self.n.last_blocked = None
        route = plan_route(self.lay, start, target, self.conditions(avoid))
        if route is None:
            return Outcome(False, 'BLOCKED', f'{start}->{target} 경로 없음 (회피 {len(avoid)}곳)')
        poses = self.route_poses(route.nodes, target)
        if not poses:                              # 이미 목표 노드 근처: 자세만 맞춘다
            p = self.lay.places[target]
            poses = [make_pose(self.nav.get_clock().now().to_msg(), p.x, p.y, p.yaw)]
        self.nav.goThroughPoses(poses)
        t0 = time.monotonic()
        timeout = self.n.get_parameter('nav_timeout').value
        while not self.nav.isTaskComplete():
            if self.n.estop or self.n.loc_state == 'LOST' or self.n.cancel_flag:
                self.nav.cancelTask()
                break
            if time.monotonic() - t0 > timeout:
                self.nav.cancelTask()
                return Outcome(False, 'TIMEOUT', f'{timeout:.0f} s 초과')
            time.sleep(0.1)
        res = self.nav.getResult()
        dt = time.monotonic() - t0
        if res == TaskResult.SUCCEEDED:
            return Outcome(True, 'OK', f'{" -> ".join(route.nodes)} ({dt:.0f} s)')
        if self.n.estop:
            return Outcome(False, 'ESTOP', '주행 중 비상 정지')
        if self.n.loc_state == 'LOST':
            return Outcome(False, 'LOC_LOST', '주행 중 위치 추정 실패')
        time.sleep(1.0)                            # 마지막 스캔이 코스트맵에 반영되도록 잠깐 기다린다
        blk = self.find_blocked(route.nodes)
        if blk:
            self.n.last_blocked = (blk[0], blk[1])
            return Outcome(False, 'BLOCKED', f'{blk[0]}-{blk[1]} 간선에 장애물 ({blk[2][0]:.2f}, {blk[2][1]:.2f})')
        front = self.n.clearance.get('front', float('inf'))
        if front < self.n.get_parameter('blocked_distance').value:
            return Outcome(False, 'BLOCKED', f'전방 {front:.2f} m 막힘')
        return Outcome(False, 'FAILED', f'Nav2 결과 {res}')

    def inspect(self, point):
        p = self.lay.inspection_points.get(point)
        if p is None:
            return Outcome(False, 'NOT_FOUND', f'점검 지점 {point} 없음')
        samples = []
        deadline = time.monotonic() + self.n.get_parameter('inspect_sec').value
        last = None
        while time.monotonic() < deadline:
            sc = self.n.last_scan
            if sc is not None and sc is not last:
                samples.append(scan_sample(scan_to_points(sc[0], sc[1], sc[2])))
                last = sc
            time.sleep(0.1)
        f = judge_aisle(samples, point, p['expected_width'], p['min_width'],
                        self.n.get_parameter('block_distance_inspect').value)
        return Outcome(True, 'OK', f['detail'], finding=f)

    def wait(self, seconds):
        time.sleep(seconds)

    def dock_and_charge(self, target_level):
        out = self.navigate(self.n.spec_dock, set())
        if not out.ok:
            return out
        if not self.n.charge_client.wait_for_server(timeout_sec=3.0):
            return Outcome(False, 'FAILED', 'battery/charge 액션 서버 없음')
        done, holder = threading.Event(), {}

        def on_result(fut):
            holder['r'] = fut.result().result
            done.set()

        def on_goal(fut):
            h = fut.result()
            if not h.accepted:
                done.set()
                return
            h.get_result_async().add_done_callback(on_result)

        goal = Charge.Goal(target_percent=float(target_level) * 100.0)
        self.n.charge_client.send_goal_async(goal).add_done_callback(on_goal)
        done.wait(timeout=900.0)
        r = holder.get('r')
        ok = bool(r and r.success)
        return Outcome(ok, 'OK' if ok else 'FAILED', r.message if r else '충전 거부 (이미 충전 중?)')


class MissionExecutor(Node):

    def __init__(self, nav):
        super().__init__('mission_executor')
        self.declare_parameter('missions_dir', '')
        self.declare_parameter('nav_timeout', 180.0)
        self.declare_parameter('blocked_distance', 0.6)
        self.declare_parameter('block_distance_inspect', 1.0)
        self.declare_parameter('inspect_sec', 3.0)
        self.declare_parameter('robot_id', self.get_namespace().strip('/') or 'robot')
        self.declare_parameter('log_file', '~/results/mission_events.csv')
        self.nav = nav
        self.layout = Layout.load()
        d = self.layout.places['dock_1']
        self.pose = (d.x, d.y, 0.0)
        self.battery, self.loc_state, self.estop, self.cancel_flag = 1.0, 'OK', False, False
        self.clearance = {}
        self.last_scan = None
        self.costmap = None
        self.last_blocked = None
        self.spec_dock = 'dock_1'
        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, latched, callback_group=cb)
        self.create_subscription(BatteryState, 'battery_state', lambda m: setattr(self, 'battery', m.percentage),
                                 latched, callback_group=cb)
        self.create_subscription(String, 'localization/status', lambda m: setattr(self, 'loc_state', m.data), 10,
                                 callback_group=cb)
        self.create_subscription(Bool, 'estop', lambda m: setattr(self, 'estop', m.data), latched, callback_group=cb)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.on_costmap, latched, callback_group=cb)
        self.event_pub = self.create_publisher(String, 'mission/events', 50)
        self.charge_client = ActionClient(self, Charge, 'battery/charge', callback_group=cb)
        self.runner = None
        self.server = ActionServer(self, ExecuteMission, 'execute_mission', self.execute,
                                   cancel_callback=self.on_cancel, callback_group=cb)
        self.get_logger().info(f'임무 실행기 준비: {self.resolve_action("execute_mission")}')

    def resolve_action(self, name):
        ns = self.get_namespace().rstrip('/')
        return f'{ns}/{name}'

    def on_pose(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_scan(self, m):
        r = clean_ranges(m.ranges, m.range_min, m.range_max)
        self.clearance = aisle_clearance(r, m.angle_min, m.angle_increment)
        self.last_scan = (r, m.angle_min, m.angle_increment)

    def on_costmap(self, m):
        info = m.info
        grid = np.array(m.data, dtype=np.int16).reshape(info.height, info.width)   # 행 0 = 지도 아래쪽
        self.costmap = (grid, (info.origin.position.x, info.origin.position.y), info.resolution)

    def on_cancel(self, _):
        if self.runner:
            self.runner.cancel_requested = True
            self.cancel_flag = True
        return CancelResponse.ACCEPT

    def load_mission(self, goal):
        if goal.mission_yaml:
            return MissionSpec.from_yaml(goal.mission_yaml)
        d = self.get_parameter('missions_dir').value
        if not d:
            from ament_index_python.packages import get_package_share_directory
            d = os.path.join(get_package_share_directory('amr_mission'), 'missions')
        with open(os.path.join(os.path.expanduser(d), f'{goal.mission_name}.yaml'), encoding='utf-8') as f:
            return MissionSpec.from_yaml(f.read())

    def execute(self, handle):
        try:
            spec = self.load_mission(handle.request)
        except (OSError, yaml.YAMLError, KeyError) as e:
            handle.abort()
            return ExecuteMission.Result(success=False, summary=f'임무를 읽을 수 없다: {e}')
        self.spec_dock, self.cancel_flag = spec.dock_place, False
        robot = self.get_parameter('robot_id').value
        log = self.get_parameter('log_file').value

        def on_event(e):
            row = {'t': round(e.t, 3), 'robot': robot, 'mission': e.mission, 'step_index': e.step_index,
                   'step_name': e.step_name, 'event': e.event, 'detail': e.detail}
            append_row(log, row)
            self.event_pub.publish(String(data=json.dumps(row, ensure_ascii=False)))
            self.get_logger().info(f'[{e.event}] {e.step_name} {e.detail}')
            if e.step_index >= 0:
                handle.publish_feedback(ExecuteMission.Feedback(step_index=e.step_index, step_name=e.step_name,
                                                                state=e.event, detail=e.detail))

        self.runner = MissionRunner(spec, Nav2Hooks(self), on_event)
        result = self.runner.run()
        cancelled = self.runner.cancel_requested
        self.runner = None
        if cancelled:
            handle.canceled()
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        return ExecuteMission.Result(success=result.success, completed_steps=result.completed,
                                     total_steps=result.total, summary=result.summary,
                                     findings_json=json.dumps(result.findings, ensure_ascii=False))


def main():
    rclpy.init()
    probe = Node('mission_ns_probe')                 # 네임스페이스를 BasicNavigator 에 그대로 넘기기 위해
    ns = probe.get_namespace().strip('/')
    probe.destroy_node()
    nav = BasicNavigator(node_name='mission_navigator', namespace=ns)
    nav.initial_pose_received = True                 # 초기 위치는 AMCL 설정이 정한다 (7회차 nav_util 과 같은 이유)
    node = MissionExecutor(nav)
    nav.waitUntilNav2Active()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        nav.destroy_node()
        rclpy.try_shutdown()
