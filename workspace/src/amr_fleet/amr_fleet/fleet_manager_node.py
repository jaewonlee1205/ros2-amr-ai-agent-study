"""경량 Fleet Manager ROS 노드. 12회차.

로봇 구성 (robots 파라미터 "이름:종류:시작노드" 를 쉼표로)
  sim   모의 로봇. 엔진이 직접 움직인다 (Gazebo 없이 배속 실행)
  nav2  Gazebo/실제 로봇. /<이름>/amcl_pose, /<이름>/battery_state 를 받아 위치·배터리를 갱신하고,
        엔진이 허가한 구간을 /<이름>/navigate_through_poses 로 보낸다. 충전은 /<이름>/battery/charge

  발행  /fleet/state        (amr_interfaces/FleetState, 2Hz)    관제·에이전트용 정형 상태
        /fleet/state_json   (std_msgs/String, 2Hz)             REST API·대시보드용 JSON 스냅샷
        /fleet/events       (std_msgs/String, 이벤트 발생 시)   JSON 1줄
        /fleet/markers      (visualization_msgs/MarkerArray)   RViz 에서 로봇·구역 표시
  서비스 /fleet/submit_task  (SubmitTask)
        /fleet/cancel_task  (CancelTask)
        /fleet/reserve_zone (ReserveZone)  외부 로봇(예: Gazebo 로봇)이 구역 예약에 참여할 때
  구독  /fleet/inject       (std_msgs/String JSON)  고장 주입 (scenario.apply_injection 참고)

실행:
  ros2 run amr_fleet fleet_manager --ros-args -p time_scale:=5.0                       # 모의 로봇 3대
  ros2 run amr_fleet fleet_manager --ros-args -p traffic_control:=false                # 교통 제어 끈 비교 실험
  ros2 run amr_fleet fleet_manager --ros-args -p use_sim_time:=true \
      -p robots:="robot1:nav2:dock_1,robot2:nav2:dock_2"                                # Gazebo 로봇 2대
"""
import csv
import json
import math
import os

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, Pose2D, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from amr_fleet.fleet_core import Fleet, FleetConfig
from amr_fleet.scenario import apply_injection, parse_robots
from amr_interfaces.action import Charge
from amr_interfaces.msg import FleetState, FleetTask, RobotStatus
from amr_interfaces.srv import CancelTask, ReserveZone, SubmitTask
from amr_nav.layout import Layout

STATE_COLOR = {"IDLE": (0.2, 0.7, 0.2), "BUSY": (0.1, 0.4, 0.9), "WAITING": (0.95, 0.7, 0.1),
               "CHARGING": (0.6, 0.3, 0.9), "ERROR": (0.9, 0.1, 0.1), "OFFLINE": (0.4, 0.4, 0.4)}


def sec_to_msg(t: float) -> TimeMsg:
    return TimeMsg(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class Nav2Adapter:
    """nav2 로봇 1대의 어댑터: 위치·배터리 보고, 구간 주행, 충전 시작."""

    def __init__(self, node, robot_id):
        self.node, self.rid = node, robot_id
        ns = f'/{robot_id}'
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PoseWithCovarianceStamped, f'{ns}/amcl_pose', self.on_pose, latched)
        node.create_subscription(BatteryState, f'{ns}/battery_state', self.on_battery, latched)
        self.nav = ActionClient(node, NavigateThroughPoses, f'{ns}/navigate_through_poses')
        self.charge = ActionClient(node, Charge, f'{ns}/battery/charge')
        self.battery = None
        self.sent_seq = 0
        self.goal_handle = None
        self.charging = False

    def on_pose(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.node.fleet.update_external(self.rid, m.pose.pose.position.x, m.pose.pose.position.y, yaw, self.battery)

    def on_battery(self, m):
        self.battery = float(m.percentage)
        r = self.node.fleet.robots[self.rid]
        r.battery, r.last_seen = self.battery, self.node.fleet.now

    def tick(self):
        """엔진이 새 구간을 허가했으면 Nav2 로 보내고, 충전 상태가 되면 충전 액션을 보낸다."""
        r = self.node.fleet.robots[self.rid]
        if r.segment and r.segment_seq != self.sent_seq:
            self.sent_seq = r.segment_seq
            self.send_segment(r.segment, r.task_id)
        if r.state == 'CHARGING' and not self.charging and self.charge.server_is_ready():
            self.charging = True
            self.charge.send_goal_async(Charge.Goal(target_percent=96.0)).add_done_callback(self.on_charge_goal)

    def on_charge_goal(self, fut):
        h = fut.result()
        if not h.accepted:
            self.charging = False
            return
        h.get_result_async().add_done_callback(lambda _f: setattr(self, 'charging', False))

    def send_segment(self, seg, task_id):
        lay = self.node.fleet.layout
        t = self.node.fleet.tasks.get(task_id)
        final = t.targets[t.step] if t else seg[-1]
        goal = NavigateThroughPoses.Goal()
        stamp = self.node.get_clock().now().to_msg()
        prev = lay.nodes[self.node.fleet.robots[self.rid].node]
        for i, k in enumerate(seg):
            n = lay.nodes[k]
            if k == final and k in lay.places:
                yaw = lay.places[k].yaw
            elif i + 1 < len(seg):
                nx = lay.nodes[seg[i + 1]]
                yaw = math.atan2(nx.y - n.y, nx.x - n.x)
            else:
                yaw = math.atan2(n.y - prev.y, n.x - prev.x)
            p = PoseStamped()
            p.header.frame_id, p.header.stamp = 'map', stamp
            p.pose.position.x, p.pose.position.y = n.x, n.y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(p)
            prev = n
        if not self.nav.server_is_ready():
            self.node.get_logger().warn(f'{self.rid}: navigate_through_poses 서버 없음')
            self.node.fleet.segment_done(self.rid, False, 'Nav2 없음')
            return
        seq = self.sent_seq
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_goal(f, seq))

    def on_goal(self, fut, seq):
        h = fut.result()
        if not h.accepted:
            self.node.fleet.segment_done(self.rid, False, 'Nav2 목표 거부')
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))

    def on_result(self, fut, seq):
        if seq != self.sent_seq:            # 그 사이 새 구간이 나갔다 (재계획 등)
            return
        status = fut.result().status        # 4 = SUCCEEDED (action_msgs/GoalStatus)
        res = fut.result().result
        ok = status == 4
        reason = '' if ok else f'status {status} error {getattr(res, "error_code", "")}'
        self.node.fleet.segment_done(self.rid, ok, reason)


class FleetManagerNode(Node):
    def __init__(self):
        super().__init__("fleet_manager")
        self.declare_parameter("robots", "robot1:sim:dock_1,robot2:sim:dock_2,robot3:sim:packing")
        self.declare_parameter("time_scale", 1.0)        # 모의 로봇만 있을 때 1초에 몇 초를 진행할지
        self.declare_parameter("traffic_control", True)
        self.declare_parameter("event_log", os.path.expanduser("~/results/fleet_events.csv"))
        self.fleet = Fleet(Layout.load(), FleetConfig(traffic_control=bool(self.get_parameter("traffic_control").value)))
        self.adapters = {}
        for name, kind, node in parse_robots(self.get_parameter("robots").value):
            home = node if node.startswith("dock") else "dock_1"
            self.fleet.add_robot(name, node, 0.9, external=(kind == "nav2"), home=home)
            if kind == "nav2":
                self.adapters[name] = Nav2Adapter(self, name)
        self.scale = float(self.get_parameter("time_scale").value)
        if self.adapters and self.scale != 1.0:
            self.get_logger().warn("nav2 로봇이 있으면 배속을 쓸 수 없다. time_scale=1.0 으로 실행한다")
            self.scale = 1.0
        self.sent_events = 0
        path = self.get_parameter("event_log").value
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.log_f = open(path, "w", newline="", encoding="utf-8")
        self.log_w = csv.DictWriter(self.log_f, fieldnames=["t", "type", "robot", "task", "detail"])
        self.log_w.writeheader()

        self.pub_state = self.create_publisher(FleetState, "/fleet/state", 10)
        self.pub_json = self.create_publisher(String, "/fleet/state_json", 10)
        self.pub_events = self.create_publisher(String, "/fleet/events", 50)
        self.pub_markers = self.create_publisher(MarkerArray, "/fleet/markers", 10)
        self.create_service(SubmitTask, "/fleet/submit_task", self.on_submit)
        self.create_service(CancelTask, "/fleet/cancel_task", self.on_cancel)
        self.create_service(ReserveZone, "/fleet/reserve_zone", self.on_reserve)
        self.create_subscription(String, "/fleet/inject", self.on_inject, 10)
        self.dt = 0.1
        self.create_timer(self.dt, self.tick)
        self.create_timer(0.5, self.publish_state)
        self.get_logger().info(f"Fleet Manager 시작: 로봇 {len(self.fleet.robots)}대, 배속 {self.scale}, "
                               f"교통 제어 {'켬' if self.fleet.cfg.traffic_control else '끔'}")

    # ---------- 서비스 ----------
    def on_submit(self, req, res):
        ok, tid, msg = self.fleet.submit(req.type, list(req.targets), req.priority or 5, req.robot_id,
                                         req.requested_by or "operator")
        res.accepted, res.task_id, res.message = ok, tid, msg
        return res

    def on_cancel(self, req, res):
        res.success, res.message = self.fleet.cancel(req.task_id, req.reason)
        return res

    def on_reserve(self, req, res):
        z = self.fleet.zones
        if req.zone not in z.zones:
            res.granted, res.queue_position, res.holder = False, -1, "unknown zone"
            return res
        if req.release:
            z.release(req.zone, req.robot_id, self.fleet.now)
            res.granted, res.queue_position = True, 0
        else:
            r = z.try_reserve(req.zone, req.robot_id, self.fleet.now)
            res.granted, res.queue_position = r.granted, r.queue_position
        res.holder = ",".join(z.holder_of(req.zone))
        return res

    def on_inject(self, msg):
        try:
            text = apply_injection(self.fleet, json.loads(msg.data))
        except Exception as e:  # 잘못된 JSON 등
            text = f"주입 실패: {e}"
        self.get_logger().warn(f"[고장 주입] {text}")

    # ---------- 주기 ----------
    def tick(self):
        self.fleet.tick(self.dt * self.scale)
        for a in self.adapters.values():
            a.tick()
        new = self.fleet.events[self.sent_events:]
        for e in new:
            self.pub_events.publish(String(data=json.dumps(e, ensure_ascii=False)))
            self.log_w.writerow(e)
            if e["type"] in ("ZONE_CONFLICT", "DEADLOCK", "ROBOT_OFFLINE", "NO_ROUTE", "ROBOT_ERROR",
                             "ZONE_WAIT_LONG", "TASK_FAILED", "SEGMENT_FAILED"):
                self.get_logger().warn(f"{e['type']} {e['robot']} {e['detail']}")
        if new:
            self.log_f.flush()
        self.sent_events = len(self.fleet.events)

    def publish_state(self):
        snap = self.fleet.snapshot()
        self.pub_json.publish(String(data=json.dumps(snap, ensure_ascii=False)))
        st = FleetState(stamp=sec_to_msg(self.fleet.now))
        for r in snap["robots"]:
            st.robots.append(RobotStatus(robot_id=r["robot_id"], stamp=st.stamp,
                                         pose=Pose2D(x=r["x"], y=r["y"],
                                                     theta=self.fleet.robots[r["robot_id"]].yaw),
                                         floor=r["floor"], node=r["node"], battery=float(r["battery"]),
                                         state=r["state"], task_id=r["task_id"], detail=r["detail"],
                                         errors=r["errors"]))
        for t in snap["tasks"]:
            st.tasks.append(FleetTask(task_id=t["task_id"], type=t["type"], targets=t["targets"],
                                      priority=t["priority"], status=t["status"], robot_id=t["robot_id"],
                                      requested_by=t["requested_by"], created=sec_to_msg(t["created"]),
                                      result=t["result"]))
        self.pub_state.publish(st)
        self.publish_markers(snap)

    def publish_markers(self, snap):
        arr = MarkerArray()
        mid = 0
        for r in snap["robots"]:
            if r["floor"] != "1F":
                continue
            c = STATE_COLOR.get(r["state"], (1, 1, 1))
            m = Marker(type=Marker.CYLINDER, action=Marker.ADD, id=mid, ns="robots")
            m.header.frame_id = "map"
            m.pose.position = Point(x=r["x"], y=r["y"], z=0.15)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.45, 0.45, 0.3
            m.color = ColorRGBA(r=c[0], g=c[1], b=c[2], a=0.9)
            arr.markers.append(m)
            mid += 1
            t = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, id=mid, ns="labels")
            t.header.frame_id = "map"
            t.pose.position = Point(x=r["x"], y=r["y"], z=0.6)
            t.pose.orientation.w = 1.0
            t.scale.z = 0.25
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            t.text = f"{r['robot_id']} {r['state']} {r['battery']:.0%}"
            arr.markers.append(t)
            mid += 1
        for name, z in self.fleet.layout.zones.items():
            held = snap["zones"][name]["holders"]
            m = Marker(type=Marker.LINE_STRIP, action=Marker.ADD, id=mid, ns="zones")
            m.header.frame_id = "map"
            m.pose.orientation.w = 1.0
            m.scale.x = 0.05
            m.color = ColorRGBA(r=0.9, g=0.3, b=0.1, a=0.9) if held else ColorRGBA(r=0.3, g=0.8, b=0.3, a=0.6)
            m.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in z["polygon"] + [z["polygon"][0]]]
            arr.markers.append(m)
            mid += 1
        self.pub_markers.publish(arr)

    def destroy_node(self):
        self.log_f.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = FleetManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
