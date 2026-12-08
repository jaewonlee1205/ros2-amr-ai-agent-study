"""경량 Fleet Manager 엔진. ROS 에 의존하지 않는 순수 클래스 (단위 테스트 대상). 12회차.

  작업 큐      : 제출 -> QUEUED -> ASSIGNED -> RUNNING -> DONE / FAILED / CANCELLED
  할당         : 우선순위 높은 작업부터, 비용(예상 이동 시간 + 배터리 + 상태)이 가장 낮은 로봇
  교통 제어    : 구역 예약(zones.ZoneManager), 교착 탐지
  공유 자원    : 엘리베이터(elevator.Elevator)
  상태 감시    : 하트비트 끊김 -> OFFLINE, 수행 중 작업 재할당
  로봇 두 종류 : sim  = 모의 로봇. 엔진이 경로 그래프 위에서 직접 움직인다 (배속 실행, 시험용)
                 nav2 = 외부 로봇 (Gazebo 의 Nav2 로봇, 실제 로봇). 엔진은 "어디까지 가도 된다" 는 구간(segment)만
                        정해 주고, 어댑터(fleet_manager_node)가 Nav2 로 주행시킨 뒤 도착·실패를 알려 준다.
                        구간은 다음 예약 구역 직전까지다 (VDA 5050 의 released base 와 같은 생각).

ROS 노드(fleet_manager_node), REST API(fleet_api), 에이전트(13) 시험이 모두 이 클래스를 쓴다.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

from amr_nav.layout import Layout
from amr_fleet.elevator import Elevator
from amr_fleet.zones import ZoneManager
from amr_nav.route_core import RouteConditions, edge_key, plan_route

TASK_TYPES = {"goto", "patrol", "inspect", "transport", "charge"}


@dataclass
class Robot:
    robot_id: str
    node: str
    x: float
    y: float
    floor: str = "1F"
    yaw: float = 0.0
    battery: float = 1.0
    state: str = "IDLE"          # IDLE, BUSY, WAITING, CHARGING, ERROR, OFFLINE
    task_id: str = ""
    detail: str = ""
    errors: list = field(default_factory=list)
    last_seen: float = 0.0
    route: list = field(default_factory=list)
    held: set = field(default_factory=set)
    speed: float = 0.22              # m/s (Waffle 평균 주행 속도)
    home: str = "dock_1"             # 충전할 도크
    external: bool = False           # True = Nav2 로봇 (어댑터가 주행)
    segment: list = field(default_factory=list)   # 외부 로봇에 허가한 구간 (노드 목록). 비면 대기
    segment_seq: int = 0             # 구간이 바뀔 때마다 1 증가 (어댑터가 새 구간인지 판단)
    heartbeat_lost: bool = False     # 고장 주입: 통신 두절
    stuck: bool = False              # 고장 주입: 주행 불가
    dwell_until: float = 0.0
    lift_phase: str = ""
    waiting_since: float = 0.0


@dataclass
class Task:
    task_id: str
    type: str
    targets: list
    priority: int = 5
    status: str = "QUEUED"
    robot_id: str = ""
    requested_by: str = "operator"
    created: float = 0.0
    started: float = 0.0
    finished: float = 0.0
    result: str = ""
    step: int = 0
    attempts: int = 0


@dataclass
class FleetConfig:
    w_time: float = 1.0          # 예상 이동 시간(s) 가중치
    w_battery: float = 100.0     # (1 - 배터리) 가중치
    min_battery: float = 0.25    # 이보다 낮은 로봇은 할당 제외
    low_battery: float = 0.30    # 유휴 상태에서 이보다 낮으면 자동 충전
    charge_rate: float = 0.01    # 초당 충전량
    drain_per_m: float = 0.004
    heartbeat_timeout: float = 5.0
    zone_lease: float = 60.0
    dwell_inspect: float = 3.0
    wait_alert: float = 60.0     # 구역 대기가 이 시간을 넘으면 경고 이벤트
    traffic_control: bool = True # False 면 구역 예약 없이 주행 (교통 제어 효과 비교용)
    vacate_zones: bool = True    # 작업을 구역(좁은 통로) 안에서 마치면 가장 가까운 구역 밖 노드로 빠져나간다


# ----------------------------------------------------------------------
# 할당 비용 함수
#   예상 이동 시간 + 배터리 부족분 벌점. 할당 불가(오프라인·오류·저전력·경로 없음)면 None
# ----------------------------------------------------------------------
def task_cost(fleet: "Fleet", robot: Robot, task: Task) -> float | None:
    cfg = fleet.cfg
    if robot.state not in ("IDLE", "CHARGING") or robot.heartbeat_lost:
        return None
    if robot.state == "CHARGING" and robot.battery < 0.6:
        return None
    if robot.battery < cfg.min_battery and task.type != "charge":   # 충전 작업은 저전력 로봇도 받아야 한다
        return None
    first = task.targets[0]
    route = fleet.plan(robot.node, first, robot=robot)
    if route is None:
        return None
    return cfg.w_time * route.est_time + cfg.w_battery * (1.0 - robot.battery)


# ----------------------------------------------------------------------
# 탐욕 할당
#   우선순위 높은 순(같으면 먼저 들어온 순)으로, 아직 이번 회차에 배정되지 않은 로봇 중 최소 비용 로봇
#   반환: [(task_id, robot_id, cost), ...]
# ----------------------------------------------------------------------
def assign_tasks(fleet: "Fleet") -> list:
    pairs = []
    taken = set()
    queued = sorted((t for t in fleet.tasks.values() if t.status == "QUEUED"),
                    key=lambda t: (-t.priority, t.created))
    for task in queued:
        best = None
        for robot in fleet.robots.values():
            if robot.robot_id in taken:
                continue
            if task.robot_id and task.robot_id != robot.robot_id:   # 지정 로봇 요청
                continue
            c = task_cost(fleet, robot, task)
            if c is not None and (best is None or c < best[1]):
                best = (robot.robot_id, c)
        if best:
            taken.add(best[0])
            pairs.append((task.task_id, best[0], round(best[1], 1)))
    return pairs


class Fleet:
    def __init__(self, layout: Layout, cfg: FleetConfig | None = None):
        self.layout = layout
        self.cfg = cfg or FleetConfig()
        self.robots: dict[str, Robot] = {}
        self.tasks: dict[str, Task] = {}
        self.zones = ZoneManager(layout.zones, self.cfg.zone_lease)
        self.elevator = Elevator()
        self.blocked_edges: set = set()
        self.closed_zones: set = set()
        self.events: list[dict] = []
        self.now = 0.0
        self._ids = itertools.count(1)
        self._wait_alerted: set = set()
        self._last_deadlock = None
        self._in_conflict: set = set()
        self.conflicts = 0

    # ---------------- 기본 ----------------
    def event(self, kind: str, robot: str = "", task: str = "", detail: str = ""):
        self.events.append({"t": round(self.now, 2), "type": kind, "robot": robot, "task": task, "detail": detail})

    def add_robot(self, robot_id: str, node: str, battery: float = 1.0, external: bool = False,
                  home: str = "") -> Robot:
        n = self.layout.nodes[node]
        r = Robot(robot_id, node, n.x, n.y, n.floor, battery=battery, last_seen=self.now, external=external,
                  home=home or (node if node.startswith("dock") else "dock_1"))
        self.robots[robot_id] = r
        self.event("ROBOT_ADDED", robot_id, detail=f"{node} ({'nav2' if external else 'sim'})")
        return r

    def plan(self, start: str, goal: str, extra_closed: set | None = None, robot: Robot | None = None):
        closed = set(self.closed_zones) | (extra_closed or set())
        if robot is not None and robot.external:
            closed.add("lift")           # 외부(Gazebo) 로봇은 가상 엘리베이터·2층에 갈 수 없다
        cond = RouteConditions(blocked_edges=set(self.blocked_edges), closed_zones=closed)
        return plan_route(self.layout, start, goal, cond)

    # ---------------- 외부 로봇 (어댑터가 부른다) ----------------
    def update_external(self, robot_id: str, x: float, y: float, yaw: float = 0.0, battery: float | None = None):
        """위치·배터리 보고 = 하트비트."""
        r = self.robots[robot_id]
        r.x, r.y, r.yaw = x, y, yaw
        if battery is not None:
            r.battery = battery
        r.last_seen = self.now
        if not r.segment:
            r.node = self.layout.nearest_node(x, y, r.floor)

    def segment_done(self, robot_id: str, ok: bool, reason: str = ""):
        """어댑터가 구간 주행을 마쳤을 때. 실패면 막힌 간선을 닫고 다시 계획한다."""
        r = self.robots[robot_id]
        seg, r.segment = r.segment, []
        if not seg:
            return
        if ok:
            for node in seg:
                if r.route and r.route[0] == node:
                    r.route.pop(0)
            r.node = seg[-1]
            n = self.layout.nodes[r.node]
            r.x, r.y = n.x, n.y
            nxt_zone = ""
            if r.route:
                ne = self._edge(r.node, r.route[0])
                nxt_zone = ne.zone if ne else ""
            self._release_unneeded(r, nxt_zone)
            return
        # 구간 안에서 마지막으로 지난 노드와 그다음 노드 사이를 막힌 간선으로 본다
        path = [r.node] + seg
        here = self.layout.nearest_node(r.x, r.y, r.floor)
        if here in path and path.index(here) < len(path) - 1:
            i = path.index(here)
            a, b = here, path[i + 1]
            for node in path[1:i + 1]:
                if r.route and r.route[0] == node:
                    r.route.pop(0)
        else:
            a, b = r.node, seg[0]
        self.block_edge(a, b)
        r.node = a
        self.event("SEGMENT_FAILED", r.robot_id, r.task_id, f"{a}->{b} {reason}")
        t = self.tasks.get(r.task_id)
        if t:
            t.attempts += 1
            if t.attempts > 2:
                self._finish(t, False, f"주행 실패 반복: {reason}")
            else:
                self._start_leg(r, t)

    def _next_segment(self, r: Robot):
        """외부 로봇: 예약이 필요한 다음 구역 직전까지(또는 그 구역을 예약했으면 구역 끝까지)를 구간으로 허가."""
        seg, cur = [], r.node
        for nxt in r.route:
            e = self._edge(cur, nxt)
            if e is None or edge_key(cur, nxt) in self.blocked_edges:
                break
            if e.zone and e.zone not in r.held and self.cfg.traffic_control:
                res = self.zones.try_reserve(e.zone, r.robot_id, self.now)
                if not res.granted:
                    if not seg and r.state != "WAITING":
                        r.state = "WAITING"
                        r.detail = f"{e.zone} 진입 대기 ({res.queue_position}번째, 점유 {res.holders})"
                        r.waiting_since = self.now
                        self.event("ZONE_WAIT", r.robot_id, r.task_id, r.detail)
                    break
                r.held.add(e.zone)
                if r.state == "WAITING":
                    self.event("ZONE_ENTER", r.robot_id, r.task_id, e.zone)
            seg.append(nxt)
            cur = nxt
        if seg:
            r.segment = seg
            r.segment_seq += 1
            r.state = "BUSY"
            r.detail = f"{' -> '.join([r.node] + seg)} 주행"
            self.event("SEGMENT", r.robot_id, r.task_id, r.detail)

    # ---------------- 작업 ----------------
    def submit(self, type_: str, targets: list, priority: int = 5, robot_id: str = "",
               requested_by: str = "operator") -> tuple[bool, str, str]:
        if type_ not in TASK_TYPES:
            return False, "", f"알 수 없는 작업 유형 {type_}"
        if type_ == "charge" and not targets:
            targets = [self.robots[robot_id].home if robot_id in self.robots else "dock_1"]
        resolved = []
        for t in targets:
            k = self.layout.resolve_place(t)
            if k is None:
                return False, "", f"알 수 없는 장소 {t}"
            resolved.append(k)
        if not resolved:
            return False, "", "목표 장소가 없습니다"
        if robot_id and robot_id not in self.robots:
            return False, "", f"알 수 없는 로봇 {robot_id}"
        tid = f"T{next(self._ids):04d}"
        self.tasks[tid] = Task(tid, type_, resolved, int(priority), robot_id=robot_id,
                               requested_by=requested_by, created=self.now)
        self.event("TASK_SUBMITTED", robot_id, tid, f"{type_} {resolved} p{priority} by {requested_by}")
        return True, tid, "접수"

    def cancel(self, task_id: str, reason: str = "") -> tuple[bool, str]:
        t = self.tasks.get(task_id)
        if t is None:
            return False, "없는 작업"
        if t.status in ("DONE", "FAILED", "CANCELLED"):
            return False, f"이미 {t.status}"
        if t.robot_id and t.status in ("ASSIGNED", "RUNNING"):
            r = self.robots[t.robot_id]
            r.route, r.task_id, r.state, r.detail = [], "", "IDLE", "작업 취소됨"
            self._release_unneeded(r)
        t.status, t.result, t.finished = "CANCELLED", reason, self.now
        self.event("TASK_CANCELLED", t.robot_id, task_id, reason)
        return True, "취소됨"

    def _finish(self, t: Task, ok: bool, result: str):
        t.status = "DONE" if ok else "FAILED"
        t.result, t.finished = result, self.now
        self.event("TASK_DONE" if ok else "TASK_FAILED", t.robot_id, t.task_id, result)
        r = self.robots.get(t.robot_id)
        if r and r.task_id == t.task_id:
            r.task_id, r.route = "", []
            if r.state not in ("CHARGING", "OFFLINE", "ERROR"):
                r.state, r.detail = "IDLE", result
                self._vacate(r)

    def _vacate(self, r: Robot):
        """좁은 통로 안 정차 금지 규칙: 구역 밖의 가장 가까운 노드로 빠져나간다."""
        zone = self.layout.zone_at(r.x, r.y)
        if not self.cfg.vacate_zones or not zone or zone == "lift":
            return
        best = None
        for e in self.layout.adj[r.node]:
            for nxt in (e.b,):
                n = self.layout.nodes[nxt]
                if self.layout.zone_at(n.x, n.y) != zone and n.floor == r.floor:
                    route = self.plan(r.node, nxt, robot=r)
                    if route and (best is None or route.est_time < best.est_time):
                        best = route
        if best is None:          # 인접 노드가 모두 구역 안이면 두 단계까지 탐색
            for name, n in self.layout.nodes.items():
                if n.floor == r.floor and self.layout.zone_at(n.x, n.y) != zone:
                    route = self.plan(r.node, name, robot=r)
                    if route and (best is None or route.est_time < best.est_time):
                        best = route
        if best:
            r.route, r.state, r.detail = best.nodes[1:], "BUSY", f"{zone} 비우기 -> {best.nodes[-1]}"
            self.event("VACATE", r.robot_id, detail=r.detail)

    def _start_leg(self, r: Robot, t: Task) -> bool:
        route = self.plan(r.node, t.targets[t.step], robot=r)
        if route is None:
            r.state, r.detail = "ERROR", f"{t.targets[t.step]} 경로 없음"
            if "NO_ROUTE" not in r.errors:
                r.errors.append("NO_ROUTE")
            self.event("NO_ROUTE", r.robot_id, t.task_id, r.detail)
            return False
        r.route = route.nodes[1:]
        r.state, r.detail = "BUSY", f"{t.targets[t.step]} 이동 ({route.reason or '기준 경로'})"
        return True

    # ---------------- 고장 주입 (실습용) ----------------
    def block_edge(self, a: str, b: str):
        self.blocked_edges.add(edge_key(a, b))
        self.event("EDGE_BLOCKED", detail=f"{a}-{b}")

    def unblock_edge(self, a: str, b: str):
        self.blocked_edges.discard(edge_key(a, b))
        self.event("EDGE_UNBLOCKED", detail=f"{a}-{b}")

    # ---------------- 주기 처리 ----------------
    def tick(self, dt: float):
        self.now += dt
        self._renew_leases()
        for zone, robot in self.zones.expire(self.now):
            if robot in self.robots:
                self.robots[robot].held.discard(zone)
            self.event("ZONE_EXPIRED", robot, detail=f"{zone} lease 만료로 강제 해제")
        self._check_heartbeat()
        for task_id, robot_id, cost in assign_tasks(self):
            t, r = self.tasks[task_id], self.robots[robot_id]
            t.status, t.robot_id, t.started, t.step = "RUNNING", robot_id, self.now, 0
            r.task_id = task_id
            self.event("TASK_ASSIGNED", robot_id, task_id, f"cost {cost}")
            if r.state == "CHARGING":
                r.state = "IDLE"
            self._start_leg(r, t)
        self.elevator.tick(self.now)
        for r in self.robots.values():
            self._step_robot(r, dt)
        cyc = self.zones.find_deadlock()
        if cyc and cyc != self._last_deadlock:
            self.event("DEADLOCK", ",".join(cyc), detail=str(self.zones.wait_for_graph()))
        self._last_deadlock = cyc
        self._check_conflicts()

    def _check_conflicts(self):
        """KPI: 공유 구역 진입 충돌. 구역 다각형 안에 capacity 보다 많은 로봇이 있으면 1건 (지속되는 동안 1번만 셈)."""
        for name, z in self.layout.zones.items():
            if name == "lift":
                continue
            inside = sorted(r.robot_id for r in self.robots.values()
                            if r.floor == "1F" and self.layout.zone_at(r.x, r.y) == name)
            if len(inside) > int(z.get("capacity", 1)):
                if name not in self._in_conflict:
                    self._in_conflict.add(name)
                    self.conflicts += 1
                    self.event("ZONE_CONFLICT", ",".join(inside), detail=f"{name} 동시 진입 {len(inside)}대")
            else:
                self._in_conflict.discard(name)

    def _check_heartbeat(self):
        for r in self.robots.values():
            if r.external:                      # 외부 로봇은 위치 보고(update_external)가 하트비트다
                r.heartbeat_lost = self.now - r.last_seen > self.cfg.heartbeat_timeout
                if not r.heartbeat_lost and r.state == "OFFLINE":
                    r.state, r.detail = "IDLE", "통신 복구"
                    self.event("ROBOT_ONLINE", r.robot_id)
                if not r.heartbeat_lost:
                    continue
            if not r.heartbeat_lost:
                r.last_seen = self.now
                if r.state == "OFFLINE":
                    r.state, r.detail = "IDLE", "통신 복구"
                    self.event("ROBOT_ONLINE", r.robot_id)
            elif self.now - r.last_seen > self.cfg.heartbeat_timeout and r.state != "OFFLINE":
                r.state, r.detail = "OFFLINE", f"{self.now - r.last_seen:.0f}s 하트비트 없음"
                self.event("ROBOT_OFFLINE", r.robot_id, r.task_id, r.detail)
                if r.task_id:      # 작업 재할당. 구역 점유는 lease 만료까지 유지된다 (안전 쪽 선택)
                    t = self.tasks[r.task_id]
                    t.status, t.robot_id, t.attempts = "QUEUED", "", t.attempts + 1
                    self.event("TASK_REQUEUED", r.robot_id, t.task_id, "로봇 오프라인")
                    r.task_id, r.route, r.segment = "", [], []

    def _renew_leases(self):
        """점유 구역 임대 갱신.
        통신 중인 로봇은 매 주기 갱신한다. 통신 두절 로봇은 마지막으로 알려진 위치가 그 구역 안이면 갱신을 계속한다
        (구역 안에 실제로 서 있을 수 있으므로 자동 해제하지 않는다 -> 운영자가 현장 확인 후 release_zone).
        구역 밖에서 두절되었으면 갱신하지 않아 lease 만료로 풀린다."""
        for r in self.robots.values():
            for z in list(r.held):
                if not r.heartbeat_lost or self.layout.zone_at(r.x, r.y) == z:
                    self.zones.try_reserve(z, r.robot_id, self.now)

    def release_zone_manual(self, zone: str, robot: str) -> bool:
        """운영자 수동 해제 (현장에서 로봇을 치웠거나 구역 밖임을 확인한 뒤)."""
        ok = self.zones.release(zone, robot, self.now)
        if robot in self.robots:
            self.robots[robot].held.discard(zone)
        if ok:
            self.event("ZONE_RELEASED_MANUAL", robot, detail=f"{zone} 운영자 해제")
        return ok

    def _release_unneeded(self, r: Robot, next_zone: str = ""):
        here = self.layout.zone_at(r.x, r.y)       # 구역 안에 정차한 로봇은 그 구역을 계속 점유한다
        for z in list(r.held):
            if z != next_zone and z != here:
                self.zones.release(z, r.robot_id, self.now)
                r.held.discard(z)

    def _edge(self, a: str, b: str):
        for e in self.layout.adj[a]:
            if e.b == b:
                return e
        return None

    def _step_robot(self, r: Robot, dt: float):
        if r.state == "OFFLINE" or r.heartbeat_lost:
            return
        # 충전 (외부 로봇은 배터리 값을 어댑터가 보고한다)
        if r.state == "CHARGING":
            if not r.external:
                r.battery = min(1.0, r.battery + self.cfg.charge_rate * dt)
            if r.battery >= 0.95:
                r.state, r.detail = "IDLE", "충전 완료"
                self.event("CHARGE_DONE", r.robot_id, detail=f"{r.battery:.0%}")
            return
        # 유휴 + 저전력 -> 자동 충전 작업 생성
        if r.state == "IDLE" and not r.task_id and r.battery < self.cfg.low_battery:
            if not any(t.robot_id == r.robot_id and t.type == "charge" and t.status in ("QUEUED", "RUNNING")
                       for t in self.tasks.values()):
                self.submit("charge", [r.home], priority=8, robot_id=r.robot_id, requested_by="auto")
            return
        if not r.route:
            if r.task_id and r.state in ("BUSY", "WAITING"):
                self._arrived(r)
            elif not r.task_id and r.state in ("BUSY", "WAITING"):
                r.state, r.detail = "IDLE", f"대기 ({r.node})"      # 구역 비우기 이동 완료
            return
        if r.dwell_until > self.now:
            return
        if r.external:                      # 외부 로봇: 구간 허가만 하고 주행은 어댑터가 한다
            if not r.segment:
                self._next_segment(r)
            return
        nxt = r.route[0]
        e = self._edge(r.node, nxt)
        if e is None or edge_key(r.node, nxt) in self.blocked_edges:
            t = self.tasks.get(r.task_id)
            self.event("REROUTE", r.robot_id, r.task_id, f"{r.node}-{nxt} 막힘")
            if t:
                self._start_leg(r, t)
            return
        # 구역 예약
        if e.zone and e.zone not in r.held and self.cfg.traffic_control:
            if e.zone == "lift":
                pass          # 엘리베이터 구간은 아래에서 별도 처리
            else:
                res = self.zones.try_reserve(e.zone, r.robot_id, self.now)
                if not res.granted:
                    if r.state != "WAITING":
                        r.state = "WAITING"
                        r.detail = f"{e.zone} 진입 대기 ({res.queue_position}번째, 점유 {res.holders})"
                        r.waiting_since = self.now
                        self.event("ZONE_WAIT", r.robot_id, r.task_id, r.detail)
                    elif self.now - r.waiting_since > self.cfg.wait_alert and (r.robot_id, e.zone) not in self._wait_alerted:
                        self._wait_alerted.add((r.robot_id, e.zone))
                        self.event("ZONE_WAIT_LONG", r.robot_id, r.task_id,
                                   f"{e.zone} {self.now - r.waiting_since:.0f}s 대기")
                    return
                r.held.add(e.zone)
                self._wait_alerted.discard((r.robot_id, e.zone))
                if r.state == "WAITING":
                    self.event("ZONE_ENTER", r.robot_id, r.task_id, e.zone)
                r.state, r.detail = "BUSY", f"{e.zone} 통과 중"
        # 층간 이동 (엘리베이터)
        a, b = self.layout.nodes[r.node], self.layout.nodes[nxt]
        if a.floor != b.floor:
            self._ride_lift(r, a.floor, b.floor, nxt)
            return
        if r.stuck:
            r.detail = "주행 불가 (고장 주입)"
            return
        # 이동
        speed = r.speed * self.layout.speed_limit_at(r.x, r.y) / 100.0
        dx, dy = b.x - r.x, b.y - r.y
        dist = math.hypot(dx, dy)
        step = speed * dt
        r.yaw = math.atan2(dy, dx) if dist > 1e-6 else r.yaw
        if step >= dist:
            r.x, r.y, r.node = b.x, b.y, nxt
            r.route.pop(0)
            r.battery = max(0.0, r.battery - dist * self.cfg.drain_per_m)
            nxt_zone = ""
            if r.route:
                ne = self._edge(r.node, r.route[0])
                nxt_zone = ne.zone if ne else ""
            self._release_unneeded(r, nxt_zone)
        else:
            r.x += dx / dist * step
            r.y += dy / dist * step
            r.battery = max(0.0, r.battery - step * self.cfg.drain_per_m)

    def _ride_lift(self, r: Robot, src: str, dst: str, nxt: str):
        el = self.elevator
        if r.stuck and r.lift_phase in ("", "CALLED"):
            r.detail = "주행 불가로 엘리베이터 탑승 못함"      # 호출해 둔 요청은 엘리베이터가 시간 초과로 취소한다
            return
        if r.lift_phase == "":
            pos = el.request(r.robot_id, src, dst, self.now)
            r.lift_phase, r.state, r.detail = "CALLED", "WAITING", f"엘리베이터 호출 (대기 {pos})"
            self.event("LIFT_CALL", r.robot_id, r.task_id, f"{src}->{dst}")
        elif r.lift_phase == "CALLED":
            if el.door_open_for(r.robot_id) == "BOARD":
                el.enter(r.robot_id, self.now)
                r.lift_phase, r.state, r.detail = "RIDING", "BUSY", f"엘리베이터 탑승 {src}->{dst}"
                self.event("LIFT_BOARD", r.robot_id, r.task_id, src)
            elif el.position(r.robot_id) == -1:      # 탑승 시간 초과로 취소됨 -> 다시 호출
                r.lift_phase = ""
        elif r.lift_phase == "RIDING" and el.door_open_for(r.robot_id) == "ALIGHT":
            el.exit(r.robot_id, self.now)
            n = self.layout.nodes[nxt]
            r.node, r.floor, r.x, r.y = nxt, n.floor, n.x, n.y
            r.route.pop(0)
            r.lift_phase, r.detail = "", f"{n.floor} 도착"
            self.event("LIFT_ALIGHT", r.robot_id, r.task_id, n.floor)

    def _arrived(self, r: Robot):
        t = self.tasks[r.task_id]
        if t.type in ("inspect", "patrol") and r.dwell_until <= 0:
            r.dwell_until = self.now + self.cfg.dwell_inspect     # 점검 동작 시간 모사
            r.detail = f"{t.targets[t.step]} 점검 중"
            return
        if r.dwell_until > self.now:
            return
        r.dwell_until = 0.0
        self.event("WAYPOINT_REACHED", r.robot_id, t.task_id, t.targets[t.step])
        t.step += 1
        if t.step < len(t.targets):
            self._start_leg(r, t)
            return
        if t.type == "charge":
            self._finish(t, True, "도크 도착, 충전 시작")
            r.state, r.detail = "CHARGING", "충전 중"
            self.event("CHARGE_START", r.robot_id, t.task_id, f"{r.battery:.0%}")
            return
        self._finish(t, True, f"{' -> '.join(t.targets)} 완료")

    # ---------------- 조회 ----------------
    def snapshot(self) -> dict:
        return {
            "t": round(self.now, 1),
            "robots": [{"robot_id": r.robot_id, "kind": "nav2" if r.external else "sim",
                        "state": r.state, "node": r.node, "floor": r.floor,
                        "x": round(r.x, 2), "y": round(r.y, 2), "battery": round(r.battery, 3),
                        "task_id": r.task_id, "detail": r.detail, "errors": list(r.errors),
                        "held_zones": sorted(r.held)} for r in self.robots.values()],
            "tasks": [{"task_id": t.task_id, "type": t.type, "targets": t.targets, "priority": t.priority,
                       "status": t.status, "robot_id": t.robot_id, "requested_by": t.requested_by,
                       "created": round(t.created, 1), "finished": round(t.finished, 1), "result": t.result}
                      for t in self.tasks.values()],
            "zones": self.zones.snapshot(),
            "elevator": self.elevator.snapshot(),
            "blocked_edges": sorted("-".join(sorted(e)) for e in self.blocked_edges),
        }

    def recent_events(self, robot_id: str = "", n: int = 20) -> list:
        ev = [e for e in self.events if not robot_id or robot_id in e["robot"].split(",")]
        return ev[-n:]
