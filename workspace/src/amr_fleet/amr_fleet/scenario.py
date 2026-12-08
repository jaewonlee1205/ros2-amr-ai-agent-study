"""플릿 초기 구성과 고장 주입 명령 해석 (ROS 노드, 단독 실행 모드가 함께 쓴다)."""
from __future__ import annotations

import json

from amr_nav.layout import Layout
from amr_fleet.fleet_core import Fleet, FleetConfig

# 모의 로봇 기본 구성: (이름, 시작 노드, 배터리, 충전 도크)
DEFAULT_ROBOTS = [("robot1", "dock_1", 0.9, "dock_1"), ("robot2", "dock_2", 0.75, "dock_2"),
                  ("robot3", "packing", 0.55, "dock_1")]


def build_fleet(n_robots: int = 3, traffic_control: bool = True, layout: Layout | None = None) -> Fleet:
    """모의 로봇 n 대로 플릿을 만든다 (ROS 없이 시험할 때)."""
    f = Fleet(layout or Layout.load(), FleetConfig(traffic_control=traffic_control))
    for rid, node, bat, home in DEFAULT_ROBOTS[:n_robots]:
        f.add_robot(rid, node, bat, home=home)
    return f


def parse_robots(spec: str):
    """'robot1:nav2:dock_1,robot2:nav2:dock_2,robot3:sim:packing' -> [(이름, 종류, 시작 노드), ...]"""
    out = []
    for item in [x for x in spec.split(",") if x.strip()]:
        parts = item.strip().split(":")
        name = parts[0]
        kind = parts[1] if len(parts) > 1 else "sim"
        node = parts[2] if len(parts) > 2 else "dock_1"
        if kind not in ("sim", "nav2"):
            raise ValueError(f"로봇 종류는 sim 또는 nav2: {item}")
        out.append((name, kind, node))
    return out


def apply_injection(f: Fleet, cmd: dict) -> str:
    """고장 주입. 교육·시험용이며 운영 시스템에는 두지 않는다.

    {"op": "block", "edge": "aisle_B_mid-aisle_B_east"}   통로 막힘 (팔레트 적치)
    {"op": "unblock", "edge": "aisle_B_mid-aisle_B_east"}
    {"op": "offline", "robot": "robot2"}          통신 두절 (모의 로봇만. nav2 로봇은 실제로 보고가 끊겨야 한다)
    {"op": "online", "robot": "robot2"}
    {"op": "stuck", "robot": "robot1"}            주행 불가 (바퀴 끼임 등, 모의 로봇)
    {"op": "unstuck", "robot": "robot1"}
    {"op": "battery", "robot": "robot3", "level": 0.15}
    {"op": "release_zone", "zone": "aisle_A", "robot": "robot2"}  운영자 수동 구역 해제 (현장 확인 후)
    {"op": "close_zone", "zone": "aisle_B"}       시간대 통제
    {"op": "open_zone", "zone": "aisle_B"}
    """
    op = cmd.get("op")
    if op in ("block", "unblock"):
        a, b = cmd["edge"].split("-")
        (f.block_edge if op == "block" else f.unblock_edge)(a, b)
        return f"{op} {a}-{b}"
    r = f.robots.get(cmd.get("robot", ""))
    if op in ("offline", "online") and r:
        r.heartbeat_lost = op == "offline"
        return f"{r.robot_id} {op}"
    if op in ("stuck", "unstuck") and r:
        r.stuck = op == "stuck"
        if r.stuck:
            r.errors.append("DRIVE_STUCK")
            f.event("ROBOT_ERROR", r.robot_id, r.task_id, "DRIVE_STUCK 주행 불가")
        else:
            r.errors = [e for e in r.errors if e != "DRIVE_STUCK"]
        return f"{r.robot_id} {op}"
    if op == "battery" and r:
        r.battery = float(cmd["level"])
        return f"{r.robot_id} battery {r.battery:.0%}"
    if op == "release_zone":
        ok = f.release_zone_manual(cmd["zone"], cmd["robot"])
        return f"release {cmd['zone']} {cmd['robot']}: {'해제됨' if ok else '점유 기록 없음'}"
    if op in ("close_zone", "open_zone"):
        (f.closed_zones.add if op == "close_zone" else f.closed_zones.discard)(cmd["zone"])
        f.event("ZONE_CLOSED" if op == "close_zone" else "ZONE_OPENED", detail=cmd["zone"])
        return f"{op} {cmd['zone']}"
    return f"알 수 없는 명령: {json.dumps(cmd, ensure_ascii=False)}"
