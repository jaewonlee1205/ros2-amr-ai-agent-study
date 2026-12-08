"""공유 구역 예약 관리 (ROS 비의존).

좁은 통로, 교차로, 엘리베이터처럼 동시에 한 대(capacity)만 들어갈 수 있는 곳을 '구역'으로 정의하고
진입 전에 예약하게 한다. 현장 관제에서 가장 많이 쓰는 교통 제어 방식이다.

규칙
  - capacity 만큼만 점유(holder) 가능. 나머지는 도착 순서대로 대기열(FIFO)
  - 점유에는 임대 시간(lease)이 있다. 갱신(renew) 없이 시간이 지나면 자동 해제
    (로봇이 통신 두절된 채 구역을 계속 잡고 있어 전체가 멈추는 사고를 막는다)
  - 대기 그래프(누가 누구를 기다리는가)에 순환이 생기면 교착(deadlock)으로 보고한다
"""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class ZoneState:
    capacity: int = 1
    holders: dict = field(default_factory=dict)     # robot_id -> lease 만료 시각
    queue: list = field(default_factory=list)       # 대기 robot_id 순서


@dataclass
class ReserveResult:
    granted: bool
    queue_position: int      # 0 = 점유 중, 1 이상 = 대기 순번
    holders: list


class ZoneManager:
    def __init__(self, zones: dict, lease_sec: float = 60.0):
        self.zones = {name: ZoneState(capacity=int(z.get("capacity", 1))) for name, z in zones.items()}
        self.lease_sec = lease_sec
        self.log: list[tuple] = []     # (t, event, zone, robot)

    # ------------------------------------------------------------------
    # 구역 예약
    #   - 이미 점유 중이면 lease 갱신 후 granted
    #   - 빈 자리가 있고 (대기열이 비었거나 내가 대기열 맨 앞) 이면 점유
    #   - 아니면 대기열에 (중복 없이) 넣고 순번 반환
    # ------------------------------------------------------------------
    def try_reserve(self, zone: str, robot: str, now: float) -> ReserveResult:
        z = self.zones[zone]
        if robot in z.holders:
            z.holders[robot] = now + self.lease_sec
            return ReserveResult(True, 0, list(z.holders))
        has_room = len(z.holders) < z.capacity
        first_in_line = not z.queue or z.queue[0] == robot
        if has_room and first_in_line:
            if z.queue and z.queue[0] == robot:
                z.queue.pop(0)
            z.holders[robot] = now + self.lease_sec
            self.log.append((now, "GRANT", zone, robot))
            return ReserveResult(True, 0, list(z.holders))
        if robot not in z.queue:
            z.queue.append(robot)
            self.log.append((now, "WAIT", zone, robot))
        return ReserveResult(False, z.queue.index(robot) + 1, list(z.holders))

    # ------------------------------------------------------------------
    # 구역 해제 (점유 중이면 해제, 대기 중이면 대기열에서 제거)
    # ------------------------------------------------------------------
    def release(self, zone: str, robot: str, now: float) -> bool:
        z = self.zones[zone]
        if robot in z.holders:
            del z.holders[robot]
            self.log.append((now, "RELEASE", zone, robot))
            return True
        if robot in z.queue:
            z.queue.remove(robot)
            self.log.append((now, "DEQUEUE", zone, robot))
            return True
        return False

    def release_all(self, robot: str, now: float):
        for name in self.zones:
            self.release(name, robot, now)

    def expire(self, now: float) -> list:
        """lease 가 끝난 점유를 해제하고 (zone, robot) 목록을 돌려준다."""
        expired = []
        for name, z in self.zones.items():
            for robot, until in list(z.holders.items()):
                if until < now:
                    del z.holders[robot]
                    expired.append((name, robot))
                    self.log.append((now, "EXPIRE", name, robot))
        return expired

    def holder_of(self, zone: str) -> list:
        return list(self.zones[zone].holders)

    # ------------------------------------------------------------------
    # 교착 탐지: 로봇 A 가 기다리는 구역을 B 가 점유하고, B 가 기다리는 구역을 A 가 점유 -> 순환
    # ------------------------------------------------------------------
    def wait_for_graph(self) -> dict:
        g: dict = {}
        for z in self.zones.values():
            for waiter in z.queue:
                g.setdefault(waiter, set()).update(z.holders)
        return g

    def find_deadlock(self) -> list | None:
        g = self.wait_for_graph()
        visited, stack = set(), []

        def dfs(u):
            if u in stack:
                return stack[stack.index(u):]
            if u in visited:
                return None
            visited.add(u)
            stack.append(u)
            for v in g.get(u, ()):
                cyc = dfs(v)
                if cyc:
                    return cyc
            stack.pop()
            return None

        for node in list(g):
            cyc = dfs(node)
            if cyc:
                return cyc
        return None

    def snapshot(self) -> dict:
        return {name: {"holders": list(z.holders), "queue": list(z.queue), "capacity": z.capacity}
                for name, z in self.zones.items()}
