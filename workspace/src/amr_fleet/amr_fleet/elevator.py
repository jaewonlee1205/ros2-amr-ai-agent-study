"""가상 엘리베이터 (ROS 비의존).

현장 AMR 엘리베이터 연동은 보통 '호출 -> 도착·문 열림 신호 -> 로봇 탑승 완료 통보 -> 목적층 이동 ->
문 열림 -> 하차 완료 통보' 순서의 신호 교환(I/O 또는 API)으로 이루어진다.
이 클래스는 그 상태 기계를 시간 기반으로 모사한다. 실제 연동 시에는 같은 인터페이스 뒤에 PLC·API 어댑터를 둔다.

상태: IDLE -> MOVING -> DOOR_OPEN(탑승 대기) -> MOVING -> DOOR_OPEN(하차 대기) -> IDLE
안전 규칙: 문 열림 대기 시간(door_timeout) 안에 탑승하지 않으면 요청 취소 (다른 층 사용자 무한 대기 방지)
"""
from __future__ import annotations

from dataclasses import dataclass

IDLE, MOVING, DOOR_OPEN = "IDLE", "MOVING", "DOOR_OPEN"


@dataclass
class LiftRequest:
    robot: str
    src: str
    dst: str
    created: float


class Elevator:
    def __init__(self, floor: str = "1F", travel_time: float = 15.0, door_timeout: float = 30.0):
        self.floor = floor
        self.state = IDLE
        self.travel_time = travel_time
        self.door_timeout = door_timeout
        self.queue: list[LiftRequest] = []
        self.active: LiftRequest | None = None
        self.phase = ""          # TO_PICKUP, BOARDING, TO_DEST, ALIGHTING
        self.occupant: str | None = None
        self.t_phase = 0.0
        self.target_floor = floor
        self.log: list[tuple] = []

    def request(self, robot: str, src: str, dst: str, now: float) -> int:
        if any(r.robot == robot for r in self.queue) or (self.active and self.active.robot == robot):
            return self.position(robot)
        self.queue.append(LiftRequest(robot, src, dst, now))
        self.log.append((now, "REQUEST", robot, f"{src}->{dst}"))
        return self.position(robot)

    def position(self, robot: str) -> int:
        if self.active and self.active.robot == robot:
            return 0
        for i, r in enumerate(self.queue):
            if r.robot == robot:
                return i + 1
        return -1

    def door_open_for(self, robot: str) -> str | None:
        """robot 이 지금 타거나 내려야 하면 'BOARD' / 'ALIGHT' 를 돌려준다."""
        if self.state != DOOR_OPEN or not self.active or self.active.robot != robot:
            return None
        return "BOARD" if self.phase == "BOARDING" else "ALIGHT" if self.phase == "ALIGHTING" else None

    def enter(self, robot: str, now: float) -> bool:
        if self.door_open_for(robot) != "BOARD":
            return False
        self.occupant = robot
        self._start_move(self.active.dst, "TO_DEST", now)
        self.log.append((now, "BOARD", robot, self.floor))
        return True

    def exit(self, robot: str, now: float) -> bool:
        if self.door_open_for(robot) != "ALIGHT":
            return False
        self.occupant = None
        self.log.append((now, "ALIGHT", robot, self.floor))
        self.active, self.phase, self.state = None, "", IDLE
        return True

    def _start_move(self, floor: str, phase: str, now: float):
        self.phase, self.t_phase, self.target_floor = phase, now, floor
        self.state = MOVING if floor != self.floor else DOOR_OPEN
        if self.state == DOOR_OPEN:
            self.phase = "BOARDING" if phase == "TO_PICKUP" else "ALIGHTING"

    def tick(self, now: float):
        if self.state == IDLE and self.queue:
            self.active = self.queue.pop(0)
            self._start_move(self.active.src, "TO_PICKUP", now)
        elif self.state == MOVING and now - self.t_phase >= self.travel_time:
            self.floor = self.target_floor
            self.state, self.t_phase = DOOR_OPEN, now
            self.phase = "BOARDING" if self.phase == "TO_PICKUP" else "ALIGHTING"
        elif self.state == DOOR_OPEN and self.phase == "BOARDING" and now - self.t_phase > self.door_timeout:
            self.log.append((now, "TIMEOUT", self.active.robot, "탑승 시간 초과로 요청 취소"))
            self.active, self.phase, self.state = None, "", IDLE

    def snapshot(self) -> dict:
        return {"floor": self.floor, "state": self.state, "phase": self.phase, "occupant": self.occupant,
                "active": self.active.robot if self.active else None, "queue": [r.robot for r in self.queue]}
