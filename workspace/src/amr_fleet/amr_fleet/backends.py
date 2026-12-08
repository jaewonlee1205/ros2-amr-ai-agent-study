"""관제 API 백엔드.

EngineBackend : Fleet 엔진을 같은 프로세스에서 직접 구동 (ROS 없이 실행, 에이전트 개발·시험용)
RosBackend    : 실행 중인 fleet_manager 노드와 토픽·서비스로 연동 (ROS 환경)
"""
from __future__ import annotations

import json
import threading
import time

from amr_fleet.scenario import apply_injection


def places_of(layout) -> dict:
    return {k: {"x": p.x, "y": p.y, "floor": p.floor, "aliases": p.aliases} for k, p in layout.places.items()}


class EngineBackend:
    def __init__(self, fleet, time_scale: float = 1.0, dt: float = 0.1, start_thread: bool = True):
        self.fleet = fleet
        self.lock = threading.Lock()
        self.scale, self.dt = time_scale, dt
        self._stop = False
        if start_thread:
            threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while not self._stop:
            with self.lock:
                self.fleet.tick(self.dt * self.scale)
            time.sleep(self.dt)

    def step(self, seconds: float):
        """테스트용: 시뮬레이션 시간을 직접 진행."""
        with self.lock:
            for _ in range(int(seconds / self.dt)):
                self.fleet.tick(self.dt)

    def snapshot(self):
        with self.lock:
            return self.fleet.snapshot()

    def submit(self, type_, targets, priority=5, robot_id="", requested_by="api"):
        with self.lock:
            return self.fleet.submit(type_, targets, priority, robot_id, requested_by)

    def cancel(self, task_id, reason=""):
        with self.lock:
            return self.fleet.cancel(task_id, reason)

    def events(self, robot="", n=20):
        with self.lock:
            return self.fleet.recent_events(robot, n)

    def places(self):
        return places_of(self.fleet.layout)

    def inject(self, cmd):
        with self.lock:
            return apply_injection(self.fleet, cmd)


class RosBackend:
    """rclpy 노드 하나를 별도 스레드에서 spin 하면서 FastAPI 요청을 처리한다."""

    def __init__(self, node, layout):
        from std_msgs.msg import String

        from amr_interfaces.srv import CancelTask, SubmitTask

        self.node, self.layout = node, layout
        self._snap = {"robots": [], "tasks": [], "zones": {}, "elevator": {"floor": "", "state": "", "queue": []},
                      "blocked_edges": []}
        self._events: list = []
        self.SubmitTask, self.CancelTask, self.String = SubmitTask, CancelTask, String
        node.create_subscription(String, "/fleet/state_json", self._on_state, 10)
        node.create_subscription(String, "/fleet/events", self._on_event, 100)
        self.cli_submit = node.create_client(SubmitTask, "/fleet/submit_task")
        self.cli_cancel = node.create_client(CancelTask, "/fleet/cancel_task")
        self.pub_inject = node.create_publisher(String, "/fleet/inject", 10)

    def _on_state(self, msg):
        self._snap = json.loads(msg.data)

    def _on_event(self, msg):
        self._events.append(json.loads(msg.data))
        self._events = self._events[-500:]

    def _call(self, client, req, timeout=3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("fleet_manager 서비스 없음")
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():                 # spin 은 다른 스레드가 하므로 여기서는 기다리기만 한다
            if time.monotonic() - t0 > timeout:
                raise RuntimeError("서비스 응답 시간 초과")
            time.sleep(0.01)
        return fut.result()

    def snapshot(self):
        return self._snap

    def submit(self, type_, targets, priority=5, robot_id="", requested_by="api"):
        r = self._call(self.cli_submit, self.SubmitTask.Request(type=type_, targets=list(targets), priority=priority,
                                                                robot_id=robot_id, requested_by=requested_by))
        return r.accepted, r.task_id, r.message

    def cancel(self, task_id, reason=""):
        r = self._call(self.cli_cancel, self.CancelTask.Request(task_id=task_id, reason=reason))
        return r.success, r.message

    def events(self, robot="", n=20):
        ev = [e for e in self._events if not robot or robot in e["robot"].split(",")]
        return ev[-n:]

    def places(self):
        return places_of(self.layout)

    def inject(self, cmd):
        self.pub_inject.publish(self.String(data=json.dumps(cmd, ensure_ascii=False)))
        return "전송됨"
