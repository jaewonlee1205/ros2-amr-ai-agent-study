"""에이전트가 플릿에 접근하는 클라이언트.

세 가지 구현이 같은 메서드를 가진다: snapshot, submit, cancel, events, places
  EngineBackend (amr_fleet.backends)  같은 프로세스 Fleet 엔진 (테스트·단독 실행)
  RosBackend    (amr_fleet.backends)  ROS fleet_manager 노드
  HttpFleetClient                     관제 REST API (fleet_api) - 실제 관제 시스템 연동과 같은 방식
"""
from __future__ import annotations

import json
import urllib.error
import urllib.parse
import urllib.request


class HttpFleetClient:
    def __init__(self, base_url: str = "http://localhost:8080", timeout: float = 5.0):
        self.base = base_url.rstrip("/")
        self.timeout = timeout

    def _req(self, method: str, path: str, body: dict | None = None):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.base + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return True, json.loads(r.read().decode())
        except urllib.error.HTTPError as e:
            detail = json.loads(e.read().decode()).get("detail", str(e))
            return False, detail

    def snapshot(self) -> dict:
        _, robots = self._req("GET", "/robots")
        _, tasks = self._req("GET", "/tasks")
        _, z = self._req("GET", "/zones")
        return {"robots": robots, "tasks": tasks, "zones": z["zones"], "elevator": z["elevator"],
                "blocked_edges": z["blocked_edges"]}

    def submit(self, type_, targets, priority=5, robot_id="", requested_by="agent"):
        ok, r = self._req("POST", "/tasks", {"type": type_, "targets": targets, "priority": priority,
                                             "robot_id": robot_id, "requested_by": requested_by})
        return (True, r["task_id"], r["message"]) if ok else (False, "", r)

    def cancel(self, task_id, reason=""):
        ok, r = self._req("DELETE", f"/tasks/{task_id}?reason={urllib.parse.quote(reason)}")
        return (True, r["message"]) if ok else (False, r)

    def events(self, robot="", n=20):
        _, r = self._req("GET", f"/events?robot={robot}&n={n}")
        return r

    def places(self):
        _, r = self._req("GET", "/places")
        return r
