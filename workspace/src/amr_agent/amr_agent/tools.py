"""에이전트 도구 정의와 실행.

도구 설계 원칙 (현장 적용 시 가장 중요한 부분)
  - 저수준 제어(속도 명령, 좌표 이동)는 도구로 주지 않는다. LLM 은 '무엇을'만 정하고 '어떻게'는 Fleet/Nav2 가 한다
  - 장소는 좌표가 아니라 이름으로 받는다. 이름 -> 좌표 변환과 검증은 코드가 한다
  - 결과는 사람이 아니라 LLM 이 다시 읽으므로 짧은 JSON 으로 돌려준다
"""
from __future__ import annotations

import json
import math
import os

import yaml

from amr_agent.diagnosis import diagnose

TOOLS = [
    {"type": "function", "function": {
        "name": "get_fleet_status",
        "description": "전체 로봇의 상태(위치, 배터리, 작업, 대기 사유)와 진행 중 작업 수를 조회한다.",
        "parameters": {"type": "object", "properties": {}}}},
    {"type": "function", "function": {
        "name": "get_robot_status",
        "description": "로봇 1대의 상세 상태를 조회한다.",
        "parameters": {"type": "object", "properties": {"robot_id": {"type": "string", "description": "예: robot1"}},
                       "required": ["robot_id"]}}},
    {"type": "function", "function": {
        "name": "submit_task",
        "description": "플릿에 작업을 등록한다. 로봇을 지정하지 않으면 Fleet Manager 가 자동 할당한다.",
        "parameters": {"type": "object", "properties": {
            "type": {"type": "string", "enum": ["goto", "patrol", "inspect", "transport", "charge"]},
            "targets": {"type": "array", "items": {"type": "string"},
                        "description": "장소 이름 목록 (list_places 의 키 또는 별칭). 순서대로 방문"},
            "priority": {"type": "integer", "minimum": 0, "maximum": 9, "description": "기본 5, 긴급 8"},
            "robot_id": {"type": "string", "description": "특정 로봇 지정 시"}},
            "required": ["type", "targets"]}}},
    {"type": "function", "function": {
        "name": "cancel_task",
        "description": "작업을 취소한다. 실행 중인 작업 취소는 작업자 확인이 필요하다.",
        "parameters": {"type": "object", "properties": {"task_id": {"type": "string"}, "reason": {"type": "string"}},
                       "required": ["task_id"]}}},
    {"type": "function", "function": {
        "name": "get_task_status",
        "description": "작업 1건의 상태를 조회한다.",
        "parameters": {"type": "object", "properties": {"task_id": {"type": "string"}}, "required": ["task_id"]}}},
    {"type": "function", "function": {
        "name": "diagnose_robot",
        "description": "로봇이 멈추거나 지연되는 원인을 상태·이벤트·구역 정보로 진단한다.",
        "parameters": {"type": "object", "properties": {"robot_id": {"type": "string"}}, "required": ["robot_id"]}}},
    {"type": "function", "function": {
        "name": "find_object",
        "description": "시맨틱 지도에서 색(라벨)으로 물체 위치를 찾고 가장 가까운 장소 이름을 함께 돌려준다.",
        "parameters": {"type": "object", "properties": {
            "label": {"type": "string", "enum": ["red", "blue", "green"], "description": "물체 색 라벨"}},
            "required": ["label"]}}},
    {"type": "function", "function": {
        "name": "list_places",
        "description": "작업 목표로 쓸 수 있는 장소 이름과 별칭 목록을 조회한다.",
        "parameters": {"type": "object", "properties": {}}}},
]

TOOL_NAMES = {t["function"]["name"] for t in TOOLS}


def _brief_robot(r: dict) -> dict:
    return {k: r[k] for k in ("robot_id", "state", "floor", "node", "battery", "task_id", "detail")}


def semantic_objects(client) -> list:
    """시맨틱 지도 물체 [{'label','x','y'}]. 클라이언트가 objects() 를 주면 그것을, 아니면 저장 파일을 읽는다.
    파일: 환경 변수 AMR_SEMANTIC_MAP, 없으면 ~/maps/warehouse_semantic.yaml (6회차에 저장)."""
    if hasattr(client, "objects"):
        return client.objects()
    path = os.path.expanduser(os.environ.get("AMR_SEMANTIC_MAP", "~/maps/warehouse_semantic.yaml"))
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return [{"label": o["label"], "x": float(o["x"]), "y": float(o["y"])} for o in data.get("objects", [])]


def nearest_place(client, x: float, y: float) -> str:
    places = client.places()
    return min(places, key=lambda k: math.hypot(places[k]["x"] - x, places[k]["y"] - y)) if places else ""


def execute(client, name: str, args: dict) -> dict:
    """안전 계층을 통과한 도구 호출을 실행하고 짧은 결과 dict 를 돌려준다."""
    if name == "get_fleet_status":
        s = client.snapshot()
        active = [t for t in s["tasks"] if t["status"] in ("QUEUED", "RUNNING", "ASSIGNED")]
        return {"robots": [_brief_robot(r) for r in s["robots"]], "active_tasks": len(active),
                "blocked_edges": s.get("blocked_edges", [])}
    if name == "get_robot_status":
        for r in client.snapshot()["robots"]:
            if r["robot_id"] == args["robot_id"]:
                return _brief_robot(r) | {"errors": r["errors"], "held_zones": r.get("held_zones", [])}
        return {"error": f"로봇 {args['robot_id']} 없음"}
    if name == "submit_task":
        ok, tid, msg = client.submit(args["type"], args["targets"], int(args.get("priority", 5)),
                                     args.get("robot_id", ""), "agent")
        return {"accepted": ok, "task_id": tid, "message": msg}
    if name == "cancel_task":
        ok, msg = client.cancel(args["task_id"], args.get("reason", "에이전트 요청"))
        return {"success": ok, "message": msg}
    if name == "get_task_status":
        for t in client.snapshot()["tasks"]:
            if t["task_id"] == args["task_id"]:
                return t
        return {"error": f"작업 {args['task_id']} 없음"}
    if name == "diagnose_robot":
        return diagnose(client.snapshot(), client.events(args["robot_id"], 50), args["robot_id"])
    if name == "find_object":
        found = [o for o in semantic_objects(client) if o["label"] == args["label"]]
        return {"objects": [{"label": o["label"], "x": round(o["x"], 2), "y": round(o["y"], 2),
                             "near": nearest_place(client, o["x"], o["y"])} for o in found]}
    if name == "list_places":
        return {k: v["aliases"] for k, v in client.places().items()}
    return {"error": f"알 수 없는 도구 {name}"}


def to_json(obj) -> str:
    return json.dumps(obj, ensure_ascii=False)
