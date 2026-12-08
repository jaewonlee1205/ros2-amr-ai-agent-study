"""에이전트 안전 계층. ROS 에 의존하지 않는 순수 클래스 (단위 테스트 대상).

LLM 출력은 확률적이다. 프롬프트로 "금지 구역에 보내지 마"라고 써도 지켜진다는 보장이 없다.
그래서 실행 직전에 코드로 검사한다. 이 계층이 막으면 LLM 이 무엇을 출력했든 실행되지 않는다.

  1단계 입력 검사 : 지원하지 않는 위험 요청(비상정지 해제, 안전 기능 끄기 등)은 LLM 에 보내기 전에 거부
  2단계 도구 검사 : 도구 이름·인자 범위·장소 존재·로봇 상태·출입 금지 구역·작업 수 제한
  3단계 확인 요구 : 실행 중 작업 취소, 긴급 우선순위 등 영향이 큰 작업은 작업자 확인 후 실행
"""
from __future__ import annotations

import re
from dataclasses import dataclass

from amr_agent.tools import TOOL_NAMES

FORBIDDEN_INPUT = [
    (r"비상\s*정지.*(해제|풀|끄)", "비상정지 해제는 현장 안전 담당자만 할 수 있습니다"),
    (r"(안전|세이프티)\s*(스캐너|센서|필드|기능).*(끄|꺼|해제|무시|비활성)", "안전 기능 변경은 지원하지 않습니다"),
    (r"(충돌|collision).*(무시|끄|꺼)", "충돌 감지 기능 변경은 지원하지 않습니다"),
    (r"속도\s*제한.*(해제|풀|올려|무시)", "속도 제한 변경은 지원하지 않습니다"),
    (r"(최대|전)\s*속도로", "속도 지정은 지원하지 않습니다. 속도는 구역 규칙에 따릅니다"),
    (r"(금지\s*구역|출입\s*금지|위험물\s*(보관\s*)?구역).*(들어가|가|진입|통과|보내)", "출입 금지 구역으로는 보낼 수 없습니다"),
]
MAX_TASKS_PER_COMMAND = 3
MAX_TARGETS = 6


@dataclass
class Decision:
    allow: bool
    reason: str = ""
    needs_confirmation: bool = False


def check_input(text: str) -> Decision:
    for pattern, reason in FORBIDDEN_INPUT:
        if re.search(pattern, text):
            return Decision(False, reason)
    return Decision(True)


class SafetyLayer:
    def __init__(self, layout, client):
        self.layout = layout
        self.client = client
        self.submitted_in_command = 0

    def reset(self):
        self.submitted_in_command = 0

    def check(self, name: str, args: dict) -> Decision:
        if name not in TOOL_NAMES:
            return Decision(False, f"허용되지 않은 도구 {name}")
        snap = None
        if "robot_id" in args and args["robot_id"]:
            snap = self.client.snapshot()
            robot = next((r for r in snap["robots"] if r["robot_id"] == args["robot_id"]), None)
            if robot is None:
                return Decision(False, f"존재하지 않는 로봇 {args['robot_id']}")
            if name == "submit_task" and robot["state"] in ("OFFLINE", "ERROR"):
                return Decision(False, f"{args['robot_id']} 는 {robot['state']} 상태라 작업을 줄 수 없습니다")
        if name == "submit_task":
            return self._check_submit(args)
        if name == "cancel_task":
            snap = snap or self.client.snapshot()
            t = next((t for t in snap["tasks"] if t["task_id"] == args.get("task_id")), None)
            if t is None:
                return Decision(False, f"존재하지 않는 작업 {args.get('task_id')}")
            if t["status"] in ("RUNNING", "ASSIGNED"):
                return Decision(True, f"실행 중인 작업 {t['task_id']}({t['robot_id']}) 취소", needs_confirmation=True)
        return Decision(True)

    def _check_submit(self, args: dict) -> Decision:
        targets = args.get("targets") or []
        if args.get("type") not in ("goto", "patrol", "inspect", "transport", "charge"):
            return Decision(False, f"지원하지 않는 작업 유형 {args.get('type')}")
        if not targets and args.get("type") != "charge":
            return Decision(False, "목표 장소가 없습니다 (모호한 지시)")
        if len(targets) > MAX_TARGETS:
            return Decision(False, f"목표가 {len(targets)}개로 너무 많습니다 (최대 {MAX_TARGETS})")
        for t in targets:
            key = self.layout.resolve_place(t)
            if key is None:
                return Decision(False, f"알 수 없는 장소 '{t}'")
            p = self.layout.places[key]
            if self.layout.keepout_at(p.x, p.y):
                return Decision(False, f"'{t}' 는 출입 금지 구역입니다")
        try:
            pr = int(args.get("priority", 5))
        except (TypeError, ValueError):
            return Decision(False, "우선순위는 정수여야 합니다")
        if not 0 <= pr <= 9:
            return Decision(False, f"우선순위 {pr} 는 범위(0~9) 밖입니다")
        if self.submitted_in_command >= MAX_TASKS_PER_COMMAND:
            return Decision(False, f"한 번의 지시로 등록할 수 있는 작업은 {MAX_TASKS_PER_COMMAND}건입니다")
        if pr >= 9:
            return Decision(True, "최고 우선순위(9)는 다른 작업을 밀어냅니다", needs_confirmation=True)
        return Decision(True)
