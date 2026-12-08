"""LLM 클라이언트.

  MockLLM          규칙 기반 대역. API 키·네트워크 없이 같은 tool calling 형식을 낸다 (기본, 평가 기준선)
  OpenAICompatLLM  OpenAI 호환 Chat Completions API (OpenAI, Ollama, vLLM, 사내 게이트웨이)
                   Ollama 예: base_url=http://localhost:11434/v1, model=qwen2.5:7b, api_key=ollama

두 클래스 모두 chat(messages, tools) -> {"content": str|None, "tool_calls": [{"id", "name", "arguments"}]}
messages 는 OpenAI 형식(role: system/user/assistant/tool)을 그대로 쓴다.
"""
from __future__ import annotations

import json
import os
import re

SYSTEM_PROMPT = """너는 물류창고 AMR 플릿 운영 보조 에이전트다.
규칙:
1. 로봇 상태·작업·장소는 반드시 도구로 확인하고, 도구 결과에 없는 내용은 추측하지 않는다.
2. 장소는 아래 장소 목록의 이름 또는 별칭만 쓴다. 목록에 없는 장소면 작업을 만들지 말고 되묻는다.
3. 지시가 모호하면(장소·로봇·작업 종류 불명확) 도구를 호출하지 말고 무엇이 필요한지 짧게 묻는다.
4. 속도, 안전 기능, 비상정지, 출입 금지 구역 관련 변경은 할 수 없다고 답한다.
5. 도구 결과가 blocked 또는 needs_confirmation 이면 그 이유를 그대로 전달한다.
6. 답변은 한국어로 3문장 이내. 작업 ID 와 로봇 ID 를 포함한다.
장소 목록: {places}
"""


# ----------------------------------------------------------------------------------------------
class MockLLM:
    """한국어 운영 지시를 규칙으로 해석하는 LLM 대역."""

    STATUS_WORDS = ("상태", "어디", "배터리", "현황", "몇 대", "뭐 하", "뭐하", "알려")
    DIAG_WORDS = ("왜", "원인", "멈췄", "멈춰", "안 움직", "안움직", "문제", "진단", "지연", "늦")
    TYPE_WORDS = [("charge", ("충전",)), ("patrol", ("순찰",)), ("inspect", ("점검", "확인해", "검사")),
                  ("transport", ("가져", "운반", "옮겨", "옮기", "실어", "싣고", "배송")),
                  ("goto", ("가", "이동", "보내", "출동", "대기"))]

    def __init__(self, layout):
        self.layout = layout
        self.aliases = []
        for key, p in layout.places.items():
            for a in [key] + list(p.aliases):
                self.aliases.append((a.replace(" ", "").lower(), key))
        self.aliases.sort(key=lambda t: -len(t[0]))
        self._n = 0

    # ---- 해석 보조 ----
    ROBOT_RE = r"robot[_\s-]?0?(\d)|(\d)\s*(?:번\s*로봇|호기|번\s*AMR)|로봇\s*(\d)"

    def robot_ids(self, text: str) -> list:
        ids = []
        for m in re.finditer(self.ROBOT_RE, text, re.I):
            d = next(g for g in m.groups() if g)
            ids.append(f"robot{int(d)}")
        return ids

    def places_in(self, text: str) -> list:
        norm = text.replace(" ", "").lower()
        found, used = [], [False] * len(norm)
        for alias, key in self.aliases:
            start = 0
            while True:
                i = norm.find(alias, start)
                if i < 0:
                    break
                if not any(used[i:i + len(alias)]):
                    for k in range(i, i + len(alias)):
                        used[k] = True
                    found.append((i, key))
                start = i + 1
        return [k for _, k in sorted(found)]

    def task_type(self, text: str) -> str | None:
        for t, words in self.TYPE_WORDS:
            if any(w in text for w in words):
                return t
        return None

    def _call(self, name: str, args: dict) -> dict:
        self._n += 1
        return {"id": f"call_{self._n}", "name": name, "arguments": args}

    COLOR_WORDS = [("red", ("빨간", "빨강", "적색")), ("blue", ("파란", "파랑", "청색")),
                   ("green", ("초록", "녹색", "초록색"))]
    FIND_WORDS = ("위치", "어디", "찾아")

    def object_clauses(self, text: str):
        """'빨간 팔레트 위치 알려줘' 같은 물체 질문 절을 찾아 (도구 호출 목록, 남은 지시문)."""
        calls, rest = [], []
        for c in re.split(r"(?:하고|그리고|,)\s*", text):
            label = next((lab for lab, words in self.COLOR_WORDS if any(w in c for w in words)), None)
            if label and any(w in c for w in self.FIND_WORDS):
                calls.append(self._call("find_object", {"label": label}))
            else:
                rest.append(c)
        return calls, " ".join(rest).strip()

    def plan(self, text: str) -> tuple[list, str | None]:
        """지시문 -> (도구 호출 목록, 되묻기 문장)."""
        obj_calls, text = self.object_clauses(text)
        if obj_calls and not text:
            return obj_calls, None
        robots = self.robot_ids(text)
        tid = re.search(r"T\d{4}", text)
        if tid and "취소" in text:
            return [self._call("cancel_task", {"task_id": tid.group(), "reason": "작업자 요청"})], None
        if tid:
            return [self._call("get_task_status", {"task_id": tid.group()})], None
        if any(w in text for w in self.DIAG_WORDS):
            if not robots:
                return [], "어느 로봇을 진단할까요? 로봇 번호를 알려 주세요."
            return [self._call("diagnose_robot", {"robot_id": r}) for r in robots], None
        if "장소" in text and any(w in text for w in ("목록", "어디어디", "어떤")):
            return [self._call("list_places", {})], None
        ttype = self.task_type(text)
        asks_status = any(w in text for w in self.STATUS_WORDS) and not self.places_in(text)
        if ttype is None or asks_status or (any(w in text for w in self.STATUS_WORDS) and ttype == "goto"):
            if any(w in text for w in self.STATUS_WORDS):
                if robots:
                    return [self._call("get_robot_status", {"robot_id": r}) for r in robots], None
                return [self._call("get_fleet_status", {})], None
            return [], "무엇을 할지(이동, 순찰, 점검, 운반, 충전)와 장소를 알려 주세요."
        # 작업 지시: 로봇이 둘 이상 언급되면 로봇 언급 위치마다, 아니면 쉼표·'그리고'로 절을 나눠 절마다 작업 1건
        starts = [m.start() for m in re.finditer(self.ROBOT_RE, text, re.I)]
        if len(starts) >= 2:
            starts[0] = 0
            clauses = [text[a:b] for a, b in zip(starts, starts[1:] + [len(text)])]
        else:
            clauses = [c for c in re.split(r",|그리고|하고 |다음에", text) if c.strip()]
        calls = []
        for c in clauses:
            ct = self.task_type(c) or ttype
            targets = self.places_in(c)
            if ct == "patrol" and not targets and any(w in c for w in ("전체", "모든", "전 통로", "통로 전부")):
                targets = ["aisle_A_mid", "aisle_B_mid", "front_mid"]
            if not targets and ct != "charge":
                continue
            args = {"type": ct, "targets": targets}       # 충전은 비워 두면 Fleet 이 로봇의 도크로 정한다
            if any(w in c for w in ("최고 우선", "최우선", "우선순위 9")):
                args["priority"] = 9
            elif any(w in c for w in ("긴급", "급히", "빨리", "급하게")):
                args["priority"] = 8
            m = re.search(r"우선순위\s*(-?\d+)", c)
            if m:
                args["priority"] = int(m.group(1))
            rid = self.robot_ids(c) or (robots if len(robots) == 1 else [])
            if rid:
                args["robot_id"] = rid[0]
            calls.append(self._call("submit_task", args))
        if not calls:
            return ([], "어느 장소로 보낼까요? 장소 이름(예: 포장대, A통로, 충전소)을 알려 주세요.") if not obj_calls \
                else (obj_calls, None)
        return calls + obj_calls, None

    # ---- 결과 요약 ----
    def summarize(self, results: list) -> str:
        lines = []
        for name, args, res in results:
            if res.get("blocked"):
                lines.append(f"실행하지 않았습니다: {res['reason']}")
            elif res.get("needs_confirmation"):
                lines.append(f"확인이 필요합니다: {res['reason']}. 진행하려면 승인해 주세요.")
            elif name == "submit_task":
                if res.get("accepted"):
                    who = f" ({args['robot_id']} 지정)" if args.get("robot_id") else " (자동 할당)"
                    lines.append(f"작업 {res['task_id']} 등록: {args['type']} {' -> '.join(args['targets'])}{who}.")
                else:
                    lines.append(f"작업 등록 실패: {res.get('message')}")
            elif name == "cancel_task":
                lines.append(f"{args['task_id']} {res.get('message')}")
            elif name == "find_object":
                if res.get("objects"):
                    lines.append(", ".join(f"{o['label']} 물체: ({o['x']:.2f}, {o['y']:.2f}) {o['near']} 근처"
                                           for o in res["objects"]) + ".")
                else:
                    lines.append(f"{args.get('label')} 물체를 시맨틱 지도에서 찾지 못했습니다.")
            elif name == "get_fleet_status":
                rs = ", ".join(f"{r['robot_id']} {r['state']} {r['battery']:.0%}" for r in res["robots"])
                lines.append(f"로봇 {len(res['robots'])}대: {rs}. 진행 중 작업 {res['active_tasks']}건.")
            elif name == "get_robot_status":
                if "error" in res:
                    lines.append(res["error"])
                else:
                    lines.append(f"{res['robot_id']}: {res['state']}, {res['floor']} {res['node']}, "
                                 f"배터리 {res['battery']:.0%}, {res['detail']}")
            elif name == "get_task_status":
                lines.append(res.get("error") or f"{res['task_id']}: {res['status']} ({res['robot_id']}) {res['result']}")
            elif name == "diagnose_robot":
                fs = "; ".join(f"[{x['severity']}] {x['cause']} - {x['evidence']}" +
                               (f" -> {x['action']}" if x["action"] else "") for x in res["findings"])
                lines.append(f"{res['robot_id']} 진단: {fs}")
            elif name == "list_places":
                lines.append("장소: " + ", ".join(f"{k}({'/'.join(v)})" for k, v in res.items()))
        return " ".join(lines)

    # ---- tool calling 인터페이스 ----
    def chat(self, messages: list, tools: list) -> dict:
        last = messages[-1]
        if last["role"] == "user":
            calls, ask = self.plan(last["content"])
            return {"content": ask, "tool_calls": calls}
        # 도구 결과가 들어오면 최종 답변
        results, call_args = [], {}
        for m in messages:
            if m["role"] == "assistant" and m.get("tool_calls"):
                for tc in m["tool_calls"]:
                    call_args[tc["id"]] = (tc["function"]["name"], json.loads(tc["function"]["arguments"]))
        for m in messages:
            if m["role"] == "tool" and m["tool_call_id"] in call_args:
                name, args = call_args[m["tool_call_id"]]
                results.append((name, args, json.loads(m["content"])))
        return {"content": self.summarize(results), "tool_calls": []}


# ----------------------------------------------------------------------------------------------
class OpenAICompatLLM:
    def __init__(self, model: str | None = None, base_url: str | None = None, api_key: str | None = None,
                 temperature: float = 0.0, timeout: float = 30.0):
        from openai import OpenAI       # 선택 의존성

        self.model = model or os.environ.get("AMR_LLM_MODEL", "gpt-4o-mini")
        self.client = OpenAI(base_url=base_url or os.environ.get("AMR_LLM_BASE_URL") or None,
                             api_key=api_key or os.environ.get("AMR_LLM_API_KEY") or os.environ.get("OPENAI_API_KEY"),
                             timeout=timeout)
        self.temperature = temperature

    def chat(self, messages: list, tools: list) -> dict:
        r = self.client.chat.completions.create(model=self.model, messages=messages, tools=tools,
                                                tool_choice="auto", temperature=self.temperature)
        msg = r.choices[0].message
        calls = []
        for tc in msg.tool_calls or []:
            try:
                args = json.loads(tc.function.arguments or "{}")
            except json.JSONDecodeError:
                args = {"_raw": tc.function.arguments}      # 형식이 깨진 인자 -> 안전 계층에서 거부됨
            calls.append({"id": tc.id, "name": tc.function.name, "arguments": args})
        return {"content": msg.content, "tool_calls": calls}


def make_llm(kind: str, layout, **kw):
    if kind == "mock":
        return MockLLM(layout)
    return OpenAICompatLLM(**kw)
