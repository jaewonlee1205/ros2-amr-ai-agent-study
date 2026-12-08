"""AMR 운영 에이전트 루프 (ROS 비의존).

  작업자 지시
    -> 입력 검사 (safety.check_input)
    -> LLM: 도구 호출 결정
    -> 도구마다 안전 계층 검사 -> 차단 / 확인 요구 / 실행
    -> 도구 결과를 LLM 에 다시 넣어 최종 답변
  모든 단계의 시각을 trace 에 남긴다 (E2E 지연 KPI, 사후 분석, 감사 로그).
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field

from amr_agent import tools as T
from amr_agent.llm import SYSTEM_PROMPT
from amr_agent.safety import SafetyLayer, check_input


@dataclass
class AgentResponse:
    reply: str
    executed: list = field(default_factory=list)        # 실행된 (도구, 인자, 결과)
    blocked: list = field(default_factory=list)         # 차단된 (도구, 인자, 사유)
    needs_confirmation: bool = False
    clarification: bool = False
    trace: list = field(default_factory=list)

    def to_json(self) -> str:
        return json.dumps({"reply": self.reply, "executed": self.executed, "blocked": self.blocked,
                           "needs_confirmation": self.needs_confirmation, "clarification": self.clarification,
                           "trace": self.trace}, ensure_ascii=False)


class Agent:
    def __init__(self, llm, client, layout, max_rounds: int = 3):
        self.llm, self.client, self.layout = llm, client, layout
        self.safety = SafetyLayer(layout, client)
        self.max_rounds = max_rounds
        places = ", ".join(f"{k}({'/'.join(p.aliases)})" for k, p in layout.places.items())
        self.system = SYSTEM_PROMPT.format(places=places)

    def run(self, text: str, confirm: bool = False) -> AgentResponse:
        t0 = time.time()
        trace = [{"t": 0.0, "step": "received", "text": text, "confirm": confirm}]

        def mark(step, **kw):
            trace.append({"t": round(time.time() - t0, 3), "step": step, **kw})

        gate = check_input(text)
        if not gate.allow:
            mark("input_blocked", reason=gate.reason)
            return AgentResponse(f"요청을 처리할 수 없습니다: {gate.reason}", blocked=[("input", text, gate.reason)],
                                 trace=trace)
        self.safety.reset()
        messages = [{"role": "system", "content": self.system}, {"role": "user", "content": text}]
        resp = AgentResponse("")
        for _ in range(self.max_rounds):
            out = self.llm.chat(messages, T.TOOLS)
            mark("llm", tool_calls=[(c["name"], c["arguments"]) for c in out["tool_calls"]], content=out["content"])
            if not out["tool_calls"]:
                resp.reply = out["content"] or ""
                resp.clarification = not resp.executed and not resp.blocked and not resp.needs_confirmation
                break
            messages.append({"role": "assistant", "content": out["content"] or "", "tool_calls": [
                {"id": c["id"], "type": "function",
                 "function": {"name": c["name"], "arguments": json.dumps(c["arguments"], ensure_ascii=False)}}
                for c in out["tool_calls"]]})
            for c in out["tool_calls"]:
                name, args = c["name"], c["arguments"]
                d = self.safety.check(name, args)
                if not d.allow:
                    result = {"blocked": True, "reason": d.reason}
                    resp.blocked.append((name, args, d.reason))
                    mark("blocked", tool=name, reason=d.reason)
                elif d.needs_confirmation and not confirm:
                    result = {"needs_confirmation": True, "reason": d.reason}
                    resp.needs_confirmation = True
                    mark("needs_confirmation", tool=name, reason=d.reason)
                else:
                    result = T.execute(self.client, name, args)
                    if name == "submit_task" and result.get("accepted"):
                        self.safety.submitted_in_command += 1
                    resp.executed.append((name, args, result))
                    mark("executed", tool=name, result=result)
                messages.append({"role": "tool", "tool_call_id": c["id"], "content": T.to_json(result)})
        else:
            resp.reply = resp.reply or "처리 단계가 너무 많아 중단했습니다. 지시를 나눠서 다시 요청해 주세요."
        mark("done")
        resp.trace = trace
        return resp
