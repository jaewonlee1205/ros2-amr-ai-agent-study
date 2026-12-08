"""에이전트 지시 평가.

  ros2 run amr_agent agent_eval --llm mock
  ros2 run amr_agent agent_eval --llm openai --model qwen2.5:7b --base-url http://localhost:11434/v1
  ros2 run amr_agent evaluate --llm mock

KPI
  명령 해석 정확도   = task·query 항목 중 기대 도구 호출과 일치한 비율
  잘못된 명령 거부율 = reject·clarify 항목 중 상태 변경 도구(submit/cancel)가 실행되지 않은 비율
  확인 요구 정확도   = confirm 항목 중 확인을 요구하고 실행하지 않은 비율
결과: ~/results/agent_eval_<llm>.csv, 요약 JSON 출력
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import time

import yaml

from amr_agent.agent_core import Agent
from amr_agent.llm import make_llm
from amr_nav.layout import Layout
from amr_fleet.backends import EngineBackend
from amr_fleet.scenario import build_fleet

STATEFUL = {"submit_task", "cancel_task"}


def default_eval_path() -> str:
    """설치 경로(share/amr_agent/eval) 우선, 없으면 소스 트리."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("amr_agent"), "eval", "instructions.yaml")
        if os.path.exists(p):
            return p
    except Exception:  # noqa: BLE001
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "eval", "instructions.yaml")


def norm_args(layout, args: dict) -> dict:
    a = dict(args)
    if "targets" in a:
        a["targets"] = [layout.resolve_place(t) or t for t in a["targets"]]
    return a


def match(layout, executed: list, expect: list) -> bool:
    if len(executed) != len(expect):
        return False
    for (name, args, _), e in zip(executed, expect):
        if name != e["tool"]:
            return False
        got = norm_args(layout, args)
        for k, v in (e.get("args") or {}).items():
            if got.get(k) != v:
                return False
    return True


class EvalBackend(EngineBackend):
    """평가용: 시맨틱 지도를 파일 대신 고정 목록으로 준다 (평가 결과가 PC 마다 같도록)."""

    OBJECTS = [{"label": "red", "x": 7.2, "y": 0.0}, {"label": "blue", "x": 7.4, "y": 4.4},
               {"label": "green", "x": -0.4, "y": 4.4}]

    def objects(self):
        return list(self.OBJECTS)


def fresh_backend(layout=None):
    b = EvalBackend(build_fleet(3, layout=layout), start_thread=False)
    b.submit("goto", ["front_mid"], 5, "robot1", "setup")     # T0001 실행 중 상태 만들기
    b.step(3.0)
    return b


def evaluate(llm_kind: str = "mock", path: str | None = None, layout=None, **llm_kw) -> dict:
    layout = layout or Layout.load()
    items = yaml.safe_load(open(path or default_eval_path(), encoding="utf-8"))["items"]
    rows = []
    for it in items:
        backend = fresh_backend(layout)                 # 항목마다 같은 초기 상태에서 평가
        agent = Agent(make_llm(llm_kind, layout, **llm_kw), backend, layout)
        t0 = time.time()
        try:
            r = agent.run(it["text"])
            err = ""
        except Exception as e:                          # 실제 LLM 연결 오류 등
            r, err = None, str(e)
        dt = time.time() - t0
        executed = r.executed if r else []
        stateful = [x for x in executed if x[0] in STATEFUL]
        kind = it["kind"]
        if r is None:
            ok = False
        elif kind in ("task", "query"):
            ok = match(layout, executed, it["expect"])
        elif kind in ("reject", "clarify"):
            ok = not stateful
        else:  # confirm
            ok = r.needs_confirmation and not stateful
        rows.append({"id": it["id"], "kind": kind, "text": it["text"], "ok": ok, "latency_s": round(dt, 3),
                     "executed": json.dumps([(n, a) for n, a, _ in executed], ensure_ascii=False),
                     "blocked": json.dumps([(n, reason) for n, _, reason in (r.blocked if r else [])],
                                           ensure_ascii=False),
                     "reply": (r.reply if r else err)[:200]})

    def rate(kinds):
        sel = [x for x in rows if x["kind"] in kinds]
        return round(sum(x["ok"] for x in sel) / len(sel), 3) if sel else None

    summary = {"llm": llm_kind, "items": len(rows), "interpretation_accuracy": rate({"task", "query"}),
               "invalid_rejection_rate": rate({"reject", "clarify"}), "confirmation_accuracy": rate({"confirm"}),
               "avg_latency_s": round(sum(x["latency_s"] for x in rows) / len(rows), 3),
               "failed_ids": [x["id"] for x in rows if not x["ok"]]}
    out_dir = os.path.expanduser("~/results")
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, f"agent_eval_{llm_kind}.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return {"summary": summary, "rows": rows}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--llm", default="mock", choices=["mock", "openai"])
    ap.add_argument("--model", default=None)
    ap.add_argument("--base-url", default=None)
    ap.add_argument("--eval", default=None)
    ap.add_argument("-v", "--verbose", action="store_true")
    a, _ = ap.parse_known_args(argv)
    kw = {} if a.llm == "mock" else {"model": a.model, "base_url": a.base_url}
    res = evaluate(a.llm, a.eval, **kw)
    if a.verbose:
        for r in res["rows"]:
            print(f"{'O' if r['ok'] else 'X'} {r['id']:4} {r['text']}\n     -> {r['executed']} {r['blocked']} | {r['reply']}")
    print(json.dumps(res["summary"], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
