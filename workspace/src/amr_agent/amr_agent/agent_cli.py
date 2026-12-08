"""에이전트 대화형 실행기 (ROS 없이도 실행 가능).

  ros2 run amr_agent agent_cli                         # 내장 Fleet 엔진 + Mock LLM
  ros2 run amr_agent agent_cli --fleet http://localhost:8080 --llm openai --model gpt-4o-mini
  ros2 run amr_agent agent_cli --llm openai --base-url http://localhost:11434/v1 --model qwen2.5:7b

명령 앞에 '!' 를 붙이면 직전 확인 요청을 승인한 것으로 보고 같은 지시를 confirm=True 로 다시 실행한다.
'/trace' 는 직전 실행 기록, '/step 30' 은 내장 엔진 시간을 30초 진행, '/quit' 종료.
"""
import argparse
import json

from amr_agent.agent_core import Agent
from amr_agent.fleet_client import HttpFleetClient
from amr_agent.llm import make_llm
from amr_nav.layout import Layout


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--fleet", default="", help="관제 API 주소. 비우면 내장 엔진")
    ap.add_argument("--llm", default="mock", choices=["mock", "openai"])
    ap.add_argument("--model", default=None)
    ap.add_argument("--base-url", default=None)
    ap.add_argument("--scale", type=float, default=5.0, help="내장 엔진 배속")
    a, _ = ap.parse_known_args(argv)
    layout = Layout.load()
    if a.fleet:
        client = HttpFleetClient(a.fleet)
    else:
        from amr_fleet.backends import EngineBackend
        from amr_fleet.scenario import build_fleet
        client = EngineBackend(build_fleet(3), time_scale=a.scale)
    kw = {} if a.llm == "mock" else {"model": a.model, "base_url": a.base_url}
    agent = Agent(make_llm(a.llm, layout, **kw), client, layout)
    print("AMR 운영 에이전트. 예) 1호기 포장대로 보내 / 로봇들 상태 알려줘 / 2호기 왜 멈췄어?")
    last_text, last = "", None
    while True:
        try:
            text = input("\n작업자> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not text:
            continue
        if text == "/quit":
            break
        if text == "/trace" and last:
            print(json.dumps(last.trace, ensure_ascii=False, indent=1))
            continue
        if text.startswith("/step") and hasattr(client, "step"):
            client.step(float(text.split()[1]) if len(text.split()) > 1 else 10.0)
            continue
        confirm = text.startswith("!")
        if confirm:
            text = text[1:].strip() or last_text
        last = agent.run(text, confirm=confirm)
        last_text = text
        print(f"에이전트> {last.reply}")
        if last.needs_confirmation:
            print("          (승인하려면 '!' 만 입력)")


if __name__ == "__main__":
    main()
