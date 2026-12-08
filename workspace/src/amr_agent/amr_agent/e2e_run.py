"""End-to-End 지연 측정 (KPI: E2E Latency). 14회차 실무 예제 2.

작업자 지시 -> 에이전트 해석 -> 플릿 작업 등록 -> 로봇 주행 -> 작업 완료 까지 걸린 시간을 잰다.
관제 API(fleet_api)를 통해 실제 플릿(Gazebo 로봇 2대)과 연결해 실행한다.

ros2 run amr_agent e2e_run --fleet http://localhost:8080 --label m2
ros2 run amr_agent e2e_run --fleet http://localhost:8080 --label m2 --cmd "1호기 A통로 점검해" --cmd "2호기 포장대로 가"
결과: 화면 출력, ~/results/kpi_e2e.csv (지시마다 한 줄: 에이전트 시간, 완료까지 시간, 상태)
"""
import argparse
import datetime
import time

from amr_agent.agent_core import Agent
from amr_agent.fleet_client import HttpFleetClient
from amr_agent.llm import make_llm
from amr_eval.csv_log import append_row
from amr_nav.layout import Layout

DEFAULT_CMDS = ['1호기 B통로 점검해', '2호기 포장대로 가', '로봇들 상태 알려줘']


def wait_tasks(client, task_ids, timeout):
    """작업들이 끝날 때까지 기다린다. 반환 {task_id: 상태}"""
    t0 = time.monotonic()
    status = {}
    while time.monotonic() - t0 < timeout:
        tasks = {t['task_id']: t['status'] for t in client.snapshot()['tasks']}
        status = {k: tasks.get(k, '?') for k in task_ids}
        if all(s in ('DONE', 'FAILED', 'CANCELLED') for s in status.values()):
            break
        time.sleep(0.5)
    return status


def main():
    ap = argparse.ArgumentParser(description='E2E 지연 측정')
    ap.add_argument('--fleet', default='http://localhost:8080')
    ap.add_argument('--llm', default='mock', choices=['mock', 'openai'])
    ap.add_argument('--model', default=None)
    ap.add_argument('--base-url', default=None)
    ap.add_argument('--cmd', action='append', default=None)
    ap.add_argument('--label', default='')
    ap.add_argument('--timeout', type=float, default=300.0)
    ap.add_argument('--csv', default='~/results/kpi_e2e.csv')
    a, _ = ap.parse_known_args()
    layout = Layout.load()
    client = HttpFleetClient(a.fleet)
    kw = {} if a.llm == 'mock' else {'model': a.model, 'base_url': a.base_url}
    agent = Agent(make_llm(a.llm, layout, **kw), client, layout)
    for text in a.cmd or DEFAULT_CMDS:
        t0 = time.monotonic()
        r = agent.run(text)
        t_agent = time.monotonic() - t0
        tids = [res['task_id'] for name, _, res in r.executed if name == 'submit_task' and res.get('accepted')]
        status = wait_tasks(client, tids, a.timeout) if tids else {}
        total = time.monotonic() - t0
        st = 'DONE' if tids and all(s == 'DONE' for s in status.values()) else \
             ('QUERY' if not tids and r.executed else ('BLOCKED' if r.blocked else 'FAILED'))
        append_row(a.csv, {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'label': a.label,
                           'command': text, 'tasks': ' '.join(tids), 'agent_s': round(t_agent, 3),
                           'total_s': round(total, 1), 'status': st})
        print(f'[{st:7s}] {text}  에이전트 {t_agent:.2f} s, 완료까지 {total:.1f} s  {status}')
        print(f'          {r.reply}')
