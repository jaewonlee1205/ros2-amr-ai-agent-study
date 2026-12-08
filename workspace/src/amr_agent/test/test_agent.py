import os
import threading
import time

import uvicorn

from amr_agent.agent_core import Agent
from amr_agent.diagnosis import diagnose
from amr_agent.evaluate import evaluate
from amr_agent.fleet_client import HttpFleetClient
from amr_agent.llm import MockLLM
from amr_nav.layout import Layout
from amr_fleet.api_app import create_app
from amr_fleet.backends import EngineBackend
from amr_fleet.scenario import apply_injection, build_fleet

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_bringup', 'config')
L = Layout.load(os.path.join(CFG, 'places.yaml'), os.path.join(CFG, 'warehouse_layout.yaml'))


def backend():
    return EngineBackend(build_fleet(3, layout=L), start_thread=False)


def test_eval_baseline_mock():
    s = evaluate("mock", layout=L)["summary"]
    assert s["interpretation_accuracy"] == 1.0 and s["invalid_rejection_rate"] == 1.0
    assert s["confirmation_accuracy"] == 1.0


def test_confirm_flow_executes_after_approval():
    b = backend()
    b.submit("goto", ["front_mid"], 5, "robot1")
    b.step(2)
    a = Agent(MockLLM(L), b, L)
    r1 = a.run("T0001 취소해")
    assert r1.needs_confirmation and b.snapshot()["tasks"][0]["status"] == "RUNNING"
    r2 = a.run("T0001 취소해", confirm=True)
    assert not r2.needs_confirmation and b.snapshot()["tasks"][0]["status"] == "CANCELLED"


def test_trace_has_timings():
    a = Agent(MockLLM(L), backend(), L)
    r = a.run("A통로 순찰해")
    steps = [t["step"] for t in r.trace]
    assert steps[0] == "received" and "executed" in steps and steps[-1] == "done"


def test_diagnose_waiting_behind_offline_robot():
    b = backend()
    f = b.fleet
    # robot2 가 A통로를 동->서로 지나는 중 통신 두절, robot1 은 A통로 진입 대기
    f.robots["robot2"].node, f.robots["robot2"].x, f.robots["robot2"].y = "aisle_A_east", 6.6, 2.9
    f.submit("goto", ["aisle_A_west"], robot_id="robot2")
    b.step(8)
    assert "aisle_A" in f.robots["robot2"].held
    apply_injection(f, {"op": "offline", "robot": "robot2"})
    f.robots["robot1"].node, f.robots["robot1"].x, f.robots["robot1"].y = "aisle_B_west", 1.4, 1.1
    f.submit("goto", ["aisle_A_mid"], robot_id="robot1")
    b.step(15)
    d = diagnose(b.snapshot(), b.events("robot1", 50), "robot1")
    w = next(x for x in d["findings"] if x["cause"] == "aisle_A 진입 대기")
    assert w["severity"] == "ERROR" and "robot2(OFFLINE)" in w["evidence"]
    reply = Agent(MockLLM(L), b, L).run("1호기 왜 안 움직여?").reply
    assert "aisle_A" in reply and "OFFLINE" in reply
    # 통신 두절 로봇이 구역 안에 있으므로 lease 가 지나도 자동 해제되지 않는다
    b.step(120)
    assert not any(e["type"] == "ZONE_EXPIRED" for e in b.events("robot2", 50))
    assert f.robots["robot1"].state == "WAITING"
    # 현장 확인 후 운영자 해제 -> 진입
    apply_injection(f, {"op": "release_zone", "zone": "aisle_A", "robot": "robot2"})
    b.step(60)
    assert list(f.tasks.values())[-1].status == "DONE"


def test_lease_expires_when_offline_outside_zone():
    b = backend()
    f = b.fleet
    f.zones.try_reserve("aisle_B", "robot3", f.now)          # 구역 밖(포장대)에서 점유 기록만 남은 경우
    f.robots["robot3"].held.add("aisle_B")
    apply_injection(f, {"op": "offline", "robot": "robot3"})
    b.step(70)
    assert any(e["type"] == "ZONE_EXPIRED" and e["robot"] == "robot3" for e in b.events("robot3", 50))


def test_offline_robot_task_rejected():
    b = backend()
    apply_injection(b.fleet, {"op": "offline", "robot": "robot2"})
    b.step(8)
    r = Agent(MockLLM(L), b, L).run("2호기 포장대로 보내")
    assert r.blocked and not r.executed


def test_http_client_against_live_api():
    b = EngineBackend(build_fleet(3, layout=L), time_scale=20.0)
    cfg = uvicorn.Config(create_app(b), host="127.0.0.1", port=18089, log_level="error")
    srv = uvicorn.Server(cfg)
    th = threading.Thread(target=srv.run, daemon=True)
    th.start()
    for _ in range(50):
        if srv.started:
            break
        time.sleep(0.1)
    c = HttpFleetClient("http://127.0.0.1:18089")
    a = Agent(MockLLM(L), c, L)
    r = a.run("2호기 포장대로 보내")
    assert r.executed and r.executed[0][2]["accepted"]
    ok, _, msg = c.submit("goto", ["없는곳"])
    assert not ok and "알 수 없는 장소" in msg
    time.sleep(1.5)
    assert any(t["status"] in ("RUNNING", "DONE") for t in c.snapshot()["tasks"])
    srv.should_exit = True
    th.join(timeout=5)


def test_find_object_and_mixed_command():
    from amr_agent.evaluate import fresh_backend
    b = fresh_backend(L)
    r = Agent(MockLLM(L), b, L).run("B 통로 점검하고 빨간 팔레트 위치 알려줘")
    assert [x[0] for x in r.executed] == ["submit_task", "find_object"]
    assert "7.20" in r.reply and "cross_east" in r.reply
