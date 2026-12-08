from fastapi.testclient import TestClient

import os

from amr_fleet.api_app import create_app
from amr_fleet.backends import EngineBackend
from amr_fleet.scenario import build_fleet
from amr_fleet.vda5050 import to_order


from amr_nav.layout import Layout

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_bringup', 'config')


def client():
    lay = Layout.load(os.path.join(CFG, 'places.yaml'), os.path.join(CFG, 'warehouse_layout.yaml'))
    b = EngineBackend(build_fleet(3, layout=lay), start_thread=False)
    return b, TestClient(create_app(b))


def test_submit_and_complete():
    b, c = client()
    r = c.post("/tasks", json={"type": "goto", "targets": ["앞통로"], "priority": 7})
    assert r.status_code == 200
    tid = r.json()["task_id"]
    b.step(120)
    t = c.get(f"/tasks/{tid}").json()
    assert t["status"] == "DONE" and t["targets"] == ["front_mid"]
    assert c.get("/").status_code == 200 and "AMR 관제" in c.get("/").text


def test_bad_request_and_inject():
    b, c = client()
    assert c.post("/tasks", json={"type": "fly", "targets": ["dock_1"]}).status_code == 400
    assert "block" in c.post("/inject", json={"op": "block", "edge": "aisle_A_mid-aisle_A_east"}).json()["result"]
    assert c.get("/zones").json()["blocked_edges"] == ["aisle_A_east-aisle_A_mid"]
    assert len(c.get("/robots").json()) == 3


def test_vda5050_order():
    b, _ = client()
    o = to_order(b.fleet.layout, ["dock_1", "w_front", "front_mid"], "T1", "robot1", released_until=2)
    assert [n["released"] for n in o["nodes"]] == [True, True, False]
    assert [e["released"] for e in o["edges"]] == [True, False]
    assert o["nodes"][1]["sequenceId"] == 2 and o["edges"][0]["sequenceId"] == 1
