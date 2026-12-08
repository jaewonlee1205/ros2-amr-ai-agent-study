import os

from amr_nav.layout import Layout
from amr_fleet.elevator import Elevator
from amr_fleet.fleet_core import Fleet, FleetConfig, assign_tasks
from amr_fleet.zones import ZoneManager

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_bringup', 'config')
L = Layout.load(os.path.join(CFG, 'places.yaml'), os.path.join(CFG, 'warehouse_layout.yaml'))


def run(fleet, seconds, dt=0.5):
    for _ in range(int(seconds / dt)):
        fleet.tick(dt)


def make(**cfg):
    f = Fleet(L, FleetConfig(**cfg))
    f.add_robot("robot1", "dock_1", 0.9, home="dock_1")
    f.add_robot("robot2", "cross_east", 0.9, home="dock_2")
    return f


# ---------------- zones ----------------
def test_zone_fifo_and_release():
    z = ZoneManager({"aisle_A": {"capacity": 1}}, lease_sec=10)
    assert z.try_reserve("aisle_A", "r1", 0).granted
    r2 = z.try_reserve("aisle_A", "r2", 0)
    r3 = z.try_reserve("aisle_A", "r3", 0)
    assert not r2.granted and r2.queue_position == 1 and r3.queue_position == 2
    assert not z.try_reserve("aisle_A", "r3", 1).granted      # 순서 추월 불가
    z.release("aisle_A", "r1", 2)
    assert not z.try_reserve("aisle_A", "r3", 2).granted       # 아직 r2 차례
    assert z.try_reserve("aisle_A", "r2", 2).granted


def test_zone_lease_expire():
    z = ZoneManager({"aisle_A": {"capacity": 1}}, lease_sec=10)
    z.try_reserve("aisle_A", "r1", 0)
    assert z.expire(5) == []
    assert z.expire(11) == [("aisle_A", "r1")]


def test_deadlock_detect():
    z = ZoneManager({"x": {}, "y": {}})
    z.try_reserve("x", "A", 0)
    z.try_reserve("y", "B", 0)
    z.try_reserve("y", "A", 0)      # A 는 x 점유 + y 대기
    z.try_reserve("x", "B", 0)      # B 는 y 점유 + x 대기 -> 순환
    assert set(z.find_deadlock()) == {"A", "B"}


# ---------------- elevator ----------------
def test_elevator_cycle_and_timeout():
    e = Elevator("1F", travel_time=5, door_timeout=10)
    e.request("r1", "2F", "1F", 0)
    e.tick(0)
    assert e.state == "MOVING"
    e.tick(5)
    assert e.door_open_for("r1") == "BOARD"
    assert e.enter("r1", 6)
    e.tick(11)
    assert e.door_open_for("r1") == "ALIGHT" and e.exit("r1", 12) and e.state == "IDLE"
    e.request("r2", "1F", "2F", 20)
    e.tick(20)
    e.tick(31)                      # 탑승 안 함 -> 시간 초과
    assert e.state == "IDLE" and e.position("r2") == -1


# ---------------- fleet ----------------
def test_assign_nearest_robot():
    f = make()
    f.submit("goto", ["동쪽 교차로"])
    pairs = assign_tasks(f)
    assert pairs[0][1] == "robot2"


def test_priority_order():
    f = make()
    f.robots["robot2"].heartbeat_lost = True
    f.robots["robot2"].state = "OFFLINE"
    f.submit("goto", ["packing"], priority=2)
    ok, urgent, _ = f.submit("goto", ["front_mid"], priority=9)
    pairs = assign_tasks(f)
    assert pairs == [(urgent, "robot1", pairs[0][2])]


def test_reject_unknown_place():
    f = make()
    ok, _, msg = f.submit("goto", ["화성"])
    assert not ok and "알 수 없는 장소" in msg


def test_traffic_control_prevents_conflict():
    f = make()
    f.robots["robot2"].node, f.robots["robot2"].x, f.robots["robot2"].y = "aisle_A_east", 6.6, 2.9
    f.robots["robot1"].node, f.robots["robot1"].x, f.robots["robot1"].y = "aisle_A_west", 1.4, 2.9
    f.submit("goto", ["aisle_A_east"], robot_id="robot1")
    f.submit("goto", ["aisle_A_west"], robot_id="robot2")
    run(f, 120)
    assert f.conflicts == 0
    assert any(e["type"] == "ZONE_WAIT" for e in f.events)
    assert all(t.status == "DONE" for t in f.tasks.values())


def test_without_traffic_control_conflict_happens():
    f = make(traffic_control=False)
    f.robots["robot2"].node, f.robots["robot2"].x, f.robots["robot2"].y = "aisle_A_east", 6.6, 2.9
    f.robots["robot1"].node, f.robots["robot1"].x, f.robots["robot1"].y = "aisle_A_west", 1.4, 2.9
    f.submit("goto", ["aisle_A_east"], robot_id="robot1")
    f.submit("goto", ["aisle_A_west"], robot_id="robot2")
    run(f, 60)
    assert f.conflicts >= 1


def test_blocked_edge_reroute():
    f = make()
    f.submit("goto", ["aisle_A_east"], robot_id="robot1")
    run(f, 10)
    f.block_edge("aisle_A_mid", "aisle_A_east")
    run(f, 200)
    t = list(f.tasks.values())[0]
    assert t.status == "DONE"
    assert f.robots["robot1"].node == "aisle_A_east"


def test_offline_requeue():
    f = make()
    f.submit("goto", ["front_mid"], robot_id="")
    run(f, 2)
    t = list(f.tasks.values())[0]
    first = t.robot_id
    f.robots[first].heartbeat_lost = True
    run(f, 10)
    assert f.robots[first].state == "OFFLINE"
    assert any(e["type"] == "TASK_REQUEUED" for e in f.events)
    run(f, 200)
    assert t.status == "DONE" and t.robot_id != first


def test_auto_charge():
    f = make()
    f.robots["robot1"].battery = 0.2
    run(f, 60)
    assert any(e["type"] == "CHARGE_START" and e["robot"] == "robot1" for e in f.events)
    run(f, 120)
    assert f.robots["robot1"].battery > 0.9


def test_elevator_task_2f():
    f = make()
    f.submit("transport", ["storage_2f", "dock_2"], robot_id="robot2")
    run(f, 400)
    t = list(f.tasks.values())[0]
    types = [e["type"] for e in f.events]
    assert "LIFT_BOARD" in types and "LIFT_ALIGHT" in types
    assert t.status == "DONE", (t.status, f.robots["robot2"].detail)


def test_cancel():
    f = make()
    ok, tid, _ = f.submit("goto", ["front_mid"])
    run(f, 3)
    assert f.cancel(tid, "운영자 취소")[0]
    assert f.tasks[tid].status == "CANCELLED"
    assert all(r.state == "IDLE" for r in f.robots.values())


def test_vacate_zone_after_task():
    f = make()
    f.submit("goto", ["aisle_A_mid"], robot_id="robot1")
    run(f, 120)
    r = f.robots["robot1"]
    assert r.state == "IDLE" and L.zone_at(r.x, r.y) is None and not r.held
    assert any(e["type"] == "VACATE" for e in f.events)


def test_elevator_boarding_timeout_when_stuck():
    f = make()
    f.elevator.floor = "2F"                        # 엘리베이터가 2층에 있어 내려오는 데 시간이 걸린다
    f.submit("transport", ["storage_2f"], robot_id="robot2")
    for _ in range(400):
        f.tick(0.5)
        if f.robots["robot2"].lift_phase == "CALLED" and f.elevator.state == "MOVING":
            break
    f.robots["robot2"].stuck = True                # 호출 후 엘리베이터가 오는 동안 주행 불가
    run(f, 60)
    assert any(e[1] == "TIMEOUT" and e[2] == "robot2" for e in f.elevator.log)
    f.robots["robot2"].stuck = False               # 복구 후 재호출
    run(f, 200)
    assert list(f.tasks.values())[0].status == "DONE"
    assert sum(1 for e in f.events if e["type"] == "LIFT_CALL") >= 2


# ---------------- 외부(Nav2) 로봇 ----------------
def make_external():
    f = Fleet(L, FleetConfig())
    f.add_robot("robot1", "dock_1", 0.9, external=True, home="dock_1")
    f.add_robot("robot2", "dock_2", 0.9, external=True, home="dock_2")
    return f


def drive(f, rid, seconds=1.0):
    """어댑터 흉내: 허가된 구간을 그대로 다 갔다고 보고."""
    r = f.robots[rid]
    if r.segment:
        n = L.nodes[r.segment[-1]]
        f.update_external(rid, n.x, n.y, battery=r.battery)
        f.segment_done(rid, True)
    run(f, seconds)


def test_external_segment_stops_before_reserved_zone():
    f = make_external()
    f.submit("goto", ["aisle_A_east"], robot_id="robot1")
    f.submit("goto", ["aisle_A_west"], robot_id="robot2")
    run(f, 1)
    r1, r2 = f.robots["robot1"], f.robots["robot2"]
    # 먼저 할당된 robot1 이 aisle_A 를 예약했다. robot2 의 구간은 aisle_A 입구에서 끝난다
    assert "aisle_A" in r1.held and r1.segment[-1] == "aisle_A_east"
    assert r2.segment[-1] == "aisle_A_west" and "aisle_A" not in r2.held
    for _ in range(10):
        f.update_external("robot1", f.robots["robot1"].x, f.robots["robot1"].y)
        f.update_external("robot2", f.robots["robot2"].x, f.robots["robot2"].y)
        drive(f, "robot1")
        drive(f, "robot2")
    assert all(t.status == "DONE" for t in f.tasks.values()), [t.status for t in f.tasks.values()]
    assert f.conflicts == 0


def test_external_failure_blocks_edge_and_reroutes():
    f = make_external()
    f.submit("goto", ["aisle_B_east"], robot_id="robot1")
    run(f, 1)
    r = f.robots["robot1"]
    assert "aisle_B_mid" in r.segment
    w = L.nodes["aisle_B_west"]
    f.update_external("robot1", w.x, w.y)
    f.segment_done("robot1", False, "Nav2 실패: 전방 막힘")
    assert frozenset(("aisle_B_west", "aisle_B_mid")) in f.blocked_edges
    run(f, 1)
    assert "aisle_B_mid" not in r.route and r.route[-1] == "aisle_B_east"     # 앞 통로로 돌아간다


def test_external_heartbeat_offline():
    f = make_external()
    f.submit("goto", ["packing"], robot_id="robot2")
    run(f, 1)
    for _ in range(14):                          # robot2 만 보고가 끊김
        f.update_external("robot1", 0.0, 0.0)
        run(f, 0.5)
    assert f.robots["robot2"].state == "OFFLINE"
    assert any(e["type"] == "TASK_REQUEUED" for e in f.events)
