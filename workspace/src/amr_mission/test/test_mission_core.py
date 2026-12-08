"""임무 상태 기계 시험: Nav2 없이 가짜 hooks 로 실패·복구·배터리 정책을 확인한다."""
import math

from amr_mission.inspect_core import judge_aisle, scan_sample, scan_to_points
from amr_mission.mission_core import MissionRunner, MissionSpec, Outcome

PATROL = """
name: aisle_patrol
dock_place: dock_1
steps:
  - {name: B통로 점검, type: inspect, target: aisle_B_mid, point: aisle_B_mid, on_fail: reroute, retries: 1}
  - {name: A통로 점검, type: inspect, target: aisle_A_mid, point: aisle_A_mid, on_fail: skip}
  - {name: 도크 복귀, type: dock, on_fail: abort}
"""


class FakeHooks:
    """script: 장소별 navigate 결과 목록 (차례로 소비, 다 쓰면 성공)."""

    def __init__(self, script=None, battery=1.0, findings=None):
        self.script = {k: list(v) for k, v in (script or {}).items()}
        self.level = battery
        self.place = 'dock_1'
        self.calls = []
        self.findings = findings or {}

    def navigate(self, target, avoid):
        self.calls.append(('nav', target, frozenset(avoid)))
        seq = self.script.get(target)
        out = seq.pop(0) if seq else Outcome(True)
        if out.ok:
            self.place = target
        return out

    def inspect(self, point):
        f = self.findings.get(point, {'point': point, 'status': 'OK'})
        return Outcome(True, finding=f)

    def wait(self, seconds):
        pass

    def dock_and_charge(self, level):
        self.calls.append(('charge', level))
        self.place, self.level = 'dock_1', level
        return Outcome(True)

    def battery(self):
        return self.level

    def current_place(self):
        return self.place

    def route_length(self, a, b, avoid):
        return 0.0 if a == b else 8.0

    def blocked_zone(self):
        return frozenset(('aisle_B_west', 'aisle_B_mid'))


def run(hooks, text=PATROL):
    return MissionRunner(MissionSpec.from_yaml(text), hooks, clock=lambda: 0.0).run()


def test_all_ok_collects_findings():
    h = FakeHooks(findings={'aisle_B_mid': {'point': 'aisle_B_mid', 'status': 'NARROW', 'width': 0.6}})
    r = run(h)
    assert r.success and r.completed == 3 and r.failures == 0
    assert [f['status'] for f in r.findings] == ['NARROW', 'OK'] and '발견 1건' in r.summary


def test_blocked_then_reroute_recovers():
    h = FakeHooks({'aisle_B_mid': [Outcome(False, 'BLOCKED', '전방 막힘')]})
    r = run(h)
    assert r.success and r.failures == 1 and r.recovered == 1
    assert any(e.event == 'REROUTE' for e in r.events)
    assert frozenset(('aisle_B_west', 'aisle_B_mid')) in h.calls[1][2]      # 두 번째 시도는 막힌 간선을 피한다


def test_skip_policy_continues():
    h = FakeHooks({'aisle_A_mid': [Outcome(False, 'FAILED', 'x')]})
    r = run(h)
    assert not r.success and r.completed == 2
    assert any(e.event == 'SKIPPED' for e in r.events)


def test_loc_lost_aborts_without_moving():
    h = FakeHooks({'aisle_B_mid': [Outcome(False, 'LOC_LOST', '위치 추정 실패')]})
    r = run(h)
    assert not r.success and r.completed == 0
    assert not any(e.event == 'RETURN_TO_DOCK' for e in r.events)          # 위치를 모르면 움직이지 않는다
    assert len([c for c in h.calls if c[0] == 'nav']) == 1


def test_low_battery_charges_first():
    h = FakeHooks(battery=0.25)          # 필요 = 16 m x 0.005 + 80 s x 0.0005 + 0.2 = 0.32
    r = run(h)
    assert r.success and h.calls[0] == ('charge', 0.9)
    assert any(e.event == 'CHARGE' for e in r.events)


def aisle_scan(left=0.6, right=0.6, box=None, n=720):
    """폭 left+right 통로 가운데에서 본 스캔. box = (x0, x1, y_top): 오른쪽 랙에서 튀어나온 물체 (로봇 좌표)."""
    ranges = []
    for i in range(n):
        a = -math.pi + i * 2 * math.pi / n
        s, c = math.sin(a), math.cos(a)
        r = 3.5
        if s > 1e-6:
            r = min(r, left / s)
        if s < -1e-6:
            r = min(r, right / -s)
        if box and s < -1e-6:
            x0, x1, ytop = box                    # ytop 은 음수 (오른쪽)
            t = ytop / s                          # y = ytop 평면까지 거리
            if 0 < t < r and x0 <= t * c <= x1:
                r = t
        ranges.append(r)
    return ranges


def test_scan_sample_finds_protrusion_ahead():
    inc = 2 * math.pi / 720
    w, x, front = scan_sample(scan_to_points(aisle_scan(), -math.pi, inc))
    assert abs(w - 1.2) < 0.02 and front > 3.0
    w, x, _ = scan_sample(scan_to_points(aisle_scan(box=(0.6, 1.0, -0.15)), -math.pi, inc))
    assert abs(w - 0.75) < 0.02 and 0.5 < x < 1.1          # 0.8 m 앞에서 폭 0.75 m


def test_judge_aisle():
    ok = judge_aisle([(1.2, 0.0, 3.0)] * 5, 'aisle_A_mid', 1.2, 0.8)
    assert ok['status'] == 'OK' and ok['width'] == 1.2
    narrow = judge_aisle([(0.75, 0.8, 3.0), (0.76, 0.8, 3.0), (1.2, 0.0, 3.0)], 'aisle_B_mid', 1.2, 0.8)
    assert narrow['status'] == 'NARROW'                          # 중앙값 0.76: 한 장의 튐은 무시
    blocked = judge_aisle([(1.2, 0.0, 0.7)] * 3, 'aisle_B_mid', 1.2, 0.8)
    assert blocked['status'] == 'BLOCKED'
