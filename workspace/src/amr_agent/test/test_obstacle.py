import os

from amr_nav.layout import Layout

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_bringup', 'config')
L = Layout.load(os.path.join(CFG, 'places.yaml'), os.path.join(CFG, 'warehouse_layout.yaml'))


def test_obstacle_tracker_block_and_clear():
    from amr_agent.obstacle_core import ObstacleTracker, blocking_edge
    assert set(blocking_edge(L, 3.0, 1.15)) == {"aisle_B_west", "aisle_B_mid"}
    assert blocking_edge(L, 4.0, 2.0) is None            # 랙 B 위 (간선에서 멀다)
    assert blocking_edge(L, 7.2, 0.0) is None            # 제자리의 빨간 팔레트는 통로를 막지 않는다
    t = ObstacleTracker(L, clear_after=10)
    acts = t.update([("red", 3.0, 1.15, 0.0), ("blue", 4.0, 1.1, 0.0)], 0.0)
    assert [a[0] for a in acts] == ["block"]
    assert t.update([("red", 3.0, 1.15, 5.0)], 5.0) == []
    acts = t.update([], 16.0)
    assert acts and acts[0][0] == "unblock"
