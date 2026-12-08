import os

import pytest

from amr_nav.layout import Layout
from amr_nav.route_core import RouteConditions, edge_key, nearest_edge, plan_route, plan_with_reason

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'amr_bringup', 'config')


@pytest.fixture(scope='module')
def lay():
    return Layout.load(os.path.join(CFG, 'places.yaml'), os.path.join(CFG, 'warehouse_layout.yaml'))


def test_places_aliases_zones(lay):
    assert lay.resolve_place('B통로') == 'aisle_B_mid' and lay.resolve_place('도크 1') == 'dock_1'
    assert lay.resolve_place('없는곳') is None
    assert lay.zone_at(4.0, 1.1) == 'aisle_B' and lay.zone_at(0.0, 0.0) is None
    assert lay.keepout_at(7.3, 4.3) == 'hazard' and lay.speed_limit_at(0.0, 3.0) == 40
    for name, p in lay.places.items():                  # 어떤 장소도 출입 금지 구역 안에 있으면 안 된다
        assert lay.keepout_at(p.x, p.y) is None, name


def test_graph_connected(lay):
    for name in lay.places:
        assert plan_route(lay, 'dock_1', name) is not None, name


def test_route_avoids_blocked_aisle(lay):
    base = plan_route(lay, 'dock_1', 'aisle_A_east')
    assert 'aisle_A' in base.zones
    r = plan_with_reason(lay, 'dock_1', 'aisle_A_east', RouteConditions(closed_zones={'aisle_A'}))
    assert 'aisle_A' not in r.zones and '통제' in r.reason and r.est_time > base.est_time


def test_blocked_edge_keeps_inner_target_reachable(lay):
    blocked = {edge_key('aisle_B_west', 'aisle_B_mid')}
    r = plan_route(lay, 'dock_1', 'aisle_B_mid', RouteConditions(blocked_edges=blocked))
    assert r is not None and r.nodes[-2] == 'aisle_B_east'          # 반대편으로 돌아서 들어간다


def test_nearest_edge(lay):
    assert nearest_edge(lay, 3.0, 1.15) == ('aisle_B_west', 'aisle_B_mid')


def test_first_blocked_edge_from_costmap(lay):
    from amr_nav.route_core import first_blocked_edge
    res, origin = 0.05, (-1.0, -1.0)
    grid = [[0] * 180 for _ in range(120)]                 # 9 m x 6 m 빈 코스트맵
    for row in range(int((0.85 + 1.0) / res), int((1.35 + 1.0) / res)):   # 통로 B 의 x 2.75~3.25 에 상자
        for col in range(int((2.75 + 1.0) / res), int((3.25 + 1.0) / res)):
            grid[row][col] = 100
    route = ['dock_1', 'dock_2', 'aisle_B_west', 'aisle_B_mid', 'aisle_B_east']
    a, b, p = first_blocked_edge(lay, route, grid, origin, res)
    assert (a, b) == ('aisle_B_west', 'aisle_B_mid') and 2.7 <= p[0] <= 3.3
    assert first_blocked_edge(lay, ['dock_1', 'w_front', 'front_mid'], grid, origin, res) is None
