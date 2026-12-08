import math

import pytest

from amr_perception.semantic_core import SemanticMap, locate_by_bearing, scan_range_at


def scan_with_wall(dist=2.0, n=360):
    """앞쪽 벽까지 수직 거리 dist 인 스캔 (0 ~ 2pi, 1도 간격). 뒤쪽은 inf."""
    ranges = []
    for i in range(n):
        a = math.radians(i)
        c = math.cos(a)
        ranges.append(dist / c if c > 0.2 else float('inf'))
    return ranges


def test_scan_range_at_uses_median_and_wraps():
    r = [3.0] * 360
    r[0] = 1.0
    r[1] = 1.1
    r[359] = 0.9
    assert scan_range_at(r, 0.0, math.radians(1), 0.0, 0.1, 3.5, half_window=1) == pytest.approx(1.0)


def test_locate_camera_at_scan_origin():
    ranges = scan_with_wall(2.0)
    p = locate_by_bearing(0.0, (0.0, 0.0, 0.0), ranges, 0.0, math.radians(1), 0.1, 3.5)
    assert p == pytest.approx((2.0, 0.0), abs=1e-3)


def test_locate_with_camera_offset():
    # 카메라가 스캔 원점보다 0.13 m 앞, 0.05 m 오른쪽. 정면 벽까지 2 m.
    ranges = scan_with_wall(2.0)
    p = locate_by_bearing(math.radians(20), (0.13, -0.05, 0.0), ranges, 0.0, math.radians(1), 0.1, 3.5)
    assert p[0] == pytest.approx(2.0, abs=0.03)                # 벽 위의 점
    expected_y = -0.05 + (2.0 - 0.13) * math.tan(math.radians(20))
    assert p[1] == pytest.approx(expected_y, abs=0.05)


def test_no_measurement_returns_none():
    ranges = [float('inf')] * 360
    assert locate_by_bearing(0.0, (0.0, 0.0, 0.0), ranges, 0.0, math.radians(1), 0.1, 3.5) is None


def test_association_and_confirmation():
    sm = SemanticMap(radius=0.5, min_observations=3)
    for dx in (0.0, 0.05, -0.05, 0.02):
        sm.add('red', 1.0 + dx, 2.0)
    sm.add('red', 4.0, 4.0)                 # 다른 물체 (1회 관측: 미확정)
    sm.add('green', 1.0, 2.0)               # 라벨이 다르면 다른 물체
    conf = sm.confirmed()
    assert [o['id'] for o in conf] == ['red_1']
    assert conf[0]['x'] == pytest.approx(1.005, abs=1e-3)
    assert conf[0]['observations'] == 4


def test_edge_of_occluder_is_rejected():
    # 정면 -2~+2도 중 왼쪽 절반은 0.8 m 기둥, 오른쪽 절반은 2 m 벽: 거리를 믿을 수 없다
    ranges = scan_with_wall(2.0)
    for i in (0, 1, 2):
        ranges[i] = 0.8
    assert locate_by_bearing(0.0, (0.0, 0.0, 0.0), ranges, 0.0, math.radians(1), 0.1, 3.5) is None
