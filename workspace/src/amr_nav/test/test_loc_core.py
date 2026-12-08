import math

import numpy as np

from amr_nav import loc_core as lc


def cov(sxy, syaw):
    c = [0.0] * 36
    c[0] = c[7] = sxy * sxy
    c[35] = syaw * syaw
    return c


def room_field():
    """4 m x 4 m 방 (해상도 0.05, 원점 (0, 0)) 의 벽 거리장."""
    occ = np.zeros((80, 80), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    return lc.distance_field(occ, 0.05)


def ring_scan(n=360):
    """방 한가운데 (2, 2) 에서 본 스캔: 각 방향 벽까지 거리."""
    out = []
    for i in range(n):
        a = -math.pi + i * 2 * math.pi / n
        dx, dy = math.cos(a), math.sin(a)
        tx = (3.975 - 2) / dx if dx > 1e-9 else ((0.025 - 2) / dx if dx < -1e-9 else 1e9)
        ty = (3.975 - 2) / dy if dy > 1e-9 else ((0.025 - 2) / dy if dy < -1e-9 else 1e9)
        out.append(min(tx, ty))
    return out


def test_match_ratio_detects_wrong_pose():
    dist = room_field()
    scan = ring_scan()
    good = lc.scan_points_in_map(scan, -math.pi, 2 * math.pi / 360, (2.0, 2.0, 0.0))
    bad = lc.scan_points_in_map(scan, -math.pi, 2 * math.pi / 360, (1.4, 2.3, 0.4))   # 납치 후 믿는 위치
    assert lc.match_ratio(good, dist, (0.0, 0.0), 0.05, 0.1) > 0.95
    assert lc.match_ratio(bad, dist, (0.0, 0.0), 0.05, 0.1) < 0.35


def test_judge_uses_match_even_when_covariance_small():
    assert lc.judge(cov(0.05, 0.03))[0] == lc.OK
    assert lc.judge(cov(0.05, 0.03), match=0.2)[0] == lc.LOST          # 공분산은 작지만 틀린 위치
    assert lc.judge(cov(0.2, 0.03), match=0.9)[0] == lc.DEGRADED
    assert lc.judge(cov(0.6, 0.03))[0] == lc.LOST


def test_correction_jump():
    t = lc.CorrectionTracker()
    t.update(0.0, 0.0, 0.0, 0.0)
    assert not t.update(0.05, 0.0, 0.0, 1.0)['jump']
    r = t.update(1.0, 0.5, 0.0, 2.0)
    assert r['jump'] and r['jumps_total'] == 1
