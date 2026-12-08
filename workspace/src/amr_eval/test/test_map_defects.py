import numpy as np

from amr_eval.map_defects import analyze, find_holes, find_slivers, find_speckles, verdict
from amr_eval.map_io import FREE, OCCUPIED, UNKNOWN


def room(h=60, w=80):
    """벽으로 둘러싸인 빈 방 (바깥은 미탐색)."""
    g = np.full((h, w), UNKNOWN, np.int8)
    g[5:h - 5, 5:w - 5] = FREE
    g[5, 5:w - 5] = g[h - 6, 5:w - 5] = OCCUPIED
    g[5:h - 5, 5] = g[5:h - 5, w - 6] = OCCUPIED
    return g


def test_clean_room_has_no_defects():
    _, s = analyze(room(), 0.05)
    assert s['speckle_count'] == s['sliver_count'] == s['hole_count'] == s['pocket_count'] == 0
    assert verdict(s)[0] == 'PASS'


def test_speckle_detected_only_when_isolated():
    g = room()
    g[30, 40] = OCCUPIED                 # 방 한가운데 점 1개
    g[7, 20] = OCCUPIED                  # 벽 바로 옆 점 (잡음이 아니라 벽의 일부로 본다)
    m = find_speckles(g)
    assert m[30, 40] and not m[7, 20]


def test_double_wall_sliver():
    g = room()
    g[20, 10:70] = OCCUPIED
    g[22, 10:70] = OCCUPIED              # 1칸 띄운 두 번째 벽
    m = find_slivers(g)
    assert m[21, 30] and not m[30, 30]


def test_unscanned_hole():
    g = room()
    g[25:30, 30:36] = UNKNOWN
    m = find_holes(g)
    assert m[27, 33] and m.sum() == 30
