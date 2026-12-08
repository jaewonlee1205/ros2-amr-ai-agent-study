import numpy as np
import pytest

from amr_eval.map_io import FREE, OCCUPIED, UNKNOWN, GridMap, load_map, save_map
from amr_eval.map_metrics import map_stats, occupancy_iou, resample_gt


def room(n=40, wall_col=30):
    """빈 방 + 오른쪽 세로 벽 하나."""
    g = np.full((n, n), FREE, dtype=np.int8)
    g[:, wall_col] = OCCUPIED
    g[:, wall_col + 1:] = UNKNOWN
    return g


def test_stats():
    g = np.full((10, 10), UNKNOWN, dtype=np.int8)
    g[:5, :] = FREE
    g[0, 0] = OCCUPIED
    st = map_stats(g, 0.1)
    assert st['known_area_m2'] == pytest.approx(0.5)
    assert st['unknown_ratio'] == pytest.approx(0.5)
    assert st['occupied_cells'] == 1


def test_iou_perfect():
    g = room()
    r = occupancy_iou(g, g, tol_cells=1)
    assert r['iou'] == 1.0 and r['fp'] == 0 and r['fn'] == 0


def test_iou_within_tolerance_and_beyond():
    gt = room(wall_col=30)
    shifted = room(wall_col=31)          # 1칸 밀린 벽
    assert occupancy_iou(shifted, gt, tol_cells=1)['iou'] == 1.0
    r = occupancy_iou(room(wall_col=27), gt, tol_cells=1)   # 3칸 밀림
    assert r['iou'] < 0.2 and r['fp'] > 0


def test_ghost_wall_is_false_positive():
    gt = room()
    slam = gt.copy()
    slam[10, 5:15] = OCCUPIED            # 없는 벽
    r = occupancy_iou(slam, gt, tol_cells=1)
    assert r['fp'] == 10


def test_resample_with_offset(tmp_path):
    # GT: 월드 x=1.0 에 세로 벽. SLAM 지도 원점이 월드 (0.5, 0) 이면 지도 좌표 x=0.5 에 벽이 보여야 한다
    res = 0.1
    gt = GridMap(np.full((20, 20), FREE, dtype=np.int8), res, (0.0, -1.0, 0.0))
    gt.grid[:, 10] = OCCUPIED                       # 월드 x = 1.0 ~ 1.1
    slam = GridMap(np.full((20, 20), FREE, dtype=np.int8), res, (0.0, -1.0, 0.0))
    out = resample_gt(gt, slam, (0.5, 0.0, 0.0))
    cols = np.where((out == OCCUPIED).any(axis=0))[0]
    assert list(cols) == [5]                        # 지도 x = 0.5 ~ 0.6


def test_save_and_load_roundtrip(tmp_path):
    g = room(20, 10)
    m = GridMap(g, 0.05, (-1.0, -2.0, 0.0))
    save_map(m, str(tmp_path / 'r.yaml'))
    m2 = load_map(str(tmp_path / 'r.yaml'))
    assert (m2.grid == g).all()
    assert m2.origin[:2] == (-1.0, -2.0)
