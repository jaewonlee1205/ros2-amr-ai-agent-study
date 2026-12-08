import math

import numpy as np
import pytest

from amr_nav.places import load_places, path_length, yaw_to_quaternion


def test_load_places(tmp_path):
    p = tmp_path / 'p.yaml'
    p.write_text('frame_id: map\nplaces:\n  a: {x: 1, y: 2, yaw_deg: 90, desc: test}\n')
    pl = load_places(str(p))
    assert pl['a']['x'] == 1.0 and pl['a']['yaw'] == pytest.approx(math.pi / 2)


def test_quaternion():
    q = yaw_to_quaternion(math.pi)
    assert q[2] == pytest.approx(1.0) and q[3] == pytest.approx(0.0, abs=1e-9)


def test_path_length():
    assert path_length([(0, 0), (3, 0), (3, 4)]) == pytest.approx(7.0)


def test_clearance():
    from amr_eval.map_io import FREE, OCCUPIED, GridMap
    from amr_nav.check_places import clearance_m
    g = np.full((40, 40), FREE, dtype=np.int8)
    g[:, 30] = OCCUPIED                         # x = 1.5 m 의 벽 (해상도 0.05)
    m = GridMap(g, 0.05, (0.0, 0.0, 0.0))
    assert clearance_m(m, 1.0, 1.0) == pytest.approx(0.5, abs=0.06)


def test_check_place_states():
    from amr_eval.map_io import FREE, OCCUPIED, UNKNOWN, GridMap
    from amr_nav.check_places import check_place
    g = np.full((40, 40), FREE, dtype=np.int8)
    g[:, 30] = OCCUPIED                         # x = 1.5 m 의 벽
    g[20, 10] = UNKNOWN                         # (0.525, 0.975) 미탐색 칸
    m = GridMap(g, 0.05, (0.0, 0.0, 0.0))
    assert check_place(m, 1.0, 1.0, 0.30)[0] == 'OK'
    assert check_place(m, 1.4, 1.0, 0.30)[0] == 'FAIL'      # 벽까지 0.1 m
    assert check_place(m, 1.52, 1.0, 0.30)[0] == 'FAIL'     # 벽 칸
    assert check_place(m, 0.525, 0.975, 0.30)[0] == 'WARN'  # 미탐색이지만 여유 충분
    assert check_place(m, 5.0, 1.0, 0.30)[0] == 'FAIL'      # 지도 밖
