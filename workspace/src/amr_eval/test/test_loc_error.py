import math

import pytest

from amr_eval.loc_error import nearest, pose_error


def test_pose_error():
    d, a = pose_error((1.0, 1.0, math.radians(179)), (1.3, 1.4, math.radians(-179)))
    assert d == pytest.approx(0.5)
    assert math.degrees(a) == pytest.approx(2.0)


def test_nearest_by_time():
    hist = [(1.0, 'a'), (1.05, 'b'), (1.10, 'c')]
    dt, pose = nearest(hist, 1.06)
    assert pose == 'b' and dt == pytest.approx(0.01)
    assert nearest(hist, 0.5)[1] == 'a'
    assert nearest(hist, 2.0)[1] == 'c'
    assert nearest([], 1.0) is None
