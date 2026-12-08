import math

from amr_eval.odom_drift import drift_summary, square_plan


def test_square_plan():
    p = square_plan(1.0, 2)
    assert len(p) == 16 and p[0] == ('fwd', 1.0) and p[1][0] == 'turn'


def test_drift_summary_counts_real_gap_only():
    s = drift_summary((0, 0, 0), (0.02, 0.0, 0.0), (1.0, 1.0, 0.0), (1.10, 1.0, math.radians(3)), 8.0)
    assert s['odom_gap_m'] == 0.02 and s['gt_gap_m'] == 0.1
    assert abs(s['drift_pct'] - 1.0) < 1e-9 and s['yaw_err_deg'] == 3.0
