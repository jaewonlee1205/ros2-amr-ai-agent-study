import math

from amr_nav.bench_core import efficiency, percentile, summarize, to_markdown


def row(label, result, t, planned, traveled, rec=0, error=''):
    return {'label': label, 'result': result, 'time_s': t, 'planned_m': planned, 'traveled_m': traveled,
            'recoveries': rec, 'error': error}


def test_percentile_and_efficiency():
    assert percentile([1, 2, 3, 4], 50) == 2.5
    assert math.isnan(percentile([], 90))
    assert efficiency(4.0, 5.0) == 0.8
    assert math.isnan(efficiency(4.0, 0.0))


def test_summarize_per_label():
    rows = [row('a', 'SUCCEEDED', 10, 4.0, 4.4), row('a', 'SUCCEEDED', 20, 4.0, 5.0, rec=1),
            row('a', 'FAILED', 60, 4.0, 1.0, rec=3, error='104:no valid path'),
            row('b', 'SUCCEEDED', 12, 4.0, 4.0)]
    s = summarize(rows)
    assert s['a']['success_rate'] == round(2 / 3, 3)
    assert abs(s['a']['path_efficiency'] - (4 / 4.4 + 0.8) / 2) < 1e-3     # 실패한 목표는 효율에서 뺀다
    assert s['a']['recoveries_per_goal'] == 1.33 and s['a']['failures'] == ['104:no valid path']
    assert s['b']['success_rate'] == 1.0
    assert '| b | 1 | 100% |' in to_markdown(s)
