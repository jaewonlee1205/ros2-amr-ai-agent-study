import csv
import os

from amr_eval.kpi_core import collect, fleet_kpis, nav_kpis, to_markdown


def write(path, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def test_nav_and_fleet_kpis():
    n = nav_kpis([{'label': 'tuned', 'result': 'SUCCEEDED', 'planned_m': '4', 'traveled_m': '5'},
                  {'label': 'tuned', 'result': 'FAILED', 'planned_m': '4', 'traveled_m': '1'}])
    assert n['tuned'] == {'goals': 2, 'success_rate': 0.5, 'path_efficiency': 0.8}
    ev = [{'t': '0', 'type': 'TASK_SUBMITTED', 'task': 'T1'}, {'t': '0', 'type': 'TASK_SUBMITTED', 'task': 'T2'},
          {'t': '9', 'type': 'TASK_DONE', 'task': 'T1'}, {'t': '5', 'type': 'TASK_CANCELLED', 'task': 'T2'},
          {'t': '6', 'type': 'ZONE_CONFLICT', 'task': ''}]
    f = fleet_kpis(ev)
    assert f['completion_rate'] == 1.0 and f['zone_conflicts'] == 1


def test_collect_report(tmp_path):
    write(tmp_path / 'kpi_map_iou.csv', [{'label': 'warehouse_slam', 'iou': '0.81'}])
    write(tmp_path / 'kpi_localization.csv', [{'label': 'patrol', 'mean_err_m': '0.06'}])
    write(tmp_path / 'agent_eval_mock.csv', [{'kind': 'task', 'ok': 'True'}, {'kind': 'reject', 'ok': 'True'}])
    write(tmp_path / 'kpi_e2e.csv', [{'status': 'DONE', 'total_s': '42.0', 'agent_s': '0.01'}])
    k = collect(str(tmp_path))
    assert k['map_iou'] == 0.81 and k['loc_err_m'] == 0.06 and k['e2e']['latency_avg_s'] == 42.0
    md = to_markdown(k)
    assert '| SLAM | 지도 IoU | 0.81 |' in md and '측정 안 함' in md and '100.0%' in md
    assert os.path.exists(tmp_path / 'kpi_map_iou.csv')
