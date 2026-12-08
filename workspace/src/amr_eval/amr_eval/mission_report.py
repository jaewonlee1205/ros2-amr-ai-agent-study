"""순찰·점검 운영 리포트 (KPI: 작업 완료율, 실패 복구율). 11회차 실무 예제 1.

ros2 run amr_eval mission_report                       # 마지막 임무 실행 1건
ros2 run amr_eval mission_report --all --label m1      # 기록된 모든 실행
결과: 화면 출력, ~/results/m1_report.md, ~/results/kpi_mission.csv (실행마다 한 줄)
~/results/semantic_diff_last.json 이 있으면 물체 변화도 리포트에 넣는다 (5회차 semantic_diff).
"""
import argparse
import datetime
import json
import os

from amr_eval.csv_log import append_row
from amr_eval.mission_kpi import read_events, run_kpi, split_runs, to_markdown


def main():
    ap = argparse.ArgumentParser(description='임무 운영 리포트')
    ap.add_argument('--events', default='~/results/mission_events.csv')
    ap.add_argument('--all', action='store_true', help='모든 실행 (기본: 마지막 1건)')
    ap.add_argument('--label', default='')
    ap.add_argument('--out', default='~/results/m1_report.md')
    ap.add_argument('--semantic', default='~/results/semantic_diff_last.json')
    a = ap.parse_args()
    runs = split_runs(read_events(a.events))
    if not runs:
        raise SystemExit('끝난 임무 실행이 없다 (MISSION_END 이벤트 없음)')
    runs = runs if a.all else runs[-1:]
    kpis = [run_kpi(r) for r in runs]
    sem = None
    sp = os.path.expanduser(a.semantic)
    if os.path.exists(sp):
        with open(sp, encoding='utf-8') as f:
            sem = json.load(f)
    md = to_markdown(kpis, sem)
    out = os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as f:
        f.write(md)
    now = datetime.datetime.now().isoformat(timespec='seconds')
    for k in kpis:
        append_row('~/results/kpi_mission.csv', {
            'time': now, 'label': a.label, 'robot': k['robot'], 'mission': k['mission'],
            'duration_s': k['duration_s'], 'completion_rate': k['completion_rate'],
            'recovery_rate': '' if k['recovery_rate'] is None else k['recovery_rate'],
            'recoverable_failures': k['recoverable_failures'], 'issues': len(k['issues'])})
    print(md)
    print('리포트:', out)
