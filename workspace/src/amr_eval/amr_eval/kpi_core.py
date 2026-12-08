"""과정 KPI 모으기. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상). 14회차.

각 회차의 측정 도구가 ~/results 에 남긴 기록을 읽어 필수 KPI 를 계산한다.
  kpi_map_iou.csv (4, 6)  kpi_localization.csv (7)  kpi_nav.csv (9)  mission_events.csv (10, 11)
  fleet_events.csv (12)  agent_eval_<llm>.csv (13)  kpi_e2e.csv (14)
  보조: kpi_map_defects.csv (4), kpi_odom_drift.csv (6)
"""
import csv
import math
import os

from amr_eval.mission_kpi import run_kpi, split_runs


def read_csv(path):
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


def last(rows, key, where=None):
    sel = [r for r in rows if where is None or where(r)]
    if not sel or sel[-1].get(key, '') == '':
        return None
    try:
        return float(sel[-1][key])
    except ValueError:
        return None


def nav_kpis(rows):
    """label 별 주행 성공률·경로 효율. 경로 효율 = 계획 거리 / 실제 거리 (성공한 목표만)."""
    out = {}
    for label in dict.fromkeys(r['label'] for r in rows):
        rs = [r for r in rows if r['label'] == label]
        ok = [r for r in rs if r['result'] == 'SUCCEEDED']
        eff = []
        for r in ok:
            p, t = float(r['planned_m']), float(r['traveled_m'])
            if t > 0.05 and math.isfinite(p):
                eff.append(p / t)
        out[label] = {'goals': len(rs), 'success_rate': round(len(ok) / len(rs), 3),
                      'path_efficiency': round(sum(eff) / len(eff), 3) if eff else None}
    return out


def mission_kpis(events):
    runs = [run_kpi(r) for r in split_runs(events)]
    if not runs:
        return {}
    total = sum(k['steps_total'] for k in runs)
    done = sum(k['steps_done'] for k in runs)
    rec = sum(k['recoverable_failures'] for k in runs)
    ok = sum(k['recovered'] for k in runs)
    return {'runs': len(runs), 'completion_rate': round(done / total, 3) if total else None,
            'recovery_rate': round(ok / rec, 3) if rec else None, 'recoverable_failures': rec}


def fleet_kpis(rows):
    submitted, finished, cancelled = {}, {}, set()
    conflicts = deadlocks = 0
    for r in rows:
        t = float(r['t'])
        if r['type'] == 'TASK_SUBMITTED':
            submitted[r['task']] = t
        elif r['type'] in ('TASK_DONE', 'TASK_FAILED'):
            finished[r['task']] = (t, r['type'] == 'TASK_DONE')
        elif r['type'] == 'TASK_CANCELLED':
            cancelled.add(r['task'])
        elif r['type'] == 'ZONE_CONFLICT':
            conflicts += 1
        elif r['type'] == 'DEADLOCK':
            deadlocks += 1
    counted = [k for k in submitted if k not in cancelled]
    done = [k for k in counted if k in finished and finished[k][1]]
    return {'tasks': len(counted), 'tasks_done': len(done),
            'completion_rate': round(len(done) / len(counted), 3) if counted else None,
            'zone_conflicts': conflicts, 'deadlocks': deadlocks}


def agent_kpis(rows):
    if not rows:
        return {}

    def rate(kinds):
        sel = [r for r in rows if r['kind'] in kinds]
        return round(sum(r['ok'] == 'True' for r in sel) / len(sel), 3) if sel else None

    return {'items': len(rows), 'interpretation_accuracy': rate({'task', 'query'}),
            'invalid_rejection_rate': rate({'reject', 'clarify'})}


def e2e_kpis(rows):
    ok = [float(r['total_s']) for r in rows if r.get('status') == 'DONE']
    if not rows:
        return {}
    ok.sort()
    return {'commands': len(rows), 'done': len(ok),
            'latency_avg_s': round(sum(ok) / len(ok), 1) if ok else None,
            'latency_max_s': round(ok[-1], 1) if ok else None,
            'agent_avg_s': round(sum(float(r['agent_s']) for r in rows) / len(rows), 3)}


def collect(results='~/results'):
    d = os.path.expanduser(results)
    p = lambda name: os.path.join(d, name)  # noqa: E731
    agents = {}
    if os.path.isdir(d):
        for name in sorted(os.listdir(d)):
            if name.startswith('agent_eval_') and name.endswith('.csv'):
                agents[name[len('agent_eval_'):-4]] = agent_kpis(read_csv(p(name)))
    iou_rows = read_csv(p('kpi_map_iou.csv'))
    return {
        'map_iou': last(iou_rows, 'iou', lambda r: 'warehouse' in r.get('label', '')) or last(iou_rows, 'iou'),
        'map_defects': (read_csv(p('kpi_map_defects.csv')) or [{}])[-1].get('result'),
        'loc_err_m': last(read_csv(p('kpi_localization.csv')), 'mean_err_m'),
        'odom_drift_pct': last(read_csv(p('kpi_odom_drift.csv')), 'drift_pct'),
        'nav': nav_kpis(read_csv(p('kpi_nav.csv'))),
        'mission': mission_kpis(read_csv(p('mission_events.csv'))),
        'fleet': fleet_kpis(read_csv(p('fleet_events.csv'))),
        'agent': agents,
        'e2e': e2e_kpis(read_csv(p('kpi_e2e.csv'))),
    }


def fmt(v, pct=False, unit=''):
    if v is None or v == {}:
        return '측정 안 함'
    return f'{v * 100:.1f}%' if pct else f'{v}{unit}'


def to_markdown(k, when=''):
    nav = k['nav'].get('tuned') or (list(k['nav'].values())[-1] if k['nav'] else {})
    agent = k['agent'].get('mock') or (list(k['agent'].values())[-1] if k['agent'] else {})
    rows = [
        ('SLAM', '지도 IoU', fmt(k['map_iou']), 'kpi_map_iou.csv (4, 6회차)'),
        ('Localization', '위치 추정 평균 오차', fmt(k['loc_err_m'], unit=' m'), 'kpi_localization.csv (7)'),
        ('Navigation', '주행 성공률', fmt(nav.get('success_rate'), True), 'kpi_nav.csv (9)'),
        ('Navigation', '경로 효율', fmt(nav.get('path_efficiency')), 'kpi_nav.csv (9)'),
        ('Task', '작업 완료율 (임무 단계)', fmt(k['mission'].get('completion_rate'), True), 'mission_events.csv (11)'),
        ('Task', '작업 완료율 (플릿 작업)', fmt(k['fleet'].get('completion_rate'), True), 'fleet_events.csv (12, 14)'),
        ('Fleet', '공유 구역 진입 충돌', fmt(k['fleet'].get('zone_conflicts'), unit=' 건'), 'fleet_events.csv (12, 14)'),
        ('Agent', '명령 해석 정확도', fmt(agent.get('interpretation_accuracy'), True), 'agent_eval_*.csv (13)'),
        ('Agent', '잘못된 명령 거부율', fmt(agent.get('invalid_rejection_rate'), True), 'agent_eval_*.csv (13)'),
        ('Reliability', '실패 복구율', fmt(k['mission'].get('recovery_rate'), True), 'mission_events.csv (10, 11)'),
        ('System', 'End-to-End 지연 (평균)', fmt(k['e2e'].get('latency_avg_s'), unit=' s'), 'kpi_e2e.csv (14)'),
    ]
    lines = ['# AMR AI Agent 시스템 KPI 리포트', '', when, '',
             '| 영역 | KPI | 결과 | 근거 기록 |', '|---|---|---|---|']
    lines += [f'| {a} | {b} | {c} | {d} |' for a, b, c, d in rows]
    lines += ['', '## 보조 지표', '',
              f'- 지도 결함 검사 마지막 판정: {k["map_defects"] or "측정 안 함"}',
              f'- 오도메트리 드리프트: {fmt(k["odom_drift_pct"], unit=" %")}',
              f'- 교착 탐지: {fmt(k["fleet"].get("deadlocks"), unit=" 건")}']
    if len(k['nav']) > 1:
        lines += ['', '## 주행 조건 비교', '', '| 조건 | 목표 수 | 성공률 | 경로 효율 |', '|---|---|---|---|']
        lines += [f'| {lb} | {v["goals"]} | {fmt(v["success_rate"], True)} | {fmt(v["path_efficiency"])} |'
                  for lb, v in k['nav'].items()]
    if len(k['agent']) > 1:
        lines += ['', '## LLM 비교', '', '| LLM | 해석 정확도 | 거부율 |', '|---|---|---|']
        lines += [f'| {lb} | {fmt(v["interpretation_accuracy"], True)} | {fmt(v["invalid_rejection_rate"], True)} |'
                  for lb, v in k['agent'].items()]
    return '\n'.join(lines) + '\n'
