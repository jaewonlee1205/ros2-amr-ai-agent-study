"""임무 이벤트 기록으로 KPI 계산. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상).

입력: ~/results/mission_events.csv (mission_executor 가 남긴 이벤트, 한 줄 = 이벤트 1개)
  t, robot, mission, step_index, step_name, event, detail

KPI
  작업 완료율 = SUCCEEDED 단계 수 / 전체 단계 수          (실무 예제 1 에서는 임무의 단계 = 작업)
  실패 복구율 = 복구 성공 단계 수 / 복구 가능한 실패 단계 수
                복구 가능한 실패 = 한 번 이상 FAILED 했고 원인이 LOC_LOST, ESTOP 이 아닌 단계
                복구 성공       = 그 단계가 결국 SUCCEEDED
"""
import csv
import os

NON_RECOVERABLE = ('LOC_LOST', 'ESTOP')


def read_events(path):
    with open(os.path.expanduser(path), newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def split_runs(events):
    """MISSION_START ~ MISSION_END 를 한 번의 실행으로 묶는다. 로봇별로 따로 센다."""
    runs, cur = [], {}
    for e in events:
        key = e.get('robot', '')
        if e['event'] == 'MISSION_START':
            cur[key] = {'robot': key, 'mission': e['mission'], 'start': float(e['t']), 'events': [e]}
            continue
        run = cur.get(key)
        if run is None:
            continue
        run['events'].append(e)
        if e['event'] == 'MISSION_END':
            run['end'] = float(e['t'])
            run['summary'] = e['detail']
            runs.append(run)
            cur.pop(key)
    return runs


def run_kpi(run):
    steps = {}
    findings = []
    for e in run['events']:
        idx = int(e['step_index'])
        if idx < 0:
            continue
        s = steps.setdefault(idx, {'name': e['step_name'], 'failed': [], 'ok': False, 'skipped': False})
        if e['event'] == 'FAILED':
            s['failed'].append(e['detail'])
        elif e['event'] == 'SUCCEEDED':
            s['ok'] = True
        elif e['event'] == 'SKIPPED':
            s['skipped'] = True
        elif e['event'] == 'FINDING':
            findings.append({'step': e['step_name'], 'detail': e['detail']})
    total = int(run['summary'].split('/')[1].split()[0]) if '/' in run.get('summary', '') else len(steps)
    done = sum(1 for s in steps.values() if s['ok'])
    recoverable = [s for s in steps.values()
                   if s['failed'] and not any(d.startswith(NON_RECOVERABLE) for d in s['failed'])]
    recovered = sum(1 for s in recoverable if s['ok'])
    return {'robot': run['robot'], 'mission': run['mission'], 'duration_s': round(run['end'] - run['start'], 1),
            'steps_total': total, 'steps_done': done,
            'completion_rate': round(done / total, 3) if total else 0.0,
            'recoverable_failures': len(recoverable), 'recovered': recovered,
            'recovery_rate': round(recovered / len(recoverable), 3) if recoverable else None,
            'issues': [f for f in findings if not f['detail'].split()[1:2] == ['OK']],
            'summary': run.get('summary', '')}


def to_markdown(kpis, semantic=None):
    lines = ['# 순찰·점검 운영 리포트', '',
             '| 로봇 | 임무 | 소요 (s) | 작업 완료율 | 실패 복구율 | 요약 |', '|---|---|---|---|---|---|']
    for k in kpis:
        rr = '-' if k['recovery_rate'] is None else f'{k["recovery_rate"]:.0%} ({k["recovered"]}/{k["recoverable_failures"]})'
        lines.append(f'| {k["robot"]} | {k["mission"]} | {k["duration_s"]} | {k["completion_rate"]:.0%} '
                     f'({k["steps_done"]}/{k["steps_total"]}) | {rr} | {k["summary"]} |')
    lines += ['', '## 점검 발견 사항', '']
    issues = [(k['mission'], i) for k in kpis for i in k['issues']]
    if issues:
        lines += [f'- [{m}] {i["step"]}: {i["detail"]}' for m, i in issues]
    else:
        lines.append('- 없음')
    if semantic:
        lines += ['', '## 물체 변화 (시맨틱 지도 비교)', '']
        names = {'moved': '이동', 'missing': '사라짐', 'new': '새로 생김'}
        changed = [x for x in semantic.get('items', []) if x['status'] != 'same']
        for x in changed:
            p = x['current'] or x['base']
            lines.append(f'- {names[x["status"]]}: {x["label"]} ({p["x"]:.2f}, {p["y"]:.2f})')
        if not changed:
            lines.append('- 변화 없음')
    return '\n'.join(lines) + '\n'
