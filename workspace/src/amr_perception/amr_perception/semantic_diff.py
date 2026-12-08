"""시맨틱 지도 변화 감지: 기준 지도와 새 지도를 비교해 그대로/이동/사라짐/새로 생김을 찾는다.

순찰 AMR 의 대표 업무가 "어제와 달라진 것 찾기" 다. 기준 시맨틱 지도(정상 상태)를 한 번 만들어 두고,
순찰할 때마다 만든 지도와 비교한다. 비교는 라벨(색)이 같은 물체끼리 가까운 순서로 짝을 짓는다.

ros2 run amr_perception semantic_diff --base ~/maps/semantic_base.yaml --current ~/maps/semantic_map.yaml
ros2 run amr_perception semantic_diff --base $(ros2 pkg prefix amr_bringup)/share/amr_bringup/config/warehouse_objects.yaml \
    --current ~/maps/warehouse_semantic.yaml --label s06
결과: 화면 출력, ~/results/semantic_diff.csv (한 줄 요약), --json 경로에 상세 결과
"""
import argparse
import datetime
import json
import math
import os

import yaml

SAME, MOVED, MISSING, NEW = 'same', 'moved', 'missing', 'new'


def load_objects(path):
    """[{'id', 'label', 'x', 'y'}, ...]. 시맨틱 매퍼 저장 형식과 기대 목록 형식을 모두 읽는다."""
    with open(os.path.expanduser(path)) as f:
        data = yaml.safe_load(f) or {}
    out = []
    for i, o in enumerate(data.get('objects', [])):
        out.append({'id': str(o.get('id', f'obj{i}')), 'label': o['label'],
                    'x': float(o['x']), 'y': float(o['y'])})
    return out


def diff(base, current, moved_threshold=0.3, max_match=1.5):
    """짝짓기 결과 목록. 각 항목 {'status', 'label', 'base', 'current', 'dist'}.

    moved_threshold  이보다 멀어졌으면 이동 (시맨틱 지도 위치 오차가 0.1~0.2 m 이므로 그보다 크게)
    max_match        이보다 멀면 같은 물체로 보지 않는다 (사라짐 + 새로 생김)
    """
    pairs = []
    for b in base:
        for c in current:
            if b['label'] == c['label']:
                d = math.hypot(b['x'] - c['x'], b['y'] - c['y'])
                if d <= max_match:
                    pairs.append((d, b['id'], c['id']))
    pairs.sort()
    used_b, used_c, result = set(), set(), []
    bmap = {o['id']: o for o in base}
    cmap = {o['id']: o for o in current}
    for d, bid, cid in pairs:
        if bid in used_b or cid in used_c:
            continue
        used_b.add(bid)
        used_c.add(cid)
        result.append({'status': SAME if d <= moved_threshold else MOVED, 'label': bmap[bid]['label'],
                       'base': bmap[bid], 'current': cmap[cid], 'dist': round(d, 2)})
    for o in base:
        if o['id'] not in used_b:
            result.append({'status': MISSING, 'label': o['label'], 'base': o, 'current': None, 'dist': None})
    for o in current:
        if o['id'] not in used_c:
            result.append({'status': NEW, 'label': o['label'], 'base': None, 'current': o, 'dist': None})
    return result


def summarize(result):
    s = {SAME: 0, MOVED: 0, MISSING: 0, NEW: 0}
    for r in result:
        s[r['status']] += 1
    return s


def append_row(path, row):
    """CSV 에 한 줄 덧붙인다 (amr_eval.csv_log 와 같은 규칙. 패키지 의존을 늘리지 않으려고 따로 둔다)."""
    import csv
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)


def main():
    ap = argparse.ArgumentParser(description='시맨틱 지도 변화 감지')
    ap.add_argument('--base', required=True, help='기준 시맨틱 지도 (또는 기대 목록) yaml')
    ap.add_argument('--current', required=True, help='새로 만든 시맨틱 지도 yaml')
    ap.add_argument('--moved', type=float, default=0.3, help='이동으로 볼 거리 (m)')
    ap.add_argument('--label', default='')
    ap.add_argument('--csv', default='~/results/semantic_diff.csv')
    ap.add_argument('--json', default='~/results/semantic_diff_last.json')
    a = ap.parse_args()
    result = diff(load_objects(a.base), load_objects(a.current), a.moved)
    s = summarize(result)
    names = {SAME: '그대로', MOVED: '이동', MISSING: '사라짐', NEW: '새로 생김'}
    for r in sorted(result, key=lambda r: list(names).index(r['status'])):
        b, c = r['base'], r['current']
        where = (f'({b["x"]:.2f}, {b["y"]:.2f})' if b else '-') + ' -> ' + \
                (f'({c["x"]:.2f}, {c["y"]:.2f})' if c else '-')
        extra = f'  {r["dist"]:.2f} m' if r['dist'] is not None else ''
        print(f'  {names[r["status"]]:6s} {r["label"]:6s} {where}{extra}')
    print('요약: ' + ', '.join(f'{names[k]} {v}' for k, v in s.items()))
    append_row(a.csv, {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'label': a.label,
                       'base': a.base, 'current': a.current, **s})
    path = os.path.expanduser(a.json)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump({'summary': s, 'items': result}, f, ensure_ascii=False, indent=1)
