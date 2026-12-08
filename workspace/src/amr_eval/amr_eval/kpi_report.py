"""KPI 리포트: ~/results 의 기록을 모아 ~/results/kpi_report.md 를 만든다. 14회차.

ros2 run amr_eval kpi_report
ros2 run amr_eval kpi_report --results ~/results
측정하지 않은 KPI 는 "측정 안 함" 으로 나온다. 그 회차의 측정 실습을 하고 다시 실행한다.
"""
import argparse
import datetime
import json
import os

from amr_eval.kpi_core import collect, to_markdown


def main():
    ap = argparse.ArgumentParser(description='KPI 리포트')
    ap.add_argument('--results', default='~/results')
    a = ap.parse_args()
    k = collect(a.results)
    md = to_markdown(k, f'생성 {datetime.datetime.now():%Y-%m-%d %H:%M}, 기록 폴더 `{a.results}`')
    md += '\n## 원자료\n\n```json\n' + json.dumps(k, ensure_ascii=False, indent=1) + '\n```\n'
    out = os.path.join(os.path.expanduser(a.results), 'kpi_report.md')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as f:
        f.write(md)
    print(md.split('## 원자료')[0])
    print('저장:', out)
