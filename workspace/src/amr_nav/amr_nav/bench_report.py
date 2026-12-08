"""벤치마크 결과(~/results/kpi_nav.csv)를 조건별 비교표와 그림으로 만든다.

ros2 run amr_nav bench_report
ros2 run amr_nav bench_report --labels navfn_mppi astar_mppi astar_rpp
결과: ~/results/bench_report.md (비교표), ~/results/bench_report.png (성공률·경로 효율·p90 시간 막대)
"""
import argparse
import csv
import os

from amr_nav.bench_core import summarize, to_markdown


def main():
    ap = argparse.ArgumentParser(description='벤치마크 비교표')
    ap.add_argument('--csv', default='~/results/kpi_nav.csv')
    ap.add_argument('--labels', nargs='*', default=None, help='비교할 조건 (기본: 전부)')
    ap.add_argument('--out', default='~/results/bench_report')
    a = ap.parse_args()
    with open(os.path.expanduser(a.csv)) as f:
        rows = list(csv.DictReader(f))
    if a.labels:
        rows = [r for r in rows if r['label'] in a.labels]
    s = summarize(rows)
    if a.labels:
        s = {k: s[k] for k in a.labels if k in s}
    md = to_markdown(s)
    out = os.path.expanduser(a.out)
    with open(out + '.md', 'w') as f:
        f.write('# 주행 벤치마크 비교\n\n' + md)
    print(md)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        labels = list(s)
        fig, axes = plt.subplots(1, 3, figsize=(11, 3.2))
        for ax, key, title in zip(axes, ['success_rate', 'path_efficiency', 'time_p90_s'],
                                  ['success rate', 'path efficiency', 'time p90 (s)']):
            ax.bar(labels, [s[k][key] for k in labels], color='#3b6fd8')
            ax.set_title(title)
            ax.tick_params(axis='x', rotation=20)
        fig.tight_layout()
        fig.savefig(out + '.png', dpi=110)
        print('그림:', out + '.png')
    except ImportError:
        pass
    print('비교표:', out + '.md')
