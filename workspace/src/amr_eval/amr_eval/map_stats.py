"""지도 파일의 탐색 면적·미탐색 비율을 출력하고 ~/results/map_quality.csv 에 기록한다.

ros2 run amr_eval map_stats ~/maps/tb3_world.yaml --label run1
"""
import argparse
import datetime

from amr_eval.csv_log import append_row
from amr_eval.map_io import load_map
from amr_eval.map_metrics import map_stats


def main():
    ap = argparse.ArgumentParser(description='지도 품질 통계')
    ap.add_argument('map_yaml')
    ap.add_argument('--label', default='', help='CSV 에 남길 실험 이름')
    ap.add_argument('--csv', default='~/results/map_quality.csv')
    a = ap.parse_args()
    m = load_map(a.map_yaml)
    st = map_stats(m.grid, m.resolution)
    print(f'지도: {a.map_yaml}')
    print(f'  크기 {m.width} x {m.height} 칸, 해상도 {m.resolution} m')
    for k, v in st.items():
        print(f'  {k:16s} {v}')
    row = {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'label': a.label,
           'map': a.map_yaml, **st}
    print('기록:', append_row(a.csv, row))


if __name__ == '__main__':
    main()
