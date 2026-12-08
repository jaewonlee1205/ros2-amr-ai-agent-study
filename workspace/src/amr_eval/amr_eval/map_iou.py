"""SLAM 지도와 Ground Truth 지도를 비교해 지도 IoU 를 계산한다 (KPI: 지도 IoU).

ros2 run amr_eval map_iou --map ~/maps/tb3_world.yaml --gt ~/amr_data/maps/tb3_world_gt.yaml \
    --origin -2.0 -0.5 0.0 --label run1
--origin: SLAM 지도 좌표계 원점의 월드 위치 = SLAM 을 시작할 때 로봇의 월드 위치 (x y yaw)
결과: 화면 출력, ~/results/kpi_map_iou.csv, 비교 그림 <map>_iou.png
"""
import argparse
import datetime
import os

import cv2

from amr_eval.csv_log import append_row
from amr_eval.map_io import load_map
from amr_eval.map_metrics import occupancy_iou, overlay_image, resample_gt


def main():
    ap = argparse.ArgumentParser(description='지도 IoU (KPI)')
    ap.add_argument('--map', required=True, help='SLAM 지도 yaml')
    ap.add_argument('--gt', required=True, help='Ground Truth 지도 yaml (월드 좌표)')
    ap.add_argument('--origin', nargs=3, type=float, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--tol', type=int, default=2, help='허용 오차 (칸). 기본 2칸 = 0.1 m (해상도 0.05)')
    ap.add_argument('--label', default='')
    ap.add_argument('--csv', default='~/results/kpi_map_iou.csv')
    a = ap.parse_args()

    slam = load_map(a.map)
    gt = load_map(a.gt)
    gt_on_slam = resample_gt(gt, slam, a.origin)
    r = occupancy_iou(slam.grid, gt_on_slam, a.tol)
    png = os.path.splitext(os.path.expanduser(a.map))[0] + '_iou.png'
    cv2.imwrite(png, overlay_image(slam.grid, gt_on_slam, a.tol))
    row = {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'label': a.label,
           'map': a.map, 'tol_cells': a.tol, **r}
    csv_path = append_row(a.csv, row)          # 기록을 먼저 하고 출력한다
    print(f'지도 IoU = {r["iou"]:.3f}  (TP {r["tp"]}, FP {r["fp"]}, FN {r["fn"]}, '
          f'precision {r["precision"]:.3f}, recall {r["recall"]:.3f}, 허용 {a.tol}칸)')
    print('비교 그림:', png, '(초록=맞음, 빨강=없는 벽, 파랑=놓친 벽)')
    print('기록:', csv_path)


if __name__ == '__main__':
    main()
