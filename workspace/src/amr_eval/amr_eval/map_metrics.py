"""지도 품질 지표. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상)."""
import math

import cv2
import numpy as np

from amr_eval.map_io import FREE, OCCUPIED, UNKNOWN


def map_stats(grid, resolution):
    """탐색 면적, 미탐색 비율, 점유 칸 수."""
    total = grid.size
    known = int(np.count_nonzero(grid != UNKNOWN))
    free = int(np.count_nonzero(grid == FREE))
    occ = int(np.count_nonzero(grid == OCCUPIED))
    cell_area = resolution * resolution
    return {
        'cells': total,
        'known_area_m2': round(known * cell_area, 2),
        'free_area_m2': round(free * cell_area, 2),
        'occupied_cells': occ,
        'unknown_ratio': round(1.0 - known / total, 4) if total else 1.0,
    }


def resample_gt(gt_map, slam_map, map_origin_in_world):
    """GT 지도(월드 좌표)를 SLAM 지도 격자로 옮긴다.

    map_origin_in_world = (x, y, yaw): SLAM 지도 좌표계 원점의 월드 위치.
    SLAM 을 시작한 로봇 위치(스폰 위치)가 지도 좌표계 원점이 된다.
    반환: SLAM 지도와 같은 크기의 격자 (지도 밖은 UNKNOWN).
    """
    x0, y0, yaw = map_origin_in_world
    c, s = math.cos(yaw), math.sin(yaw)
    out = np.full(slam_map.grid.shape, UNKNOWN, dtype=np.int8)
    rows, cols = np.indices(slam_map.grid.shape)
    mx = slam_map.origin[0] + (cols + 0.5) * slam_map.resolution
    my = slam_map.origin[1] + (slam_map.height - rows - 0.5) * slam_map.resolution
    wx = x0 + c * mx - s * my
    wy = y0 + s * mx + c * my
    gcol = np.floor((wx - gt_map.origin[0]) / gt_map.resolution).astype(int)
    grow = gt_map.height - 1 - np.floor((wy - gt_map.origin[1]) / gt_map.resolution).astype(int)
    inside = (grow >= 0) & (grow < gt_map.height) & (gcol >= 0) & (gcol < gt_map.width)
    out[inside] = gt_map.grid[grow[inside], gcol[inside]]
    return out


def _dilate(mask, cells):
    if cells <= 0:
        return mask.copy()
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * cells + 1, 2 * cells + 1))
    return cv2.dilate(mask.astype(np.uint8), k).astype(bool)


def occupancy_iou(slam_grid, gt_grid, tol_cells=2):
    """허용 오차가 있는 점유 IoU.

    TP: GT 장애물에서 tol_cells 이내에 있는 SLAM 장애물 칸
    FP: GT 장애물에서 tol_cells 보다 먼 SLAM 장애물 칸 (없는 벽을 그림)
    FN: SLAM 이 볼 수 있었던 GT 장애물 칸 중 SLAM 장애물이 tol_cells 이내에 없는 칸 (있는 벽을 놓침)
        "볼 수 있었던" = SLAM 의 빈 칸에서 tol_cells+1 이내 (벽 뒷면·탐색하지 않은 곳은 제외)
    IoU = TP / (TP + FP + FN)
    """
    slam_occ = slam_grid == OCCUPIED
    gt_occ = gt_grid == OCCUPIED
    slam_free = slam_grid == FREE
    near_gt = _dilate(gt_occ, tol_cells)
    near_slam = _dilate(slam_occ, tol_cells)
    visible = _dilate(slam_free, tol_cells + 1)
    tp = int(np.count_nonzero(slam_occ & near_gt))
    fp = int(np.count_nonzero(slam_occ & ~near_gt))
    fn = int(np.count_nonzero(gt_occ & visible & ~near_slam))
    denom = tp + fp + fn
    return {
        'tp': tp, 'fp': fp, 'fn': fn,
        'iou': round(tp / denom, 4) if denom else 0.0,
        'precision': round(tp / (tp + fp), 4) if tp + fp else 0.0,
        'recall': round((np.count_nonzero(gt_occ & visible) - fn) / max(1, np.count_nonzero(gt_occ & visible)), 4),
    }


def overlay_image(slam_grid, gt_grid, tol_cells=2):
    """비교 그림 (BGR): 회색=빈 곳, 초록=맞음(TP), 빨강=없는 벽(FP), 파랑=놓친 벽(FN)."""
    img = np.full(slam_grid.shape + (3,), 205, dtype=np.uint8)
    img[slam_grid == FREE] = (254, 254, 254)
    slam_occ = slam_grid == OCCUPIED
    gt_occ = gt_grid == OCCUPIED
    near_gt = _dilate(gt_occ, tol_cells)
    near_slam = _dilate(slam_occ, tol_cells)
    visible = _dilate(slam_grid == FREE, tol_cells + 1)
    img[gt_occ & visible & ~near_slam] = (220, 80, 0)      # 파랑: 놓친 벽
    img[slam_occ & near_gt] = (40, 160, 40)               # 초록: 맞음
    img[slam_occ & ~near_gt] = (30, 30, 220)              # 빨강: 없는 벽
    return img
