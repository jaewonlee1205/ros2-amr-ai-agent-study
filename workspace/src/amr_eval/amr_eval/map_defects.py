"""Ground Truth 없이 지도 결함을 찾는다 (현장 지도 검수용).

현장에는 기준 지도(GT)가 없다. 그래서 운영 전에 "이 지도를 써도 되는가" 를 지도 자체의 모양으로 판단한다.
  speckle  자유 공간 한가운데의 작은 점유 덩어리. 사람·지게차 같은 움직이는 물체, 반사 노이즈
           -> 코스트맵에 가짜 장애물이 생겨 경로가 돌아간다
  sliver   양옆이 벽인 1~2칸짜리 빈 틈. 회전 중 위치가 틀어져 벽이 두 겹으로 찍힌 흔적 (이중 벽)
           -> AMCL 이 두 벽 중 어느 쪽에 맞출지 헷갈린다
  hole     자유 공간에 둘러싸인 미탐색 구멍. 그 자리를 스캔이 지나가지 않았다
           -> 그 위치로 가는 목표가 거부되거나 경로 계획이 실패한다
  pocket   주 자유 공간과 이어지지 않은 작은 자유 공간. 벽 틈으로 스캔이 새어 나간 흔적
           -> 문제는 적지만 지도 경계가 지저분해진다

ros2 run amr_eval map_defects --map ~/maps/warehouse.yaml --label slam_slow
결과: 화면 출력, ~/results/kpi_map_defects.csv, 결함 표시 그림 <map>_defects.png
"""
import argparse
import datetime
import os

import cv2
import numpy as np

from amr_eval.csv_log import append_row
from amr_eval.map_io import FREE, OCCUPIED, UNKNOWN, load_map


def components(mask):
    """8-연결 덩어리. (개수, 라벨 영상, 통계[label] = (x, y, w, h, area)) 배경(0) 포함."""
    return cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)


def find_speckles(grid, max_cells=4, clearance=3):
    """작은 점유 덩어리 중 주변 clearance 칸 안에 다른 점유가 없는 것. 반환: 덩어리 마스크 목록 대신 전체 마스크."""
    occ = grid == OCCUPIED
    n, labels, stats, _ = components(occ)
    out = np.zeros(grid.shape, bool)
    k = np.ones((2 * clearance + 1, 2 * clearance + 1), np.uint8)
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] > max_cells:
            continue
        blob = labels == i
        ring = cv2.dilate(blob.astype(np.uint8), k).astype(bool) & ~blob
        if not (occ & ring).any() and (grid[ring] == FREE).mean() > 0.9:
            out |= blob
    return out


def find_slivers(grid, max_gap=2):
    """가로 또는 세로로 양쪽이 점유이고 사이가 1~max_gap 칸인 자유 칸."""
    free = grid == FREE
    occ = grid == OCCUPIED
    out = np.zeros(grid.shape, bool)
    h, w = grid.shape
    for gap in range(1, max_gap + 1):
        # 가로: occ[c-1] free[c..c+gap-1] occ[c+gap]
        left = np.zeros_like(occ)
        left[:, 1:] = occ[:, :-1]
        right = np.zeros_like(occ)
        right[:, :w - gap] = occ[:, gap:]
        run = free.copy()
        for g in range(1, gap):
            shifted = np.zeros_like(free)
            shifted[:, :w - g] = free[:, g:]
            run &= shifted
        hits = left & right & run
        for g in range(gap):
            shifted = np.zeros_like(hits)
            shifted[:, g:] = hits[:, :w - g] if g else hits
            out |= shifted
        up = np.zeros_like(occ)
        up[1:, :] = occ[:-1, :]
        down = np.zeros_like(occ)
        down[:h - gap, :] = occ[gap:, :]
        run = free.copy()
        for g in range(1, gap):
            shifted = np.zeros_like(free)
            shifted[:h - g, :] = free[g:, :]
            run &= shifted
        hits = up & down & run
        for g in range(gap):
            shifted = np.zeros_like(hits)
            shifted[g:, :] = hits[:h - g, :] if g else hits
            out |= shifted
    return out & free


def find_holes(grid, min_cells=4):
    """경계에 닿지 않고 둘레가 모두 자유 칸인 미탐색 덩어리."""
    unk = grid == UNKNOWN
    n, labels, stats, _ = components(unk)
    out = np.zeros(grid.shape, bool)
    h, w = grid.shape
    k = np.ones((3, 3), np.uint8)
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area < min_cells or x == 0 or y == 0 or x + bw >= w or y + bh >= h:
            continue
        blob = labels == i
        ring = cv2.dilate(blob.astype(np.uint8), k).astype(bool) & ~blob
        if (grid[ring] == FREE).all():
            out |= blob
    return out


def find_pockets(grid):
    """가장 큰 자유 공간과 이어지지 않은 자유 덩어리들."""
    n, labels, stats, _ = components(grid == FREE)
    if n <= 2:
        return np.zeros(grid.shape, bool)
    main = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return (labels > 0) & (labels != main)


def analyze(grid, resolution):
    """결함 마스크와 요약값."""
    masks = {'speckle': find_speckles(grid), 'sliver': find_slivers(grid),
             'hole': find_holes(grid), 'pocket': find_pockets(grid)}
    cell_area = resolution * resolution
    free_area = float((grid == FREE).sum()) * cell_area
    summary = {'free_area_m2': round(free_area, 2)}
    for k, m in masks.items():
        n = components(m)[0] - 1
        summary[f'{k}_count'] = int(n)
        summary[f'{k}_m2'] = round(float(m.sum()) * cell_area, 3)
    return masks, summary


def verdict(s):
    """운영 투입 판단 (교육용 기준). 현장 기준은 고객사와 정한다."""
    issues = []
    if s['sliver_m2'] > 0.05:
        issues.append('이중 벽: 느리게 다시 매핑하거나 루프를 닫는다')
    if s['hole_m2'] > 0.10:
        issues.append('미탐색 구멍: 그 구역을 다시 지나가며 매핑한다')
    if s['speckle_count'] > 10:
        issues.append('잡음 점: 사람·물체가 없을 때 매핑하거나 지도 편집기로 지운다')
    return 'PASS' if not issues else 'CHECK', issues


COLORS = {'speckle': (0, 0, 230), 'sliver': (200, 0, 200), 'hole': (0, 140, 255), 'pocket': (230, 120, 0)}


def overlay(grid, masks):
    img = np.full(grid.shape + (3,), 205, np.uint8)
    img[grid == FREE] = (255, 255, 255)
    img[grid == OCCUPIED] = (0, 0, 0)
    for k, m in masks.items():
        img[cv2.dilate(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)] = COLORS[k]
    return img


def main():
    ap = argparse.ArgumentParser(description='지도 결함 검사 (GT 없이)')
    ap.add_argument('--map', required=True)
    ap.add_argument('--label', default='')
    ap.add_argument('--csv', default='~/results/kpi_map_defects.csv')
    a = ap.parse_args()
    m = load_map(os.path.expanduser(a.map))
    masks, s = analyze(m.grid, m.resolution)
    result, issues = verdict(s)
    png = os.path.splitext(os.path.expanduser(a.map))[0] + '_defects.png'
    cv2.imwrite(png, overlay(m.grid, masks))
    append_row(a.csv, {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'label': a.label,
                       'map': a.map, 'result': result, **s})
    print(f'자유 공간 {s["free_area_m2"]} m2')
    for k in ('speckle', 'sliver', 'hole', 'pocket'):
        print(f'  {k:8s} {s[k + "_count"]:3d}개  {s[k + "_m2"]:.3f} m2')
    print(f'판정: {result}')
    for i in issues:
        print(f'  - {i}')
    print('결함 그림:', png, '(빨강=잡음 점, 보라=이중 벽 틈, 주황=미탐색 구멍, 파랑=떨어진 자유 공간)')
