"""장소 검증: 각 장소가 지도의 빈 칸에 있고 장애물에서 충분히 떨어져 있는지 확인한다 (Nav2 불필요).

ros2 run amr_nav check_places --map ~/maps/warehouse.yaml
"""
import argparse
import sys

import numpy as np

from amr_nav.places import load_places


def clearance_m(grid_map, x, y, max_m=1.0):
    """(x, y) 에서 가장 가까운 장애물(점유 칸)까지 거리. max_m 안에 없으면 max_m."""
    from amr_eval.map_io import OCCUPIED
    cell = grid_map.world_to_cell(x, y)
    if cell is None:
        return None
    r0, c0 = cell
    k = int(max_m / grid_map.resolution)
    best = max_m
    g = grid_map.grid
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            r, c = r0 + dr, c0 + dc
            if 0 <= r < g.shape[0] and 0 <= c < g.shape[1] and g[r, c] == OCCUPIED:
                best = min(best, float(np.hypot(dr, dc)) * grid_map.resolution)
    return best


def check_place(grid_map, x, y, min_clearance):
    """(상태, 설명). 상태 = OK | WARN | FAIL.

    FAIL: 지도 밖, 장애물 칸, 장애물까지 min_clearance 미만
    WARN: 미탐색 칸이지만 장애물에서 충분히 떨어져 있음. 긴 통로 가운데는 LiDAR 정면 빔이
          최대 거리 밖이라 측정이 없어 미탐색 줄무늬가 생긴다. Nav2 전역 경로 계획은 미탐색 칸을
          지날 수 있도록 설정되어 있다 (allow_unknown).
    """
    from amr_eval.map_io import FREE, OCCUPIED
    cell = grid_map.world_to_cell(x, y)
    if cell is None:
        return 'FAIL', '지도 밖'
    v = grid_map.grid[cell]
    cl = clearance_m(grid_map, x, y)
    if v == OCCUPIED:
        return 'FAIL', '장애물 칸'
    if cl < min_clearance:
        return 'FAIL', f'장애물까지 {cl:.2f} m (기준 {min_clearance:.2f} m 미만)'
    if v != FREE:
        return 'WARN', f'미탐색 칸, 장애물까지 {cl:.2f} m'
    return 'OK', f'빈 칸, 장애물까지 {cl:.2f} m'


def main():
    from amr_eval.map_io import load_map
    ap = argparse.ArgumentParser(description='장소 검증')
    ap.add_argument('--map', required=True)
    ap.add_argument('--places', default=None)
    ap.add_argument('--min-clearance', type=float, default=0.30, help='로봇 반경 0.22 m + 여유')
    a = ap.parse_args()
    m = load_map(a.map)
    bad = 0
    for name, p in load_places(a.places).items():
        status, why = check_place(m, p['x'], p['y'], a.min_clearance)
        bad += status == 'FAIL'
        print(f'[{status:4s}] {name:14s} ({p["x"]:5.2f}, {p["y"]:5.2f}) {why}')
    print('모든 장소 통과' if bad == 0 else f'{bad}곳 수정 필요')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
