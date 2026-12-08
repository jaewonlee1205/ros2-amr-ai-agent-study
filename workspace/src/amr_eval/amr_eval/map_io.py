"""점유 격자 지도 파일(.yaml + .pgm) 읽기·쓰기. nav2_map_server 와 같은 규칙을 쓴다."""
import os

import cv2
import numpy as np
import yaml

UNKNOWN, FREE, OCCUPIED = -1, 0, 100


class GridMap:
    """grid[행, 열] 은 UNKNOWN/FREE/OCCUPIED. 행 0 이 지도의 위쪽(y 최대)이다 (영상과 같은 방향)."""

    def __init__(self, grid, resolution, origin):
        self.grid = grid
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]), float(origin[2]) if len(origin) > 2 else 0.0)

    @property
    def height(self):
        return self.grid.shape[0]

    @property
    def width(self):
        return self.grid.shape[1]

    def cell_center(self, row, col):
        """격자 칸의 중심 좌표 (지도 좌표계, m). origin 의 회전은 0 으로 가정한다."""
        x = self.origin[0] + (col + 0.5) * self.resolution
        y = self.origin[1] + (self.height - row - 0.5) * self.resolution
        return x, y

    def world_to_cell(self, x, y):
        """좌표 → (행, 열). 지도 밖이면 None."""
        col = int(np.floor((x - self.origin[0]) / self.resolution))
        row_from_bottom = int(np.floor((y - self.origin[1]) / self.resolution))
        row = self.height - 1 - row_from_bottom
        if 0 <= row < self.height and 0 <= col < self.width:
            return row, col
        return None


def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(img_path)
    negate = int(meta.get('negate', 0))
    p = img.astype(np.float32) / 255.0 if negate else (255.0 - img.astype(np.float32)) / 255.0
    grid = np.full(img.shape, UNKNOWN, dtype=np.int8)
    grid[p > float(meta.get('occupied_thresh', 0.65))] = OCCUPIED
    grid[p < float(meta.get('free_thresh', 0.25))] = FREE
    if meta.get('mode', 'trinary') == 'trinary':
        grid[img == 205] = UNKNOWN      # map_saver 가 미탐색 칸에 쓰는 값
    return GridMap(grid, meta['resolution'], meta['origin'])


def save_map(grid_map, yaml_path):
    """GridMap 을 map_server 형식(.pgm + .yaml)으로 저장한다."""
    base = os.path.splitext(yaml_path)[0]
    img = np.full(grid_map.grid.shape, 205, dtype=np.uint8)
    img[grid_map.grid == FREE] = 254
    img[grid_map.grid == OCCUPIED] = 0
    cv2.imwrite(base + '.pgm', img)
    meta = {
        'image': os.path.basename(base) + '.pgm',
        'mode': 'trinary',
        'resolution': grid_map.resolution,
        'origin': [grid_map.origin[0], grid_map.origin[1], grid_map.origin[2]],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }
    with open(yaml_path, 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
