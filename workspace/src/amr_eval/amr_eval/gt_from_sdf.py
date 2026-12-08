"""월드 SDF 의 상자·원기둥 충돌 형상을 격자로 칠해 Ground Truth 지도를 만든다.

ros2 run amr_eval gt_from_sdf --world $(ros2 pkg prefix amr_bringup)/share/amr_bringup/worlds/warehouse.sdf \
    --out ~/maps/warehouse_gt.yaml
LiDAR 높이(--height, 기본 0.17 m)를 지나는 형상만 장애물로 칠한다. 바닥 표시처럼 충돌이 없는 모델은 제외된다.
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from amr_eval.map_io import FREE, OCCUPIED, GridMap, save_map


def _pose(el):
    """<pose> → (x, y, z, yaw). 없으면 0."""
    v = [float(t) for t in (el.findtext('pose') or '0 0 0 0 0 0').split()]
    v += [0.0] * (6 - len(v))
    return v[0], v[1], v[2], v[5]


def _compose(a, b):
    """부모 자세 a 에 자식 자세 b 를 합친다 (평면 회전 + 높이)."""
    ax, ay, az, ayaw = a
    bx, by, bz, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return ax + c * bx - s * by, ay + s * bx + c * by, az + bz, ayaw + byaw


def shapes_from_sdf(path, height):
    """(kind, x, y, yaw, size...) 목록. kind = box(sx, sy) | cyl(r)"""
    root = ET.parse(path).getroot()
    out = []
    for model in root.iter('model'):
        mp = _pose(model)
        for link in model.findall('link'):
            lp = _compose(mp, _pose(link))
            for col in link.findall('collision'):
                x, y, z, yaw = _compose(lp, _pose(col))
                g = col.find('geometry')
                if g.find('box') is not None:
                    sx, sy, sz = [float(t) for t in g.find('box').findtext('size').split()]
                    if z - sz / 2 <= height <= z + sz / 2:
                        out.append(('box', x, y, yaw, sx, sy))
                elif g.find('cylinder') is not None:
                    r = float(g.find('cylinder').findtext('radius'))
                    ln = float(g.find('cylinder').findtext('length'))
                    if z - ln / 2 <= height <= z + ln / 2:
                        out.append(('cyl', x, y, 0.0, r))
    return out


def rasterize(shapes, resolution=0.05, margin=0.5):
    xs, ys = [], []
    for s in shapes:
        if s[0] == 'box':       # 회전한 상자를 감싸는 축 정렬 범위
            c, sn = abs(math.cos(s[3])), abs(math.sin(s[3]))
            ex, ey = c * s[4] / 2 + sn * s[5] / 2, sn * s[4] / 2 + c * s[5] / 2
        else:
            ex = ey = s[4]
        xs += [s[1] - ex, s[1] + ex]
        ys += [s[2] - ey, s[2] + ey]
    x0, x1 = min(xs) - margin, max(xs) + margin
    y0, y1 = min(ys) - margin, max(ys) + margin
    w = int(math.ceil((x1 - x0) / resolution))
    h = int(math.ceil((y1 - y0) / resolution))
    grid = np.full((h, w), FREE, dtype=np.int8)
    rows, cols = np.indices((h, w))
    cx = x0 + (cols + 0.5) * resolution
    cy = y0 + (h - rows - 0.5) * resolution
    for s in shapes:
        if s[0] == 'box':
            _, x, y, yaw, sx, sy = s
            c, sn = math.cos(-yaw), math.sin(-yaw)
            lx = c * (cx - x) - sn * (cy - y)
            ly = sn * (cx - x) + c * (cy - y)
            grid[(np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)] = OCCUPIED
        else:
            _, x, y, _, r = s
            grid[np.hypot(cx - x, cy - y) <= r] = OCCUPIED
    return GridMap(grid, resolution, (x0, y0, 0.0))


def main():
    ap = argparse.ArgumentParser(description='월드 SDF → Ground Truth 지도')
    ap.add_argument('--world', required=True)
    ap.add_argument('--out', required=True, help='출력 yaml 경로 (.pgm 도 함께 생김)')
    ap.add_argument('--height', type=float, default=0.17, help='LiDAR 측정 높이 (m)')
    ap.add_argument('--resolution', type=float, default=0.05)
    a = ap.parse_args()
    shapes = shapes_from_sdf(a.world, a.height)
    m = rasterize(shapes, a.resolution)
    out = os.path.expanduser(a.out)
    if not out.endswith('.yaml'):
        out += '.yaml'
    os.makedirs(os.path.dirname(out), exist_ok=True)
    save_map(m, out)
    print(f'형상 {len(shapes)}개 → {out} ({m.width} x {m.height} 칸, 원점 {m.origin[:2]})')


if __name__ == '__main__':
    main()
