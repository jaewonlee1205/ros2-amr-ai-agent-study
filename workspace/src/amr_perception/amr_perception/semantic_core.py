"""시맨틱 지도 계산. ROS 에 의존하지 않는 순수 함수와 클래스 (단위 테스트 대상)."""
import math

import numpy as np


def scan_window(ranges, angle_min, angle_increment, angle, range_min, range_max, half_window=2):
    """angle 방향(라디안, 스캔 좌표계) 주변 빔들의 (거리 중앙값, 최대-최소 폭). 유효 값이 없으면 None."""
    n = len(ranges)
    idx = int(round((angle - angle_min) / angle_increment)) % n
    vals = []
    for k in range(idx - half_window, idx + half_window + 1):
        r = ranges[k % n]
        if math.isfinite(r) and range_min <= r <= range_max:
            vals.append(r)
    if not vals:
        return None
    return float(np.median(vals)), float(max(vals) - min(vals))


def scan_range_at(ranges, angle_min, angle_increment, angle, range_min, range_max, half_window=2):
    """angle 방향 주변 빔들의 거리 중앙값. 유효 값이 없으면 None."""
    w = scan_window(ranges, angle_min, angle_increment, angle, range_min, range_max, half_window)
    return None if w is None else w[0]


def locate_by_bearing(bearing, cam_in_scan, ranges, angle_min, angle_increment, range_min, range_max,
                      iterations=3, max_spread=0.15):
    """카메라 방위각과 LiDAR 거리로 물체 위치(스캔 좌표계)를 구한다.

    bearing      카메라 정면 기준 방위각 (rad, 왼쪽 +). 카메라 좌표계는 x 앞, y 왼쪽
    cam_in_scan  (x, y, yaw): 스캔 좌표계에서 본 카메라 위치·방향
    카메라와 LiDAR 는 떨어져 있으므로, 거리 추정 → 그 점을 스캔에서 본 각도 → 다시 거리 순으로
    몇 번 반복해 맞춘다. 반환: (x, y) 또는 None
    None 인 경우: 그 방향에 유효 측정이 없거나, 주변 빔의 거리 차이가 max_spread 보다 크다
    (물체 가장자리나 앞을 가린 기둥에 걸쳐 있어 거리를 믿을 수 없다).
    """
    cx, cy, cyaw = cam_in_scan
    ang = cyaw + bearing                       # 스캔 좌표계에서 본 광선 방향
    dx, dy = math.cos(ang), math.sin(ang)
    d = scan_range_at(ranges, angle_min, angle_increment, math.atan2(cy + dy, cx + dx),
                      range_min, range_max)
    if d is None:
        return None
    for _ in range(iterations):
        px, py = cx + d * dx, cy + d * dy      # 카메라에서 거리 d 만큼 간 점
        w = scan_window(ranges, angle_min, angle_increment, math.atan2(py, px), range_min, range_max)
        if w is None or w[1] > max_spread:
            return None
        r = w[0]
        # 스캔이 본 거리 r 과 같은 거리가 되도록 d 를 고친다 (|c + d·u| = r 의 근)
        b = cx * dx + cy * dy
        c = cx * cx + cy * cy - r * r
        disc = b * b - c
        if disc < 0:
            return None
        d = -b + math.sqrt(disc)
    return cx + d * dx, cy + d * dy


class SemanticMap:
    """같은 라벨의 관측이 radius 안에 들어오면 같은 물체로 묶는다 (최근접 이웃 연관)."""

    def __init__(self, radius=0.6, min_observations=3):
        self.radius = radius
        self.min_observations = min_observations
        self.objects = []          # dict: id, label, xs, ys

    def add(self, label, x, y):
        best, best_d = None, self.radius
        for o in self.objects:
            if o['label'] != label:
                continue
            d = math.hypot(np.mean(o['xs']) - x, np.mean(o['ys']) - y)
            if d < best_d:
                best, best_d = o, d
        if best is None:
            n = sum(1 for o in self.objects if o['label'] == label) + 1
            best = {'id': f'{label}_{n}', 'label': label, 'xs': [], 'ys': []}
            self.objects.append(best)
        best['xs'].append(x)
        best['ys'].append(y)
        return best['id']

    def confirmed(self):
        """관측이 min_observations 이상인 물체만 (id, label, x, y, n, spread)."""
        out = []
        for o in self.objects:
            n = len(o['xs'])
            if n < self.min_observations:
                continue
            spread = float(np.sqrt(np.var(o['xs']) + np.var(o['ys'])))
            out.append({'id': o['id'], 'label': o['label'], 'x': round(float(np.mean(o['xs'])), 3),
                        'y': round(float(np.mean(o['ys'])), 3), 'observations': n,
                        'spread_m': round(spread, 3)})
        return out
