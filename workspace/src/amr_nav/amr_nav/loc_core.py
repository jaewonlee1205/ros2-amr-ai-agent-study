"""위치 추정 품질 판정. ROS 에 의존하지 않는 순수 함수와 클래스 (단위 테스트 대상).

운영 중 위치 추정 실패는 '주행 실패'로 나타나기 전에 징후가 먼저 보인다.
  1. 스캔 정합률 하락: 추정 위치에서 스캔을 지도에 겹치면 벽과 안 맞는다 (가장 직접적인 지표)
  2. AMCL 공분산 증가: 파티클이 퍼짐
  3. map->odom 보정 점프: 한 번에 크게 바뀜 -> 잘못된 곳으로 수렴했을 가능성
납치(로봇을 들어 옮김)·바퀴 슬립 직후에는 공분산이 작은 채로 틀린 위치를 믿는 경우가 많다.
그래서 공분산만 보지 않고 스캔 정합률을 함께 본다. 세 지표로 OK / DEGRADED / LOST 를 판정한다.
"""
import math
from dataclasses import dataclass

import numpy as np

OK, DEGRADED, LOST = 'OK', 'DEGRADED', 'LOST'


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


@dataclass
class LocThresholds:
    xy_std_warn: float = 0.15      # m
    xy_std_lost: float = 0.40
    yaw_std_warn: float = 0.10     # rad (약 6도)
    yaw_std_lost: float = 0.30
    jump_xy: float = 0.30          # 한 주기에 map->odom 이 이만큼 바뀌면 점프
    jump_yaw: float = 0.20
    match_warn: float = 0.60       # 스캔 점 중 지도 벽 근처(tol)에 떨어지는 비율
    match_lost: float = 0.35
    match_tol: float = 0.10        # m


def covariance_std(cov36):
    """PoseWithCovariance 6x6 공분산에서 xy 표준편차(큰 값)와 yaw 표준편차."""
    sx = math.sqrt(max(cov36[0], 0.0))
    sy = math.sqrt(max(cov36[7], 0.0))
    syaw = math.sqrt(max(cov36[35], 0.0))
    return max(sx, sy), syaw


def judge(cov36, th=LocThresholds(), match=None):
    """공분산(6x6 펼친 36개)과 스캔 정합률(0~1, 없으면 None)로 (상태, 설명)."""
    sxy, syaw = covariance_std(cov36)
    text = f"xy {sxy:.2f}m, yaw {math.degrees(syaw):.1f}deg" + (f", 정합 {match:.0%}" if match is not None else "")
    if match is not None and match < th.match_lost:
        return LOST, f"스캔이 지도와 맞지 않음 ({text})"
    if sxy > th.xy_std_lost or syaw > th.yaw_std_lost:
        return LOST, f"위치 불확실성 큼 ({text})"
    if (match is not None and match < th.match_warn) or sxy > th.xy_std_warn or syaw > th.yaw_std_warn:
        return DEGRADED, f"위치 추정 품질 저하 ({text})"
    return OK, f"정상 ({text})"


def distance_field(occupied, resolution):
    """점유 칸까지의 거리(m) 영상. occupied: bool 배열 (행 0 = 지도 위쪽)."""
    import cv2
    free = (~occupied).astype(np.uint8)
    return cv2.distanceTransform(free, cv2.DIST_L2, 3) * resolution


def match_ratio(points, dist, origin, resolution, tol):
    """지도 좌표 점들 [(x, y), ...] 중 벽에서 tol 안에 떨어지는 비율. 지도 밖 점은 빼고 센다."""
    if len(points) == 0:
        return None
    pts = np.asarray(points, dtype=float)
    h, w = dist.shape
    cols = np.floor((pts[:, 0] - origin[0]) / resolution).astype(int)
    rows = h - 1 - np.floor((pts[:, 1] - origin[1]) / resolution).astype(int)
    inside = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    if inside.sum() == 0:
        return 0.0
    return float((dist[rows[inside], cols[inside]] <= tol).mean())


def scan_points_in_map(ranges, angle_min, angle_increment, sensor_pose, step=4):
    """스캔(유효 거리만)을 지도 좌표로. sensor_pose = 지도에서 본 센서 자세 (x, y, yaw)."""
    sx, sy, syaw = sensor_pose
    out = []
    for i in range(0, len(ranges), step):
        r = ranges[i]
        if not math.isfinite(r) or r <= 0.0:
            continue
        a = syaw + angle_min + i * angle_increment
        out.append((sx + r * math.cos(a), sy + r * math.sin(a)))
    return out


class CorrectionTracker:
    """map->odom 변환(위치 추정이 오도메트리에 더하는 보정량)의 점프와 누적을 추적한다."""

    def __init__(self, th=LocThresholds()):
        self.th = th
        self.prev = None
        self.first = None
        self.jumps = 0

    def update(self, x, y, yaw, t):
        out = {"jump": False, "dxy": 0.0, "dyaw": 0.0, "drift_rate": 0.0}
        if self.prev is not None:
            px, py, pyaw, _ = self.prev
            out["dxy"] = math.hypot(x - px, y - py)
            out["dyaw"] = abs(angle_diff(yaw, pyaw))
            if out["dxy"] > self.th.jump_xy or out["dyaw"] > self.th.jump_yaw:
                out["jump"] = True
                self.jumps += 1
        if self.first is None:
            self.first = (x, y, yaw, t)
        else:
            fx, fy, _, ft = self.first
            if t > ft:
                out["drift_rate"] = math.hypot(x - fx, y - fy) / (t - ft)   # m/s
        self.prev = (x, y, yaw, t)
        out["jumps_total"] = self.jumps
        return out

