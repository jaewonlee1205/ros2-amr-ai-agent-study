"""LaserScan 품질 계산. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상).

현장 LiDAR 데이터에서 자주 생기는 문제와 처리:
  - 무효값: 0.0, NaN, range_min 미만, range_max 초과  -> REP-117 규칙에 맞춰 분류·정리
  - 자기 몸체 감지: 로봇 기둥·범퍼·적재물이 스캔에 찍힘 -> 각도 구간 제거 (mask_sectors)
  - 방향별 최소 거리: 근접 장애물 판단, 통로 폭 측정 (10회차 통로 점검에서 다시 쓴다)
"""
import math
from dataclasses import dataclass

INF = float("inf")


@dataclass
class ScanStats:
    total: int
    valid: int
    valid_ratio: float
    nearest: float
    nearest_angle: float


def clean_ranges(ranges, range_min: float, range_max: float) -> list[float]:
    """REP-117 규칙으로 무효값을 정리한다.

    - NaN, 0.0  -> inf. 드라이버에 따라 '측정 실패'를 0.0 으로 보내는 경우가 많은데,
      그대로 두면 코스트맵이 로봇 바로 앞(0 m)에 장애물이 있다고 판단한다.
    - range_min 미만 -> -inf (너무 가까워 측정 불가. 안전 계층에서는 '근접'으로 취급할 수 있음)
    - range_max 초과 -> inf
    """
    out = []
    for r in ranges:
        if r is None or math.isnan(r) or r == 0.0:
            out.append(INF)
        elif r < range_min:
            out.append(-INF)
        elif r > range_max:
            out.append(INF)
        else:
            out.append(float(r))
    return out


def classify(ranges, range_min, range_max):
    """원시 측정값을 REP-117 기준으로 분류한 개수. 드라이버·센서 상태를 볼 때 쓴다."""
    c = {'valid': 0, 'nan': 0, 'zero': 0, 'below_min': 0, 'above_max': 0, 'inf': 0}
    for r in ranges:
        if r is None or math.isnan(r):
            c['nan'] += 1
        elif r == 0.0:
            c['zero'] += 1
        elif math.isinf(r):
            c['inf'] += 1
        elif r < range_min:
            c['below_min'] += 1
        elif r > range_max:
            c['above_max'] += 1
        else:
            c['valid'] += 1
    return c


def angle_of(i: int, angle_min: float, angle_increment: float) -> float:
    return angle_min + i * angle_increment


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def mask_sectors(ranges, angle_min: float, angle_increment: float, sectors) -> list[float]:
    """지정한 각도 구간(rad)을 inf 로 지운다. sectors = [(시작, 끝), ...], -pi~pi 기준.

    예: 로봇 뒤쪽 적재 기둥이 150~210도에 찍히면 [(2.618, -2.618)] 처럼 경계를 넘는 구간도 허용.
    """
    out = list(ranges)
    for i in range(len(out)):
        a = normalize_angle(angle_of(i, angle_min, angle_increment))
        for start, end in sectors:
            if start <= end:
                hit = start <= a <= end
            else:  # -pi/pi 경계를 넘는 구간
                hit = a >= start or a <= end
            if hit:
                out[i] = INF
                break
    return out


def scan_stats(ranges, angle_min: float, angle_increment: float) -> ScanStats:
    valid = [(i, r) for i, r in enumerate(ranges) if math.isfinite(r) and r > 0]
    if not valid:
        return ScanStats(len(ranges), 0, 0.0, INF, 0.0)
    i_min, r_min = min(valid, key=lambda t: t[1])
    return ScanStats(len(ranges), len(valid), len(valid) / max(1, len(ranges)), r_min,
                     normalize_angle(angle_of(i_min, angle_min, angle_increment)))


def sector_min(ranges, angle_min: float, angle_increment: float, center: float, half_width: float) -> float:
    """center ± half_width 구간의 최소 거리. 근접(-inf)은 0.0 으로 돌려준다."""
    best = INF
    for i, r in enumerate(ranges):
        a = normalize_angle(angle_of(i, angle_min, angle_increment) - center)
        if abs(a) <= half_width:
            if r == -INF:
                return 0.0
            if math.isfinite(r):
                best = min(best, r)
    return best


def aisle_clearance(ranges, angle_min: float, angle_increment: float) -> dict:
    """전방·좌·우 최소 거리와 통로 폭 추정치. 통로 막힘 판단과 리포트에 사용."""
    front = sector_min(ranges, angle_min, angle_increment, 0.0, math.radians(15))
    left = sector_min(ranges, angle_min, angle_increment, math.pi / 2, math.radians(10))
    right = sector_min(ranges, angle_min, angle_increment, -math.pi / 2, math.radians(10))
    width = left + right if math.isfinite(left) and math.isfinite(right) else INF
    return {"front": front, "left": left, "right": right, "width": width}
