"""통로 점검 판정. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상).

점검 지점에서 로봇은 통로 방향을 보고 선다. 스캔 점을 로봇 좌표(x 앞, y 왼쪽)로 바꾸고, 앞뒤 half_length 구간을
bin_size 간격으로 나눠 칸마다 왼쪽 가장 가까운 점 + 오른쪽 가장 가까운 점 = 통로 폭을 구한다.
그중 가장 좁은 곳이 그 통로의 "유효 폭" 이다. 로봇 바로 옆만 재면 몇 걸음 앞에 튀어나온 팔레트를 놓친다.
  OK       최소 폭이 min_width 이상, 앞이 비어 있음
  NARROW   최소 폭이 min_width 미만: 랙 앞에 팔레트·상자가 튀어나와 통로가 좁아졌다 (지게차 통행 위험)
  BLOCKED  로봇 앞 몸체 폭 안쪽 block_distance 안에 장애물: 통로 안에 물건이 놓여 있다
한 장만 보면 흔들리므로 여러 장의 중앙값으로 판정한다.
"""
import math
import statistics


def scan_to_points(ranges, angle_min, angle_increment):
    """유효한 스캔 점 -> 로봇(스캔) 좌표 [(x, y), ...]."""
    pts = []
    for i, r in enumerate(ranges):
        if r is not None and math.isfinite(r) and r > 0.0:
            a = angle_min + i * angle_increment
            pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def width_profile(points, half_length=1.5, bin_size=0.25, side_max=1.2):
    """[(구간 중심 x, 왼쪽 거리, 오른쪽 거리, 폭)] . 한쪽이라도 안 보이는 구간은 뺀다."""
    out = []
    n = int(round(2 * half_length / bin_size))
    for k in range(n):
        c = -half_length + (k + 0.5) * bin_size
        left = [y for x, y in points if abs(x - c) <= bin_size / 2 and 0.0 < y <= side_max]
        right = [-y for x, y in points if abs(x - c) <= bin_size / 2 and -side_max <= y < 0.0]
        if left and right:
            out.append((round(c, 3), min(left), min(right), min(left) + min(right)))
    return out


def scan_sample(points, half_length=1.5, body_half_width=0.2):
    """스캔 한 장 -> (최소 폭, 그 위치 x, 앞 거리). 폭을 잴 수 없으면 (inf, None, 앞 거리)."""
    prof = width_profile(points, half_length)
    front = min((x for x, y in points if x > 0.0 and abs(y) <= body_half_width), default=float('inf'))
    if not prof:
        return float('inf'), None, front
    c, _, _, w = min(prof, key=lambda p: p[3])
    return w, c, front


def judge_aisle(samples, point, expected_width, min_width, block_distance=1.0):
    """samples = [(최소 폭, 위치 x, 앞 거리), ...] -> 발견 사항 dict."""
    if not samples:
        return {'point': point, 'status': 'NO_DATA', 'detail': '스캔 없음'}

    def med(vals):
        vals = [v for v in vals if v is not None and math.isfinite(v)]
        return statistics.median(vals) if vals else float('inf')

    width = med([s[0] for s in samples])
    where = med([s[1] for s in samples if s[1] is not None])
    front = med([s[2] for s in samples])
    if front < block_distance:
        status, detail = 'BLOCKED', f'앞 {front:.2f} m 에 장애물'
    elif width < min_width:
        status, detail = 'NARROW', f'최소 폭 {width:.2f} m < 기준 {min_width:.2f} m (로봇 기준 {where:+.2f} m 지점)'
    else:
        status, detail = 'OK', f'최소 폭 {width:.2f} m'
    fin = lambda v: round(v, 2) if math.isfinite(v) else None  # noqa: E731
    return {'point': point, 'status': status, 'width': fin(width), 'expected_width': expected_width,
            'at_x': fin(where), 'front': fin(front), 'detail': detail}
