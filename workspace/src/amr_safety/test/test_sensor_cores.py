import math

from amr_safety import health_core as hc
from amr_safety import scan_quality as sq
from amr_safety.imu_core import ImuSample, check_stationary

INF = float('inf')


def test_classify_and_clean_follow_rep117():
    raw = [1.0, float('nan'), 0.0, 0.05, 20.0, INF]
    c = sq.classify(raw, 0.12, 3.5)
    assert c == {'valid': 1, 'nan': 1, 'zero': 1, 'below_min': 1, 'above_max': 1, 'inf': 1}
    cleaned = sq.clean_ranges(raw, 0.12, 3.5)
    assert cleaned[0] == 1.0 and cleaned[1] == INF and cleaned[2] == INF     # 0.0 은 장애물이 아니다
    assert cleaned[3] == -INF and cleaned[4] == INF


def test_mask_sector_across_pi():
    n = 360
    ranges = [1.0] * n
    inc = 2 * math.pi / n
    out = sq.mask_sectors(ranges, -math.pi, inc, [(math.radians(170), math.radians(-170))])
    masked = [i for i, r in enumerate(out) if r == INF]
    assert len(masked) == 21 and 0 in masked and n - 1 in masked              # 뒤쪽 20도 (+경계 1)


def test_aisle_clearance_width():
    n = 360
    inc = 2 * math.pi / n
    ranges = [3.0] * n
    ranges[90 + 180] = 0.5      # +90도(왼쪽)
    ranges[-90 + 180] = 0.7     # -90도(오른쪽)
    cl = sq.aisle_clearance(ranges, -math.pi, inc)
    assert abs(cl['width'] - 1.2) < 1e-9 and cl['front'] == 3.0


def test_health_rate_stale_and_quality():
    spec = hc.TopicSpec('lidar', expected_hz=5.0, max_age=1.0, min_valid_ratio=0.3)
    st = hc.TopicStats()
    for k in range(11):
        st.add(k * 0.2, latency=0.01, quality=0.9)
    level, _, v = hc.evaluate(spec, st, 2.05)
    assert level == hc.OK and abs(v['hz'] - 5.0) < 1e-6
    level, _, _ = hc.evaluate(spec, st, 3.5)          # 1.5 s 동안 수신 없음
    assert level == hc.STALE and hc.summarize([hc.OK, level]) == hc.ERROR
    st2 = hc.TopicStats()
    for k in range(11):
        st2.add(k * 0.5, quality=0.1)                  # 2 Hz (기대의 40%), 유효점 10%
    level, text, _ = hc.evaluate(spec, st2, 5.05)
    assert level == hc.ERROR and '유효' in text


def test_imu_stationary_checks():
    good = [ImuSample(0.01, -0.02, 9.81, 0.0, 0.0, 0.0001) for _ in range(100)]
    r = check_stationary(good, [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01])
    assert r.mounting_ok and r.covariance_ok and r.messages == ['정상']
    flipped = [ImuSample(0.0, 0.0, -9.81, 0.0, 0.0, 0.02) for _ in range(100)]
    r = check_stationary(flipped, [0.0] * 9)
    assert not r.mounting_ok and not r.covariance_ok and abs(r.yaw_drift_deg_per_min) > 60
