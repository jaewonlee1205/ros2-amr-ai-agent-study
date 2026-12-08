import pytest

from amr_mission import battery_model as bm


def test_drain_time_only():
    assert bm.drain(50.0, 10.0, 0.0, idle_per_sec=0.1, per_meter=1.0) == pytest.approx(49.0)


def test_drain_distance():
    assert bm.drain(50.0, 0.0, 4.0, idle_per_sec=0.1, per_meter=0.5) == pytest.approx(48.0)


def test_drain_never_below_zero():
    assert bm.drain(1.0, 100.0, 100.0, idle_per_sec=1.0, per_meter=1.0) == 0.0


def test_charge_never_above_100():
    assert bm.charge(99.0, 10.0, per_sec=2.0) == 100.0


def test_negative_input_rejected():
    with pytest.raises(ValueError):
        bm.drain(50.0, -1.0, 0.0, 0.1, 0.1)


@pytest.mark.parametrize('percent, was_low, expected', [
    (25.0, False, False),   # 20 이상이면 정상
    (19.9, False, True),    # 20 미만으로 떨어짐
    (25.0, True, True),     # 저전력 상태에서 30 미만이면 유지
    (30.0, True, False),    # 30 이상 회복하면 해제
])
def test_low_state_hysteresis(percent, was_low, expected):
    assert bm.next_low_state(percent, was_low, 20.0, 30.0) is expected
