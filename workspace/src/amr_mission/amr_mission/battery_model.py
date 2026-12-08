"""배터리 잔량 계산. ROS 에 의존하지 않는 순수 함수만 둔다 (단위 테스트 대상)."""


def clamp(value: float, low: float = 0.0, high: float = 100.0) -> float:
    """value 를 [low, high] 범위로 자른다."""
    return max(low, min(high, value))


def drain(percent: float, dt_s: float, distance_m: float,
          idle_per_sec: float, per_meter: float) -> float:
    """시간과 주행 거리에 따라 줄어든 잔량을 돌려준다.

    percent      현재 잔량 (%)
    dt_s         지난 계산 이후 흐른 시간 (초)
    distance_m   그동안 주행한 거리 (m)
    idle_per_sec 가만히 있어도 1초마다 줄어드는 양 (%/s)
    per_meter    1 m 주행마다 줄어드는 양 (%/m)
    """
    if dt_s < 0 or distance_m < 0:
        raise ValueError('dt_s 와 distance_m 은 0 이상이어야 합니다')
    return clamp(percent - idle_per_sec * dt_s - per_meter * distance_m)


def charge(percent: float, dt_s: float, per_sec: float) -> float:
    """충전 중 dt_s 동안 늘어난 잔량을 돌려준다."""
    if dt_s < 0:
        raise ValueError('dt_s 는 0 이상이어야 합니다')
    return clamp(percent + per_sec * dt_s)


def next_low_state(percent: float, was_low: bool,
                   low_threshold: float, recover_threshold: float) -> bool:
    """히스테리시스가 있는 저전력 판정.

    low_threshold 미만으로 떨어지면 True, recover_threshold 이상으로 회복해야 False.
    두 값 사이에서는 이전 상태를 유지해 경고가 깜빡이지 않게 한다.
    """
    if recover_threshold < low_threshold:
        raise ValueError('recover_threshold 는 low_threshold 이상이어야 합니다')
    if was_low:
        return percent < recover_threshold
    return percent < low_threshold
