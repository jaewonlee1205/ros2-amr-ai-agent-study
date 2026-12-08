"""센서 토픽 상태 판정. ROS 에 의존하지 않는 순수 함수와 클래스 (단위 테스트 대상).

관제·운영에서 "센서가 살아 있는가"는 세 가지로 본다.
  1. 주기(rate): 기대 주기보다 느려졌는가 (USB 대역폭, CPU 과부하, 드라이버 재시작)
  2. 신선도(age): 마지막 메시지가 너무 오래되었는가 (케이블 단선, 노드 정지)
  3. 지연(latency): header.stamp 와 수신 시각 차이가 큰가 (시간 동기 문제, 네트워크 지연)
여기에 센서별 품질 지표(LiDAR 유효점 비율 등)를 더해 OK / WARN / ERROR 를 낸다.
"""
from collections import deque
from dataclasses import dataclass, field

OK, WARN, ERROR, STALE = 0, 1, 2, 3          # diagnostic_msgs/DiagnosticStatus 레벨과 같은 값
LEVEL_NAME = {OK: "OK", WARN: "WARN", ERROR: "ERROR", STALE: "STALE"}


@dataclass
class TopicSpec:
    name: str
    expected_hz: float
    warn_ratio: float = 0.8        # 기대 주기의 80% 미만이면 WARN
    error_ratio: float = 0.5       # 50% 미만이면 ERROR
    max_age: float = 1.0           # 마지막 수신 후 이 시간(s)이 지나면 STALE
    max_latency: float = 0.2       # stamp 지연이 이 값(s)을 넘으면 WARN
    min_valid_ratio: float = 0.0   # 품질 지표 하한 (0이면 검사 안 함)


@dataclass
class TopicStats:
    window: float = 5.0
    arrivals: deque = field(default_factory=deque)
    last_latency: float = 0.0
    last_quality: float = None

    def add(self, recv_time, latency=None, quality=None):
        """recv_time: 수신 시각 (벽시계. 시뮬레이션이 멈춰도 흐르는 시계여야 끊김을 잡는다)
        latency: 수신 시각(ROS 시계) - header.stamp. 시간 동기 문제를 본다"""
        self.arrivals.append(recv_time)
        while self.arrivals and recv_time - self.arrivals[0] > self.window:
            self.arrivals.popleft()
        if latency is not None:
            self.last_latency = latency
        if quality is not None:
            self.last_quality = quality

    def rate(self, now: float) -> float:
        # 오래된 수신 기록 정리 후 창 안의 간격으로 주기 계산
        while self.arrivals and now - self.arrivals[0] > self.window:
            self.arrivals.popleft()
        if len(self.arrivals) < 2:
            return 0.0
        span = self.arrivals[-1] - self.arrivals[0]
        return (len(self.arrivals) - 1) / span if span > 0 else 0.0

    def age(self, now: float) -> float:
        return now - self.arrivals[-1] if self.arrivals else float("inf")


def evaluate(spec, stats, now):
    """토픽 하나의 상태 레벨, 메시지, 값 목록을 돌려준다."""
    age = stats.age(now)
    hz = stats.rate(now)
    values = {"hz": round(hz, 2), "expected_hz": spec.expected_hz, "age_s": round(age, 3),
              "latency_s": round(stats.last_latency, 3)}
    if stats.last_quality is not None:
        values["quality"] = round(stats.last_quality, 3)

    if age > spec.max_age:
        return STALE, f"{spec.name}: {age:.1f}s 동안 수신 없음", values
    level, msgs = OK, []
    ratio = hz / spec.expected_hz if spec.expected_hz > 0 else 1.0
    if ratio < spec.error_ratio:
        level = ERROR
        msgs.append(f"주기 {hz:.1f}Hz (기대 {spec.expected_hz:.0f}Hz)")
    elif ratio < spec.warn_ratio:
        level = max(level, WARN)
        msgs.append(f"주기 저하 {hz:.1f}Hz")
    if stats.last_latency > spec.max_latency:
        level = max(level, WARN)
        msgs.append(f"지연 {stats.last_latency * 1000:.0f}ms")
    if spec.min_valid_ratio > 0 and stats.last_quality is not None and stats.last_quality < spec.min_valid_ratio:
        level = max(level, WARN)
        msgs.append(f"유효 데이터 비율 {stats.last_quality:.0%}")
    return level, f"{spec.name}: " + (", ".join(msgs) if msgs else "정상"), values


def summarize(levels):
    """여러 센서 레벨 중 가장 나쁜 값 (STALE 은 ERROR 와 같은 심각도로 취급)."""
    if not levels:
        return OK
    worst = max(levels)
    return ERROR if worst == STALE else worst
