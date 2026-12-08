"""속도 명령 안전 가드 계산. ROS 에 의존하지 않는 순수 클래스 (단위 테스트 대상).

현장 AMR 에는 내비게이션, 원격 조종, 상위 시스템(임무·플릿·에이전트) 등 여러 곳에서 속도 명령이 들어온다.
모터 드라이버 바로 앞에 다음 규칙을 거는 노드를 두는 것이 일반적이다.
  - 최대 속도 제한 (감속 구역 비율 포함)
  - 가속도 제한 (급출발·급정지로 적재물이 떨어지는 것을 막음)
  - 워치독: 명령이 끊기면 정지 (통신이 끊겼을 때 마지막 명령으로 계속 달리는 사고 방지)
  - 비상 정지 입력: 가속도 제한 없이 즉시 0
안전 인증이 필요한 정지 기능은 안전 PLC·안전 스캐너가 맡는다. 이 가드는 그 앞의 소프트웨어 보조 계층이다.
"""
from dataclasses import dataclass


@dataclass
class GuardConfig:
    max_linear: float = 0.26        # m/s (TurtleBot3 Waffle 최고 속도)
    max_angular: float = 1.0        # rad/s
    max_linear_acc: float = 0.5     # m/s^2
    max_angular_acc: float = 2.0    # rad/s^2
    timeout: float = 0.5            # s. 이 시간 동안 새 명령이 없으면 정지


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def step_toward(current, target, max_step):
    """current 를 target 쪽으로 최대 max_step 만큼 움직인다."""
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


class VelocityGuard:
    """on_command() 로 명령을 받고, 일정 주기로 update() 를 불러 내보낼 속도를 얻는다."""

    def __init__(self, cfg: GuardConfig):
        self.cfg = cfg
        self.target = (0.0, 0.0)
        self.output = (0.0, 0.0)
        self.last_cmd_time = None
        self.estop = False
        self.speed_scale = 1.0      # 감속 구역 등에서 주는 최고 속도 비율 0~1
        self.reason = '대기'

    def on_command(self, linear, angular, now):
        self.target = (linear, angular)
        self.last_cmd_time = now

    def set_estop(self, active):
        self.estop = bool(active)

    def update(self, now, dt):
        c = self.cfg
        if self.estop:
            self.output, self.reason = (0.0, 0.0), '비상 정지'
            return self.output
        if self.last_cmd_time is None or now - self.last_cmd_time > c.timeout:
            target, self.reason = (0.0, 0.0), '명령 시간 초과'
        else:
            lin_max = c.max_linear * self.speed_scale
            ang_max = c.max_angular * max(self.speed_scale, 0.3)    # 회전은 너무 줄이면 제자리에서 못 돈다
            target = (clamp(self.target[0], -lin_max, lin_max), clamp(self.target[1], -ang_max, ang_max))
            self.reason = '정상' if target == self.target else '속도 제한 적용'
        lin = step_toward(self.output[0], target[0], c.max_linear_acc * dt)
        ang = step_toward(self.output[1], target[1], c.max_angular_acc * dt)
        self.output = (lin, ang)
        return self.output
