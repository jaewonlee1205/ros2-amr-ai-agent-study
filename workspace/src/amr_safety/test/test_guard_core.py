from amr_safety.guard_core import GuardConfig, VelocityGuard


def test_acceleration_limit_then_speed_limit():
    g = VelocityGuard(GuardConfig(max_linear=0.26, max_linear_acc=0.5))
    g.on_command(1.0, 0.0, now=0.0)
    lin, _ = g.update(0.05, 0.05)
    assert abs(lin - 0.025) < 1e-9                  # 0.5 m/s^2 x 0.05 s
    t = 0.05
    for _ in range(40):
        t += 0.05
        g.on_command(1.0, 0.0, now=t)
        lin, _ = g.update(t, 0.05)
    assert abs(lin - 0.26) < 1e-9 and g.reason == '속도 제한 적용'


def test_watchdog_stops_when_commands_stop():
    g = VelocityGuard(GuardConfig(timeout=0.5, max_linear_acc=10.0))
    g.on_command(0.2, 0.0, now=0.0)
    assert g.update(0.1, 0.1)[0] > 0
    assert g.update(1.0, 0.1)[0] == 0.0 and g.reason == '명령 시간 초과'


def test_estop_is_immediate_and_overrides():
    g = VelocityGuard(GuardConfig(max_linear_acc=0.1))
    g.output = (0.25, 0.5)                          # 달리는 중
    g.on_command(0.25, 0.0, now=0.0)
    g.set_estop(True)
    assert g.update(0.05, 0.05) == (0.0, 0.0) and g.reason == '비상 정지'
    g.on_command(0.25, 0.0, now=0.1)
    assert g.update(0.1, 0.05) == (0.0, 0.0)        # 비상 정지 중에는 명령을 무시


def test_speed_scale():
    g = VelocityGuard(GuardConfig(max_linear=0.25, max_linear_acc=100.0))
    g.speed_scale = 0.4
    g.on_command(0.25, 0.0, now=0.0)
    assert abs(g.update(0.0, 0.05)[0] - 0.1) < 1e-9
