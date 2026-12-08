"""IMU 정지 상태 점검 계산. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상).

현장에서 IMU 관련 장애의 대부분은 세 가지다.
  1. 장착 방향 오류: URDF(TF)의 imu_link 방향과 실제 장착이 다름 -> 회전 방향이 반대로 적분됨
  2. 자이로 바이어스: 정지해 있어도 각속도가 0이 아님 -> yaw 가 계속 흘러감(drift)
  3. 공분산 미설정: covariance 가 전부 0 -> EKF가 IMU를 '완벽한 센서'로 믿어 버림
REP-145: 정지 상태 IMU 는 중력 반작용으로 z 축 가속도 약 +9.81 m/s^2 를 낸다 (z 축이 위를 향할 때).
"""
import math
from dataclasses import dataclass

G = 9.80665


@dataclass
class ImuSample:
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float


@dataclass
class ImuReport:
    n: int
    gyro_bias_z: float          # rad/s
    yaw_drift_deg_per_min: float
    accel_norm: float
    gravity_axis: str           # +z, -z, +x ... 중력이 실린 축
    mounting_ok: bool
    covariance_ok: bool
    messages: list


def mean(v):
    return sum(v) / len(v) if v else 0.0


def check_stationary(samples, orientation_cov=None, angular_vel_cov=None, linear_acc_cov=None, bias_warn=0.005):
    """로봇이 멈춰 있는 동안 모은 샘플로 장착·바이어스·공분산을 점검한다."""
    msgs = []
    ax = mean([s.ax for s in samples])
    ay = mean([s.ay for s in samples])
    az = mean([s.az for s in samples])
    gz = mean([s.gz for s in samples])
    norm = math.sqrt(ax * ax + ay * ay + az * az)

    axes = {"+x": ax, "-x": -ax, "+y": ay, "-y": -ay, "+z": az, "-z": -az}
    gravity_axis = max(axes, key=axes.get)
    mounting_ok = gravity_axis == "+z"
    if abs(norm - G) > 0.5:
        msgs.append(f"가속도 크기 {norm:.2f} m/s^2 (기대 {G:.2f}). 단위(g vs m/s^2) 또는 정지 여부 확인")
    if not mounting_ok:
        msgs.append(f"중력이 {gravity_axis} 축에 실림. imu_link TF 방향 또는 드라이버 축 설정 확인")

    drift = math.degrees(gz) * 60.0
    if abs(gz) > bias_warn:
        msgs.append(f"자이로 z 바이어스 {gz:.4f} rad/s -> 분당 {drift:.1f}도 흐름. 정지 보정 또는 EKF 바이어스 추정 필요")

    def cov_valid(c):
        # 대각 성분이 모두 0이면 '정보 없음'이 아니라 '완벽하다'는 뜻이 되어 위험하다.
        # 첫 원소가 -1 이면 REP-145 상 '해당 값 제공 안 함' 표시이므로 정상으로 본다.
        if c is None:
            return True
        if len(c) >= 1 and c[0] == -1:
            return True
        return any(abs(c[i]) > 0 for i in (0, 4, 8))

    covariance_ok = all(cov_valid(c) for c in (orientation_cov, angular_vel_cov, linear_acc_cov))
    if not covariance_ok:
        msgs.append("공분산 대각 성분이 0. 드라이버 파라미터나 EKF 설정에서 분산 값을 넣어야 함")

    if not msgs:
        msgs.append("정상")
    return ImuReport(len(samples), gz, drift, norm, gravity_axis, mounting_ok, covariance_ok, msgs)
