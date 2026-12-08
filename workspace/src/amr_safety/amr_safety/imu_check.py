"""IMU 정지 점검 노드 (장착 방향, 자이로 바이어스, 공분산). 로봇을 멈춘 상태에서 실행하면 duration 동안 샘플을 모아 리포트를 출력하고 종료한다.

실행:
  ros2 run amr_safety imu_check --ros-args -p duration:=10.0
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from amr_safety.imu_core import ImuSample, check_stationary


class ImuCheck(Node):
    def __init__(self):
        super().__init__("imu_check")
        self.declare_parameter("topic", "imu")
        self.declare_parameter("duration", 10.0)
        self.samples, self.last = [], None
        self.duration = float(self.get_parameter("duration").value)
        self.start = None
        self.done = False
        self.create_subscription(Imu, self.get_parameter("topic").value, self.on_imu, qos_profile_sensor_data)
        self.get_logger().info(f"{self.duration:.0f}초 동안 로봇을 움직이지 마세요. 샘플 수집 중...")

    def on_imu(self, m: Imu):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            self.start = now
        self.samples.append(ImuSample(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
                                      m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
        self.last = m
        if now - self.start >= self.duration and not self.done:
            self.done = True
            r = check_stationary(self.samples, list(m.orientation_covariance),
                                 list(m.angular_velocity_covariance), list(m.linear_acceleration_covariance))
            print("\n===== IMU 정지 점검 결과 =====")
            print(f"프레임           : {m.header.frame_id}")
            print(f"샘플 수          : {r.n} ({r.n / self.duration:.0f} Hz)")
            print(f"가속도 크기      : {r.accel_norm:.3f} m/s^2, 중력 축 {r.gravity_axis}")
            print(f"자이로 z 바이어스: {r.gyro_bias_z:.5f} rad/s (분당 {r.yaw_drift_deg_per_min:.2f} deg)")
            print(f"장착 방향        : {'정상' if r.mounting_ok else '확인 필요'}")
            print(f"공분산           : {'정상' if r.covariance_ok else '확인 필요'}")
            for line in r.messages:
                print(f"  - {line}")


def main():
    rclpy.init()
    node = ImuCheck()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
