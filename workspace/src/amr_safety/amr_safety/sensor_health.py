"""센서 상태 감시 노드.

설정 파일(sensor_health.yaml)에 적은 토픽들의 주기·신선도·지연·품질을 감시해
diagnostic_msgs/DiagnosticArray 를 /diagnostics 로, 전체 판정을 sensors_ok (std_msgs/Bool) 로 발행한다.
rqt_robot_monitor, 임무 관리자(10), 장애 진단 에이전트(13)가 이 결과를 읽는다.

ros2 run amr_safety sensor_health --ros-args -p use_sim_time:=true \
  -p config_file:=$(ros2 pkg prefix amr_bringup)/share/amr_bringup/config/sensor_health.yaml

시계를 두 개 쓴다.
  주기·신선도: 벽시계(STEADY). 시뮬레이션이 멈추면 ROS 시계(/clock)도 멈추므로, ROS 시계로 재면 끊김을 못 잡는다.
  지연      : ROS 시계 - header.stamp. 센서 시각과 시스템 시각이 어긋났는지 본다.
"""
import math

import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Bool

from amr_safety import health_core as hc

TYPES = {'scan': LaserScan, 'imu': Imu, 'odom': Odometry, 'image': Image, 'camera_info': CameraInfo}


class SensorHealth(Node):

    def __init__(self):
        super().__init__('sensor_health')
        self.declare_parameter('config_file', '')
        self.declare_parameter('hardware_id', 'robot')
        self.declare_parameter('print_table', True)
        path = self.get_parameter('config_file').value
        if not path:
            raise RuntimeError('config_file 파라미터가 필요하다')
        with open(path, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        self.hw = self.get_parameter('hardware_id').value
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.specs, self.stats = {}, {}
        for name, c in cfg['topics'].items():
            self.specs[name] = hc.TopicSpec(name=name, expected_hz=float(c['expected_hz']),
                                            max_age=float(c.get('max_age', 1.0)),
                                            max_latency=float(c.get('max_latency', 0.2)),
                                            min_valid_ratio=float(c.get('min_valid_ratio', 0.0)))
            self.stats[name] = hc.TopicStats()
            # 기본 인자 n=name, k=... 로 람다가 반복마다 다른 값을 잡게 한다 (흔한 실수)
            self.create_subscription(TYPES[c['type']], c['topic'],
                                     lambda m, n=name, k=c['type']: self.on_msg(n, k, m), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.ok_pub = self.create_publisher(Bool, 'sensors_ok', latched)
        self.create_timer(1.0, self.report, clock=self.steady)
        self.get_logger().info(f'감시 대상 {len(self.specs)}개: {", ".join(self.specs)}')

    def on_msg(self, name, kind, msg):
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        st = msg.header.stamp
        stamp = st.sec + st.nanosec * 1e-9
        latency = now_ros - stamp if stamp > 0 else None
        quality = None
        if kind == 'scan' and len(msg.ranges) > 0:
            valid = sum(1 for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max)
            quality = valid / len(msg.ranges)
        self.stats[name].add(self.steady.now().nanoseconds * 1e-9, latency, quality)

    def report(self):
        now = self.steady.now().nanoseconds * 1e-9
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        levels, cells = [], []
        for name, spec in self.specs.items():
            level, text, values = hc.evaluate(spec, self.stats[name], now)
            levels.append(level)
            st = DiagnosticStatus(level=bytes([level]), name=f'sensors/{name}', message=text,
                                  hardware_id=self.hw)
            st.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
            arr.status.append(st)
            cells.append(f'{name}:{hc.LEVEL_NAME[level]}({values["hz"]}Hz)')
        self.diag_pub.publish(arr)
        self.ok_pub.publish(Bool(data=hc.summarize(levels) < hc.ERROR))
        if self.get_parameter('print_table').value:
            self.get_logger().info(' | '.join(cells))


def main():
    rclpy.init()
    node = SensorHealth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
