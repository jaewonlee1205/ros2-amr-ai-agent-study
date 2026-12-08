"""위치 추정 감시 노드.

구독  amcl_pose  geometry_msgs/PoseWithCovarianceStamped  (TRANSIENT_LOCAL)
      scan       sensor_msgs/LaserScan
      map        nav_msgs/OccupancyGrid (TRANSIENT_LOCAL)
조회  TF map -> odom (보정 점프), map -> 스캔 프레임 (스캔 정합률)
발행  localization/status  std_msgs/String   OK, DEGRADED, LOST
      localization_ok      std_msgs/Bool     (TRANSIENT_LOCAL. 관제·기록용. 임무 관리자(10)는 localization/status 를 구독)
      /diagnostics         localization 항목

ros2 run amr_nav loc_monitor --ros-args -p use_sim_time:=true
ros2 run amr_nav loc_monitor --ros-args -p use_sim_time:=true -p auto_recover:=true

자동 전역 재위치 추정(auto_recover)은 같은 모양 랙이 반복되는 창고에서 엉뚱한 곳으로 수렴할 수 있다.
운영 환경에서는 자동 복구보다 "정지 + 관제 알림 + 사람이 초기 위치 지정" 이 기본인 경우가 많다.
"""
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from amr_nav import loc_core as lc

LEVEL = {lc.OK: 0, lc.DEGRADED: 1, lc.LOST: 2}


class LocMonitor(Node):

    def __init__(self):
        super().__init__('loc_monitor')
        self.declare_parameter('auto_recover', False)
        self.declare_parameter('lost_hold_sec', 5.0)
        self.th = lc.LocThresholds()
        self.tracker = lc.CorrectionTracker(self.th)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, spin_thread=True)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, latched)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, 'localization/status', 10)
        self.ok_pub = self.create_publisher(Bool, 'localization_ok', latched)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.reinit = self.create_client(Empty, 'reinitialize_global_localization')
        self.cov = None
        self.match = None
        self.dist = None
        self.state, self.text = lc.LOST, '대기 (amcl_pose 없음)'
        self.lost_since = None
        self.corr = {}
        self.create_timer(1.0, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        self.cov = list(msg.pose.covariance)

    def on_map(self, msg):
        info = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)[::-1]   # 행 0 = 위쪽
        self.dist = lc.distance_field(grid >= 65, info.resolution)
        self.map_meta = ((info.origin.position.x, info.origin.position.y), info.resolution)
        self.get_logger().info(f'지도 수신 {info.width}x{info.height}, 해상도 {info.resolution} m')

    def on_scan(self, msg):
        if self.dist is None:
            return
        try:
            t = self.buffer.lookup_transform('map', msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                             timeout=Duration(seconds=0.1))
        except TransformException:
            return
        r = t.transform.rotation
        pose = (t.transform.translation.x, t.transform.translation.y, lc.yaw_from_quat(r.x, r.y, r.z, r.w))
        pts = lc.scan_points_in_map(msg.ranges, msg.angle_min, msg.angle_increment, pose)
        origin, res = self.map_meta
        m = lc.match_ratio(pts, self.dist, origin, res, self.th.match_tol)
        if m is not None:
            self.match = m if self.match is None else 0.7 * self.match + 0.3 * m    # 한두 장의 흔들림은 무시

    def tick(self):
        try:
            tf = self.buffer.lookup_transform('map', 'odom', Time())
            t = tf.transform
            yaw = lc.yaw_from_quat(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
            self.corr = self.tracker.update(t.translation.x, t.translation.y, yaw, self.now())
            if self.corr['jump']:
                self.get_logger().warn(f'map->odom 보정 점프 {self.corr["dxy"]:.2f} m / {self.corr["dyaw"]:.2f} rad')
        except TransformException:
            self.corr = {}
        if self.cov is not None:
            state, text = lc.judge(self.cov, self.th, self.match)
        elif not self.corr:
            state, text = lc.LOST, 'map->odom 변환 없음 (AMCL 미동작 또는 초기 위치 미설정)'
        else:
            state, text = lc.DEGRADED, 'amcl_pose 대기'
        if state != self.state:
            log = self.get_logger().info if state == lc.OK else self.get_logger().warn
            log(f'위치 추정 {self.state} -> {state}: {text}')
        self.state, self.text = state, text
        self.status_pub.publish(String(data=state))
        self.ok_pub.publish(Bool(data=state != lc.LOST))
        st = DiagnosticStatus(level=bytes([LEVEL[state]]), name='localization', message=text,
                              hardware_id=self.get_namespace())
        vals = dict(self.corr)
        if self.match is not None:
            vals['match_ratio'] = round(self.match, 3)
        st.values = [KeyValue(key=k, value=str(v)) for k, v in vals.items()]
        arr = DiagnosticArray(status=[st])
        arr.header.stamp = self.get_clock().now().to_msg()
        self.diag_pub.publish(arr)
        if state == lc.LOST:
            self.lost_since = self.lost_since or self.now()
            if (self.get_parameter('auto_recover').value and self.reinit.service_is_ready()
                    and self.now() - self.lost_since > self.get_parameter('lost_hold_sec').value):
                self.get_logger().error('LOST 지속: 전역 재위치 추정 요청. 로봇을 천천히 회전시켜 수렴을 돕는다')
                self.reinit.call_async(Empty.Request())
                self.lost_since = None
        else:
            self.lost_since = None


def main():
    rclpy.init()
    node = LocMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
