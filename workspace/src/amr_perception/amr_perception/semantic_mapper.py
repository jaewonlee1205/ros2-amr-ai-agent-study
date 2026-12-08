"""시맨틱 매퍼: 카메라 검출(방위각) + LiDAR 거리 → 지도 좌표의 물체 위치.

구독  color_target   amr_interfaces/ColorTarget   (color_detector 출력)
      scan           sensor_msgs/LaserScan
      TF             map ← base_scan ← camera
발행  semantic_objects   amr_interfaces/SemanticObjectArray (TRANSIENT_LOCAL)
      semantic_markers   visualization_msgs/MarkerArray (RViz 표시)
서비스 semantic_map/save   std_srvs/Trigger → save_path 에 YAML 저장
"""
import collections
import math
import os

import rclpy
import yaml
from amr_interfaces.msg import ColorTarget, SemanticObject, SemanticObjectArray
from geometry_msgs.msg import Point
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from amr_perception.odom_imu_compare import yaw_from_quaternion
from amr_perception.semantic_core import SemanticMap, locate_by_bearing

COLORS = {'red': (0.9, 0.1, 0.1), 'green': (0.1, 0.8, 0.2), 'blue': (0.1, 0.3, 0.9)}


class SemanticMapper(Node):

    def __init__(self):
        super().__init__('semantic_mapper')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('camera_frame', 'camera_rgb_frame')   # x 앞, y 왼쪽 인 카메라 프레임
        self.declare_parameter('association_radius', 0.6)
        self.declare_parameter('min_observations', 5)
        self.declare_parameter('max_range', 3.0)
        self.declare_parameter('max_time_diff', 0.06)   # 영상과 스캔의 최대 시각 차이 (s)
        self.declare_parameter('save_path', os.path.expanduser('~/maps/semantic_map.yaml'))
        self.smap = SemanticMap(self.get_parameter('association_radius').value,
                                self.get_parameter('min_observations').value)
        self.scans = collections.deque(maxlen=20)       # 최근 스캔 (시각이 가장 가까운 것을 고른다)
        self.pending = []                                 # 아직 같은 시각의 스캔이 오지 않은 검출
        self.cam_in_scan = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.obj_pub = self.create_publisher(SemanticObjectArray, 'semantic_objects', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'semantic_markers', latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(ColorTarget, 'color_target', self.on_target, 10)
        self.create_service(Trigger, 'semantic_map/save', self.on_save)
        # 발행 주기는 컴퓨터 시계 기준: 기록 데이터 재생이 끝나 /clock 이 멈춰도 계속 발행한다
        self.create_timer(1.0, self.publish_map, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.add_on_set_parameters_callback(self.on_params)
        self.get_logger().info('semantic_mapper 시작')

    def on_params(self, params):
        """실행 중 변경: min_observations 는 바로 확정 기준에, association_radius 는 이후 관측부터 반영."""
        for p in params:
            if p.name == 'min_observations':
                if p.value < 1:
                    return SetParametersResult(successful=False, reason='min_observations >= 1')
                self.smap.min_observations = p.value
            elif p.name == 'association_radius':
                if p.value <= 0.0:
                    return SetParametersResult(successful=False, reason='association_radius > 0')
                self.smap.radius = p.value
        return SetParametersResult(successful=True)

    def on_scan(self, msg):
        self.scans.append(msg)
        # 이 스캔보다 이전 시각의 검출을 처리한다. 영상이 스캔보다 먼저 도착하는 경우가 있어서다.
        t_scan = Time.from_msg(msg.header.stamp)
        ready = [m for m in self.pending if Time.from_msg(m.header.stamp) <= t_scan]
        self.pending = [m for m in self.pending if Time.from_msg(m.header.stamp) > t_scan]
        for m in ready:
            self.process(m)

    def camera_pose_in_scan(self):
        """카메라 프레임의 원점·방향을 스캔 프레임에서 (고정 변환이므로 한 번만 조회)."""
        if self.cam_in_scan is None:
            t = self.buffer.lookup_transform(self.scans[-1].header.frame_id,
                                             self.get_parameter('camera_frame').value, Time())
            q = t.transform.rotation
            self.cam_in_scan = (t.transform.translation.x, t.transform.translation.y,
                                yaw_from_quaternion(q.x, q.y, q.z, q.w))
        return self.cam_in_scan

    def on_target(self, msg: ColorTarget):
        self.pending.append(msg)
        if len(self.pending) > 50:          # 스캔이 오지 않으면 오래된 검출부터 버린다
            self.pending.pop(0)

    def process(self, msg: ColorTarget):
        t_img = Time.from_msg(msg.header.stamp)
        s = min(self.scans, key=lambda sc: abs((t_img - Time.from_msg(sc.header.stamp)).nanoseconds))
        dt = abs((t_img - Time.from_msg(s.header.stamp)).nanoseconds) * 1e-9
        if dt > self.get_parameter('max_time_diff').value:
            return                      # 영상과 스캔 시각이 너무 다르면 쓰지 않는다 (회전 중 방향 오차)
        try:
            cam = self.camera_pose_in_scan()
            p = locate_by_bearing(msg.bearing_rad, cam, s.ranges, s.angle_min, s.angle_increment,
                                  s.range_min, s.range_max)
            if p is None or math.hypot(*p) > self.get_parameter('max_range').value:
                return
            t = self.buffer.lookup_transform(self.get_parameter('map_frame').value,
                                             s.header.frame_id, Time.from_msg(s.header.stamp))
        except TransformException as e:
            self.get_logger().warn(f'TF 조회 실패: {e}', throttle_duration_sec=5.0)
            return
        q = t.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        mx = t.transform.translation.x + math.cos(yaw) * p[0] - math.sin(yaw) * p[1]
        my = t.transform.translation.y + math.sin(yaw) * p[0] + math.cos(yaw) * p[1]
        oid = self.smap.add(msg.color, mx, my)
        self.get_logger().debug(f'{oid}: ({mx:.2f}, {my:.2f})')

    def publish_map(self):
        objs = self.smap.confirmed()
        arr = SemanticObjectArray()
        arr.header.frame_id = self.get_parameter('map_frame').value
        arr.header.stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        for i, o in enumerate(objs):
            arr.objects.append(SemanticObject(id=o['id'], label=o['label'],
                                              position=Point(x=o['x'], y=o['y'], z=0.0),
                                              observations=o['observations'], spread_m=o['spread_m']))
            r, g, b = COLORS.get(o['label'], (0.8, 0.8, 0.8))
            m = Marker(header=arr.header, ns='objects', id=i, type=Marker.CYLINDER, action=Marker.ADD)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = o['x'], o['y'], 0.25
            m.scale.x = m.scale.y = 0.3
            m.scale.z = 0.5
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.8
            markers.markers.append(m)
            t = Marker(header=arr.header, ns='labels', id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = o['x'], o['y'], 0.7
            t.scale.z = 0.2
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"{o['id']} ({o['observations']})"
            markers.markers.append(t)
        self.obj_pub.publish(arr)
        self.marker_pub.publish(markers)

    def on_save(self, _req, res):
        path = os.path.expanduser(self.get_parameter('save_path').value)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        objs = self.smap.confirmed()
        with open(path, 'w') as f:
            yaml.safe_dump({'frame_id': self.get_parameter('map_frame').value, 'objects': objs}, f,
                           sort_keys=False, allow_unicode=True)
        res.success = True
        res.message = f'{len(objs)}개 물체를 {path} 에 저장'
        self.get_logger().info(res.message)
        return res


def main():
    rclpy.init()
    node = SemanticMapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
