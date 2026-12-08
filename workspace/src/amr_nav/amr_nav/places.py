"""장소 정의 파일(places.yaml) 읽기와 자세 변환. ROS 메시지 생성 외에는 순수 함수."""
import math
import os

import yaml


def default_places_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('amr_bringup'), 'config', 'places.yaml')


def load_places(path=None):
    """{이름: {'x', 'y', 'yaw' (rad), 'desc'}} 를 돌려준다."""
    path = os.path.expanduser(path or default_places_path())
    with open(path) as f:
        data = yaml.safe_load(f)
    out = {}
    for name, p in data['places'].items():
        out[name] = {'x': float(p['x']), 'y': float(p['y']),
                     'yaw': math.radians(float(p.get('yaw_deg', 0.0))), 'desc': p.get('desc', '')}
    return out


def yaw_to_quaternion(yaw):
    """z 축 회전 yaw (rad) → (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def to_pose_stamped(place, frame_id, stamp):
    from geometry_msgs.msg import PoseStamped
    ps = PoseStamped()
    ps.header.frame_id = frame_id
    ps.header.stamp = stamp
    ps.pose.position.x = place['x']
    ps.pose.position.y = place['y']
    q = yaw_to_quaternion(place['yaw'])
    ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
    return ps


def path_length(points):
    """[(x, y), ...] 의 길이 (m)."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
