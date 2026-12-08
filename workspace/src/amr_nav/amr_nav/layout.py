"""창고 레이아웃 읽기: places.yaml (장소) + warehouse_layout.yaml (별칭, 경로 그래프, 운영 구역).

임무(10), 플릿(12), 에이전트(13)가 모두 이 모듈로 같은 기준을 쓴다. ROS 없이도 import 된다 (단위 테스트).
파일 위치 우선순위: 인자 > 환경 변수 AMR_PLACES, AMR_LAYOUT > 설치 경로(amr_bringup/config) > 소스 트리
"""
import math
import os
from dataclasses import dataclass, field

import yaml


@dataclass
class Place:
    name: str
    x: float
    y: float
    yaw: float = 0.0                  # rad
    floor: str = '1F'
    desc: str = ''
    aliases: list = field(default_factory=list)


@dataclass
class Edge:
    a: str
    b: str
    length: float
    zone: str = ''


def find_config(filename, env):
    if os.environ.get(env):
        return os.environ[env]
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('amr_bringup'), 'config', filename)
        if os.path.exists(p):
            return p
    except Exception:  # noqa: BLE001  (ROS 가 없는 환경)
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    for _ in range(6):
        for cand in (os.path.join(here, 'amr_bringup', 'config', filename),
                     os.path.join(here, 'src', 'amr_bringup', 'config', filename)):
            if os.path.exists(cand):
                return cand
        here = os.path.dirname(here)
    raise FileNotFoundError(f'{filename} 을 찾을 수 없다. {env} 환경 변수로 경로를 준다.')


def point_in_polygon(x, y, polygon):
    """레이 캐스팅 방식 다각형 내부 판정."""
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


class Layout:

    def __init__(self, places_data, layout_data):
        aliases = layout_data.get('aliases', {})
        self.places = {}
        merged = dict(places_data.get('places', {}))
        merged.update(layout_data.get('extra_places', {}))
        for name, p in merged.items():
            self.places[name] = Place(name, float(p['x']), float(p['y']), math.radians(float(p.get('yaw_deg', 0.0))),
                                      str(p.get('floor', '1F')), p.get('desc', ''), list(aliases.get(name, [])))
        self.nodes = dict(self.places)
        for name, p in layout_data.get('graph', {}).get('nodes', {}).items():
            self.nodes[name] = Place(name, float(p['x']), float(p['y']), 0.0, str(p.get('floor', '1F')))
        self.edges = []
        self.adj = {n: [] for n in self.nodes}
        for a, b, zone in layout_data.get('graph', {}).get('edges', []):
            pa, pb = self.nodes[a], self.nodes[b]
            length = 0.0 if pa.floor != pb.floor else math.hypot(pa.x - pb.x, pa.y - pb.y)
            e = Edge(a, b, length, zone or '')
            self.edges.append(e)
            self.adj[a].append(e)
            self.adj[b].append(Edge(b, a, length, zone or ''))
        self.zones = layout_data.get('zones', {})
        self.keepout_zones = layout_data.get('keepout_zones', {})
        self.speed_zones = layout_data.get('speed_zones', {})
        self.inspection_points = layout_data.get('inspection_points', {})

    @classmethod
    def load(cls, places_path=None, layout_path=None):
        with open(places_path or find_config('places.yaml', 'AMR_PLACES'), encoding='utf-8') as f:
            places = yaml.safe_load(f)
        with open(layout_path or find_config('warehouse_layout.yaml', 'AMR_LAYOUT'), encoding='utf-8') as f:
            layout = yaml.safe_load(f)
        return cls(places, layout)

    # ---------- 장소 ----------
    def resolve_place(self, text):
        """이름이나 별칭으로 장소 키를 찾는다. 공백·대소문자는 무시한다. 없으면 None."""
        key = str(text).replace(' ', '').lower()
        for name, p in self.places.items():
            if key == name.lower() or any(key == a.replace(' ', '').lower() for a in p.aliases):
                return name
        return None

    def nearest_node(self, x, y, floor='1F'):
        best, best_d = None, float('inf')
        for name, n in self.nodes.items():
            if n.floor == floor:
                d = math.hypot(n.x - x, n.y - y)
                if d < best_d:
                    best, best_d = name, d
        return best

    # ---------- 구역 ----------
    def zone_at(self, x, y):
        for name, z in self.zones.items():
            if point_in_polygon(x, y, z['polygon']):
                return name
        return None

    def keepout_at(self, x, y):
        for name, z in self.keepout_zones.items():
            if point_in_polygon(x, y, z['polygon']):
                return name
        return None

    def speed_limit_at(self, x, y):
        """그 위치의 최고 속도 비율(%). 감속 구역이 아니면 100."""
        limit = 100
        for z in self.speed_zones.values():
            if point_in_polygon(x, y, z['polygon']):
                limit = min(limit, int(z['limit']))
        return limit
