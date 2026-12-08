"""조건 기반 경로 선택. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상).

Nav2 전역 플래너는 '코스트맵 위의 기하학적 최단 경로'를 찾는다. 창고 운영에서는 그보다 위 단계에서
'어느 통로로 갈 것인가'를 운영 규칙으로 먼저 정하는 경우가 많다.
  - 막힌 통로(팔레트 적치, 청소 중) 회피
  - 시간대 통제 구역 (예: 09~10시 B통로 피킹 작업)
  - 혼잡 구역 회피 (다른 로봇이 예약한 통로에 벌점)
  - 감속 구역은 거리가 아니라 시간으로 비용 계산
이 모듈은 레이아웃의 경로 그래프에서 위 조건을 반영한 경로를 고르고, 선택 이유를 함께 돌려준다.
선택된 노드 좌표는 Nav2 의 NavigateThroughPoses(경유점 주행)로 넘긴다.
"""
import heapq
from dataclasses import dataclass, field



@dataclass
class RouteConditions:
    blocked_edges: set = field(default_factory=set)     # {frozenset((a, b)), ...}
    closed_zones: set = field(default_factory=set)      # {'aisle_B', ...}
    zone_penalty: dict = field(default_factory=dict)    # {'aisle_A': 30.0}  초 단위 벌점
    nominal_speed: float = 0.2                          # m/s (Waffle 의 실제 평균 주행 속도)
    lift_time: float = 60.0                             # 엘리베이터 대기+이동 예상 시간(s)


@dataclass
class Route:
    nodes: list
    length: float
    est_time: float
    zones: list
    reason: str


def edge_key(a, b):
    return frozenset((a, b))


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 == 0:
        return ((px - ax) ** 2 + (py - ay) ** 2) ** 0.5
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return ((px - (ax + t * dx)) ** 2 + (py - (ay + t * dy)) ** 2) ** 0.5


def nearest_edge(layout, x, y, floor='1F', max_dist=1.0):
    """(x, y) 에서 가장 가까운 같은 층 간선 (a, b). max_dist 보다 멀면 None."""
    best, best_d = None, max_dist
    for e in layout.edges:
        a, b = layout.nodes[e.a], layout.nodes[e.b]
        if a.floor != floor or b.floor != floor:
            continue
        d = point_segment_distance(x, y, a.x, a.y, b.x, b.y)
        if d < best_d:
            best, best_d = (e.a, e.b), d
    return best


def split_avoid(avoid):
    """임무 계층의 회피 목록(구역 이름 str 또는 간선 frozenset) -> (closed_zones, blocked_edges)."""
    zones = {a for a in avoid if isinstance(a, str)}
    edges = {a for a in avoid if isinstance(a, frozenset)}
    return zones, edges


def zones_closed_at(schedule, hour):
    """schedule = {'aisle_B': [[9, 10], [14, 15]]} 형태의 시간대 통제 규칙에서 지금 닫힌 구역."""
    closed = set()
    for zone, windows in schedule.items():
        for start, end in windows:
            if start <= hour < end:
                closed.add(zone)
    return closed


def edge_time(layout, e, cond):
    a, b = layout.nodes[e.a], layout.nodes[e.b]
    if a.floor != b.floor:
        return cond.lift_time
    mx, my = (a.x + b.x) / 2, (a.y + b.y) / 2
    limit = layout.speed_limit_at(mx, my) / 100.0
    t = e.length / (cond.nominal_speed * max(limit, 0.1))
    if e.zone:
        t += cond.zone_penalty.get(e.zone, 0.0)
    return t


def plan_route(layout, start, goal, cond=None):
    """Dijkstra. 비용 = 예상 주행 시간(s). 경로가 없으면 None."""
    cond = cond or RouteConditions()
    if start not in layout.nodes or goal not in layout.nodes:
        raise KeyError(f'알 수 없는 노드: {start} 또는 {goal}')
    dist = {start: 0.0}
    prev = {}
    pq = [(0.0, start)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == goal:
            break
        if d > dist.get(u, float('inf')):
            continue
        for e in layout.adj[u]:
            if edge_key(e.a, e.b) in cond.blocked_edges:
                continue
            if e.zone and e.zone in cond.closed_zones:
                continue
            nd = d + edge_time(layout, e, cond)
            if nd < dist.get(e.b, float('inf')):
                dist[e.b] = nd
                prev[e.b] = (u, e)
                heapq.heappush(pq, (nd, e.b))
    if goal not in dist:
        return None
    nodes, zones, length = [goal], [], 0.0
    cur = goal
    while cur != start:
        u, e = prev[cur]
        nodes.append(u)
        length += e.length
        if e.zone and (not zones or zones[-1] != e.zone):
            zones.append(e.zone)
        cur = u
    nodes.reverse()
    zones.reverse()
    return Route(nodes, round(length, 2), round(dist[goal], 1), zones, '')


def plan_with_reason(layout, start, goal, cond):
    """조건 없는 기준 경로와 비교해 선택 이유를 붙인다. 관제 화면·에이전트 답변에 그대로 쓴다."""
    base = plan_route(layout, start, goal, RouteConditions(nominal_speed=cond.nominal_speed,
                                                           lift_time=cond.lift_time))
    route = plan_route(layout, start, goal, cond)
    if route is None:
        return None
    reasons = []
    if base and base.nodes != route.nodes:
        avoided = [z for z in base.zones if z not in route.zones]
        for z in avoided:
            if z in cond.closed_zones:
                reasons.append(f'{z} 통제 중')
            elif cond.zone_penalty.get(z):
                reasons.append(f'{z} 혼잡')
        if any(edge_key(base.nodes[i], base.nodes[i + 1]) in cond.blocked_edges
               for i in range(len(base.nodes) - 1)):
            reasons.append('기준 경로 일부 막힘')
        reasons.append(f'우회 (+{route.est_time - base.est_time:.0f}s)')
    route.reason = ', '.join(reasons) if reasons else '기준 경로'
    return route


def segment_blocked(grid, origin, resolution, a, b, threshold=99, margin=0.15):
    """코스트맵(OccupancyGrid 값 0~100, 행 0 = 지도 아래쪽)에서 a->b 선분이 막혔는가.

    Nav2 코스트맵을 OccupancyGrid 로 발행하면 inscribed(253) 는 99, lethal(254) 은 100 이 된다.
    경로 그래프의 간선은 통로 가운데를 지나므로 99 이상 칸에 닿으면 새로 생긴 장애물이다.
    양 끝 margin(m) 은 노드 근처라 빼고 본다. 반환: 막힌 첫 지점 (x, y) 또는 None.
    """
    (ax, ay), (bx, by) = a, b
    length = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
    if length <= 2 * margin:
        return None
    h, w = len(grid), len(grid[0])
    n = int(length / (resolution / 2)) + 1
    for i in range(n + 1):
        t = i / n
        d = t * length
        if d < margin or d > length - margin:
            continue
        x, y = ax + (bx - ax) * t, ay + (by - ay) * t
        col = int((x - origin[0]) / resolution)
        row = int((y - origin[1]) / resolution)
        if 0 <= row < h and 0 <= col < w and grid[row][col] >= threshold:
            return (round(x, 2), round(y, 2))
    return None


def first_blocked_edge(layout, nodes, grid, origin, resolution, threshold=99):
    """경로 노드 목록에서 코스트맵상 막힌 첫 간선 (a, b, 막힌 지점). 없으면 None."""
    for a, b in zip(nodes, nodes[1:]):
        na, nb = layout.nodes[a], layout.nodes[b]
        if na.floor != nb.floor:
            continue
        p = segment_blocked(grid, origin, resolution, (na.x, na.y), (nb.x, nb.y), threshold)
        if p is not None:
            return a, b, p
    return None
