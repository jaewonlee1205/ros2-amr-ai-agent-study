"""인식 결과 -> 운영 판단. ROS 에 의존하지 않는 순수 함수와 클래스 (단위 테스트 대상).

카메라·LiDAR 가 통로 위 물체(팔레트, 박스, 사람)를 지도에 올리면, 그 물체가 어느 경로 간선을 막는지 계산해
Fleet Manager 에 '통로 막힘'으로 알린다. 그러면 그 통로를 지나려던 모든 로봇이 미리 우회한다.
(로봇 한 대가 막혀서 알게 되는 것보다 빠르다: 인식 -> 판단 -> 실행이 플릿 단위로 연결되는 구조)
"""
from __future__ import annotations

from amr_nav.route_core import point_segment_distance

BLOCKING_LABELS = {"red"}       # 이 과정의 시맨틱 지도 라벨은 색이다. YOLO 를 쓰면 pallet, box, person 등


def blocking_edge(layout, x: float, y: float, max_dist: float = 0.45) -> tuple | None:
    """(x, y) 물체가 막는 1층 간선 (a, b). 노드 근처(0.5m 이내)는 교차점이라 제외하지 않고 가장 가까운 간선을 고른다."""
    best, best_d = None, max_dist
    for e in layout.edges:
        a, b = layout.nodes[e.a], layout.nodes[e.b]
        if a.floor != "1F" or b.floor != "1F":
            continue
        d = point_segment_distance(x, y, a.x, a.y, b.x, b.y)
        if d < best_d:
            best, best_d = (e.a, e.b), d
    return best


class ObstacleTracker:
    """물체 관측 -> 간선 막힘/해제 이벤트. 해제는 clear_after 초 동안 관측이 없을 때."""

    def __init__(self, layout, clear_after: float = 20.0, labels=BLOCKING_LABELS):
        self.layout, self.clear_after, self.labels = layout, clear_after, set(labels)
        self.blocked: dict = {}       # (a, b) -> 마지막 관측 시각

    def update(self, objects: list, now: float) -> list:
        """objects = [(label, x, y, last_seen)]. 반환: [("block"|"unblock", "a-b", 근거)]"""
        actions = []
        for label, x, y, seen in objects:
            if label not in self.labels:
                continue
            e = blocking_edge(self.layout, x, y)
            if e is None:
                continue
            if e not in self.blocked:
                actions.append(("block", f"{e[0]}-{e[1]}", f"{label} @({x:.1f},{y:.1f})"))
            self.blocked[e] = max(self.blocked.get(e, 0.0), seen)
        for e, seen in list(self.blocked.items()):
            if now - seen > self.clear_after:
                del self.blocked[e]
                actions.append(("unblock", f"{e[0]}-{e[1]}", f"{self.clear_after:.0f}s 미관측"))
        return actions
