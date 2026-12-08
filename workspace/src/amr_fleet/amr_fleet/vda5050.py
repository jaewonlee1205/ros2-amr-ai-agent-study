"""경량 Fleet 작업 -> VDA 5050 order 메시지 변환 예시 (읽기 자료).

VDA 5050 은 마스터 관제(Fleet Manager)와 AGV/AMR 사이의 MQTT 통신 표준이다.
  토픽: <interfaceName>/<majorVersion>/<manufacturer>/<serialNumber>/<topic>
        topic = order, instantActions, state, connection, factsheet, visualization
  order: nodes(정지점)와 edges(구간)의 교대 목록. released=True 인 부분까지만 로봇이 주행한다(base),
         released=False 부분은 미리 알려주는 예정 경로(horizon). 교통 제어는 base 를 조금씩 늘리는 방식으로 한다.
이 모듈은 우리 경로 그래프의 노드 목록을 order JSON 으로 바꿔 구조를 비교해 보기 위한 것이다.
필드는 VDA 5050 2.x 기준이며 3.0 에서도 order 의 nodes/edges 구조는 같다. 실제 연동 시에는 사용하는 버전의
공식 JSON 스키마로 검증해야 한다. Fleet 엔진의 외부 로봇 "구간(segment)" 이 released base 에 해당한다.

ros2 run amr_fleet vda5050_demo
"""
from __future__ import annotations

import json
from datetime import datetime, timezone

from amr_nav.layout import Layout


def to_order(layout: Layout, route_nodes: list, order_id: str, serial: str, header_id: int = 1,
             released_until: int | None = None, manufacturer: str = "edu", version: str = "2.0.0") -> dict:
    """released_until: 몇 번째 노드까지 base(주행 허가)로 보낼지. None 이면 전부."""
    n = len(route_nodes)
    rel = n if released_until is None else max(1, min(n, released_until))
    nodes, edges = [], []
    for i, name in enumerate(route_nodes):
        p = layout.nodes[name]
        nodes.append({"nodeId": name, "sequenceId": 2 * i, "released": i < rel,
                      "nodePosition": {"x": p.x, "y": p.y, "mapId": p.floor, "allowedDeviationXY": 0.3},
                      "actions": []})
        if i < n - 1:
            nxt = route_nodes[i + 1]
            edges.append({"edgeId": f"{name}-{nxt}", "sequenceId": 2 * i + 1, "released": i + 1 < rel,
                          "startNodeId": name, "endNodeId": nxt, "actions": []})
    return {"headerId": header_id, "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "version": version, "manufacturer": manufacturer, "serialNumber": serial,
            "orderId": order_id, "orderUpdateId": 0, "nodes": nodes, "edges": edges}


def main():
    from amr_nav.route_core import plan_route

    L = Layout.load()
    r = plan_route(L, "dock_1", "aisle_A_east")
    print(json.dumps(to_order(L, r.nodes, "T0001", "robot1", released_until=3), indent=2, ensure_ascii=False))
