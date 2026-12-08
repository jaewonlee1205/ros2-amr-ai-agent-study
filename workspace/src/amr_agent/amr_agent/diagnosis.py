"""로봇 장애 진단 규칙 (ROS 비의존).

운영 담당자의 질문 "2호기 왜 멈췄어?"에 답하려면 상태·이벤트·구역 정보를 엮어 봐야 한다.
LLM 에게 원시 로그를 통째로 주면 추측이 섞이므로, 먼저 규칙으로 '근거가 있는 후보 원인'을 뽑고
LLM 은 그 결과를 사람이 읽기 좋게 설명하는 역할만 맡긴다 (근거 없는 원인을 만들지 못하게 하는 구조).
"""
from __future__ import annotations


def _robot(snapshot: dict, robot_id: str) -> dict | None:
    for r in snapshot["robots"]:
        if r["robot_id"] == robot_id:
            return r
    return None


def diagnose(snapshot: dict, events: list, robot_id: str) -> dict:
    r = _robot(snapshot, robot_id)
    if r is None:
        return {"robot_id": robot_id, "findings": [{"severity": "ERROR", "cause": "알 수 없는 로봇",
                                                    "evidence": "", "action": "로봇 ID 확인"}]}
    robots = {x["robot_id"]: x for x in snapshot["robots"]}
    ev = [e for e in events if robot_id in e["robot"].split(",")]
    f = []

    def add(sev, cause, evidence, action):
        f.append({"severity": sev, "cause": cause, "evidence": evidence, "action": action})

    if r["state"] == "OFFLINE":
        last = next((e for e in reversed(ev) if e["type"] == "ROBOT_OFFLINE"), None)
        add("ERROR", "통신 두절 (하트비트 없음)", f"{last['t']}s {last['detail']}" if last else r["detail"],
            "현장 확인: 전원·무선 AP 신호. 마지막 위치가 구역 안이면 그 구역은 운영자가 해제할 때까지 막혀 있음"
            + (f" (점유 {', '.join(r['held_zones'])})" if r.get("held_zones") else ""))
    if "DRIVE_STUCK" in r["errors"]:
        add("ERROR", "주행 불가 (바퀴 끼임·구동부 이상)", "errors=DRIVE_STUCK",
            "현장 확인 후 수동 이동. 작업은 취소 후 재할당 권장")
    if "NO_ROUTE" in r["errors"] or any(e["type"] == "NO_ROUTE" for e in ev[-5:]):
        add("ERROR", "목표까지 경로 없음", f"막힌 통로 {snapshot.get('blocked_edges', [])}",
            "막힌 통로 해제 또는 목표 변경")
    if r["state"] == "WAITING":
        zone = next((z for z, v in snapshot.get("zones", {}).items() if robot_id in v["queue"]), None)
        if zone:
            holders = snapshot["zones"][zone]["holders"]
            hold_info = ", ".join(f"{h}({robots[h]['state']})" for h in holders if h in robots)
            sev = "WARN"
            action = "점유 로봇이 통과하면 자동 진행"
            if any(robots.get(h, {}).get("state") in ("OFFLINE", "ERROR") for h in holders):
                sev, action = "ERROR", ("점유 로봇이 오프라인/오류 상태라 자동으로 풀리지 않음. 현장에서 그 로봇을 확인·이동한 뒤 "
                                        "운영자가 구역 해제(release_zone)")
            add(sev, f"{zone} 진입 대기", f"점유: {hold_info or '없음'}", action)
        elif "엘리베이터" in r["detail"]:
            el = snapshot.get("elevator", {})
            add("WARN", "엘리베이터 대기", f"엘리베이터 {el.get('floor')} {el.get('state')}, 대기열 {el.get('queue')}",
                "엘리베이터 상태 확인")
    long_waits = [e for e in ev if e["type"] == "ZONE_WAIT_LONG"]
    if long_waits:
        add("WARN", "장시간 구역 대기 발생", long_waits[-1]["detail"], "교통 혼잡 구간 작업 배분 조정")
    if any(e["type"] == "DEADLOCK" for e in ev):
        add("ERROR", "구역 교착", next(e["detail"] for e in reversed(ev) if e["type"] == "DEADLOCK"),
            "한 대를 후진·대기 지점으로 보내고 구역 예약 순서 규칙 점검")
    seg_fail = [e for e in ev if e["type"] == "SEGMENT_FAILED"]
    if seg_fail:
        add("WARN", "Nav2 주행 실패 (구간)", f"{len(seg_fail)}회, 최근: {seg_fail[-1]['detail']}",
            "실패한 간선은 막힘으로 등록되어 다른 로봇도 피한다. 현장 장애물·위치 추정 상태 확인 후 unblock")
    reroutes = [e for e in ev if e["type"] == "REROUTE"]
    if reroutes:
        add("INFO", "통로 막힘으로 우회", f"{len(reroutes)}회, 최근: {reroutes[-1]['detail']}",
            "막힌 통로 현장 정리")
    if r["battery"] < 0.25:
        add("WARN", "배터리 부족", f"{r['battery']:.0%}", "충전 작업 확인")
    if r["state"] == "CHARGING":
        add("INFO", "충전 중", f"{r['battery']:.0%}", "충전 완료 후 작업 가능")
    if not f:
        add("INFO", "이상 없음", f"상태 {r['state']}, {r['detail']}", "")
    return {"robot_id": robot_id, "state": r["state"], "detail": r["detail"], "findings": f}
