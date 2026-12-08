"""임무 상태 기계. ROS 에 의존하지 않는 순수 클래스 (단위 테스트 대상).

임무 = 단계(step) 목록. 각 단계는 goto / inspect / wait / dock 중 하나이고 실패 시 정책을 가진다.
  on_fail: retry   -> retries 횟수만큼 재시도 후 skip 정책으로 넘어감
           reroute -> 막힌 간선(또는 구역)을 회피 목록에 넣고 다시 경로 계획 후 재시도
           skip    -> 기록만 남기고 다음 단계로
           abort   -> 임무 중단, 도크 복귀 시도
실패 원인별 예외 규칙 (현장 운영 규칙을 코드로 옮긴 것):
  LOC_LOST(위치 추정 실패) -> 정책과 무관하게 즉시 중단하고 사람 개입 요청. 재시도하면 엉뚱한 곳으로 달릴 수 있다
  ESTOP                    -> 즉시 중단
배터리 정책: 매 이동 단계 전에 '목표까지 + 목표에서 도크까지' 필요한 에너지 + 예비량을 계산해 부족하면 먼저 충전한다.
점검 결과(통로 폭 부족 등)는 실패가 아니라 "발견 사항(finding)" 이다. 임무는 계속하고 결과에 모아 보고한다.

실제 주행·점검은 hooks 객체가 맡는다. 덕분에 Nav2 없이 가짜 hooks 로 단위 테스트를 하고(10회차),
같은 코드를 Gazebo + Nav2 hooks 로 실행한다(10, 11회차). 플릿(12)의 모의 로봇도 같은 코드를 쓴다.
"""
import time
from dataclasses import dataclass, field
from typing import Protocol

import yaml

NON_RECOVERABLE = {"LOC_LOST", "ESTOP"}


@dataclass
class Outcome:
    ok: bool
    code: str = "OK"          # OK, BLOCKED, TIMEOUT, FAILED, LOC_LOST, ESTOP, NOT_FOUND
    detail: str = ""
    finding: dict = None      # 점검에서 발견한 것 (예: {"point": "aisle_B_mid", "status": "BLOCKED", "width": 0.42})


class MissionHooks(Protocol):
    """임무 실행기가 로봇에 시키는 일. Nav2 로 하든 모의 로봇으로 하든 이 이름·의미만 지키면 된다."""
    def navigate(self, target, avoid_zones): ...       # -> Outcome
    def inspect(self, point): ...                       # -> Outcome (finding 포함 가능)
    def wait(self, seconds): ...
    def dock_and_charge(self, target_level): ...        # -> Outcome. target_level 0~1
    def battery(self): ...                              # -> 0~1
    def current_place(self): ...                        # -> 가장 가까운 그래프 노드 이름
    def route_length(self, start, goal, avoid_zones): ...   # -> m
    def blocked_zone(self): ...      # 막힌 곳: 간선 frozenset((a, b)) 또는 구역 이름 str, 모르면 None


@dataclass
class Step:
    type: str
    target: str = ""
    name: str = ""
    point: str = ""
    seconds: float = 0.0
    on_fail: str = "retry"
    retries: int = 1


@dataclass
class MissionSpec:
    name: str
    steps: list
    reserve_battery: float = 0.2      # 도크 도착 시 남아 있어야 할 최소 배터리 (0~1)
    consumption_per_m: float = 0.005  # m 당 배터리 소모 (battery_sim drain_per_meter 0.5 % 와 같게. 실측으로 보정)
    idle_per_sec: float = 0.0005      # 시간당 소모 (battery_sim idle_drain_per_sec 0.05 %/s)
    speed: float = 0.2                # 소요 시간 추정용 평균 속도 (m/s)
    charge_to: float = 0.9
    dock_place: str = "dock_1"

    @classmethod
    def from_yaml(cls, text):
        d = yaml.safe_load(text)
        steps = []
        for i, s in enumerate(d["steps"]):
            st = Step(**{k: v for k, v in s.items() if k in Step.__dataclass_fields__})
            st.name = st.name or f"{i + 1}:{st.type}:{st.target or st.point or st.seconds}"
            steps.append(st)
        keys = {"reserve_battery", "consumption_per_m", "idle_per_sec", "speed", "charge_to", "dock_place"}
        return cls(name=d.get("name", "mission"), steps=steps, **{k: d[k] for k in keys if k in d})


@dataclass
class Event:
    t: float
    mission: str
    step_index: int
    step_name: str
    event: str
    detail: str = ""


@dataclass
class MissionResult:
    success: bool
    completed: int
    total: int
    failures: int
    recovered: int
    summary: str
    events: list = field(default_factory=list)
    findings: list = field(default_factory=list)


class MissionRunner:
    def __init__(self, spec, hooks, on_event=None, clock=time.time):
        self.spec, self.h = spec, hooks
        self.on_event = on_event
        self.clock = clock
        self.events = []
        self.avoid = set()
        self.findings = []
        self.cancel_requested = False

    def emit(self, idx, step, event, detail=""):
        e = Event(self.clock(), self.spec.name, idx, step.name if step else "-", event, detail)
        self.events.append(e)
        if self.on_event:
            self.on_event(e)

    # ---------- 배터리 ----------
    def battery_needed(self, target):
        """목표까지 + 목표에서 도크까지 거리의 소모량 + 그 시간 동안의 대기 소모 + 예비량."""
        here = self.h.current_place()
        d = self.h.route_length(here, target, self.avoid) + self.h.route_length(target, self.spec.dock_place, self.avoid)
        t = d / max(self.spec.speed, 0.05)
        return d * self.spec.consumption_per_m + t * self.spec.idle_per_sec + self.spec.reserve_battery

    def ensure_battery(self, idx, step):
        if not step.target or step.type == "dock":
            return Outcome(True)
        need, have = self.battery_needed(step.target), self.h.battery()
        if have >= need:
            return Outcome(True)
        self.emit(idx, step, "CHARGE", f"배터리 {have:.0%} < 필요 {need:.0%}, 충전 후 재개")
        out = self.h.dock_and_charge(self.spec.charge_to)
        self.emit(idx, step, "CHARGE_DONE" if out.ok else "CHARGE_FAILED", out.detail)
        return out

    # ---------- 단계 실행 ----------
    def run_step(self, step):
        if step.type == "goto":
            return self.h.navigate(step.target, self.avoid)
        if step.type == "inspect":
            if step.target:
                nav = self.h.navigate(step.target, self.avoid)
                if not nav.ok:
                    return nav
            return self.h.inspect(step.point)
        if step.type == "wait":
            self.h.wait(step.seconds)
            return Outcome(True)
        if step.type == "dock":
            return self.h.dock_and_charge(self.spec.charge_to)
        return Outcome(False, "FAILED", f"알 수 없는 단계 유형 {step.type}")

    def run(self):
        total, completed, failures, recovered = len(self.spec.steps), 0, 0, 0
        self.emit(-1, None, "MISSION_START", f"{total} steps")
        aborted = False
        for idx, step in enumerate(self.spec.steps):
            if self.cancel_requested:
                self.emit(idx, step, "CANCELLED")
                aborted = True
                break
            b = self.ensure_battery(idx, step)
            if not b.ok:
                self.emit(idx, step, "ABORT", "충전 실패")
                aborted = True
                break
            self.emit(idx, step, "START", step.target or step.point)
            attempts, rerouted = 0, False
            while True:
                out = self.run_step(step)
                if out.ok:
                    if attempts > 0 or rerouted:
                        recovered += 1
                    completed += 1
                    if out.finding:
                        self.findings.append(out.finding)
                        self.emit(idx, step, "FINDING", f"{out.finding.get('point', '')} {out.finding.get('status', '')}"
                                                        f" {out.finding.get('detail', '')}".strip())
                    self.emit(idx, step, "SUCCEEDED", out.detail)
                    break
                failures += 1
                self.emit(idx, step, "FAILED", f"{out.code} {out.detail}".strip())
                if out.code in NON_RECOVERABLE:
                    self.emit(idx, step, "ABORT", f"{out.code}: 사람 개입 필요")
                    aborted = True
                    break
                if step.on_fail == "reroute" and not rerouted and out.code == "BLOCKED":
                    spot = self.h.blocked_zone()
                    if spot:
                        self.avoid.add(spot)
                        rerouted = True
                        name = "-".join(sorted(spot)) if isinstance(spot, frozenset) else spot
                        self.emit(idx, step, "REROUTE", f"{name} 회피")
                        continue
                if step.on_fail in ("retry", "reroute") and attempts < step.retries:
                    attempts += 1
                    self.emit(idx, step, "RETRY", f"{attempts}/{step.retries}")
                    continue
                if step.on_fail == "abort":
                    self.emit(idx, step, "ABORT", "정책에 따라 중단")
                    aborted = True
                else:
                    self.emit(idx, step, "SKIPPED")
                break
            if aborted:
                break
        if aborted and not self.cancel_requested:
            # 중단 시 도크 복귀 시도. 위치 추정 실패 상태에서는 이동하지 않는다
            last = self.events[-1].detail if self.events else ""
            if not any(code in last for code in NON_RECOVERABLE):
                self.emit(-1, None, "RETURN_TO_DOCK")
                self.h.navigate(self.spec.dock_place, self.avoid)
        success = not aborted and completed == total
        issues = [f for f in self.findings if f.get("status") != "OK"]
        summary = (f"{completed}/{total} 완료, 실패 {failures}회, 복구 {recovered}회, 발견 {len(issues)}건"
                   + (", 중단" if aborted else ""))
        self.emit(-1, None, "MISSION_END", summary)
        return MissionResult(success, completed, total, failures, recovered, summary, self.events, self.findings)
