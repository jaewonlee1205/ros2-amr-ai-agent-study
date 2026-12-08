"""주행 벤치마크 집계. ROS 에 의존하지 않는 순수 함수 (단위 테스트 대상).

KPI
  주행 성공률 = 성공한 목표 수 / 보낸 목표 수
  경로 효율   = 기준 최단 거리 / 실제 이동 거리   (1 에 가까울수록 돌아가지 않고 갔다)
                기준 최단 거리는 출발 직전 전역 계획기가 낸 경로 길이, 실제 이동 거리는 Ground Truth 누적 거리
같은 경로·같은 조건에서 설정 하나만 바꿔 label 별로 비교한다.
"""
import math
import statistics


def percentile(values, q):
    """q 분위수 (0~100). 값이 없으면 nan."""
    v = sorted(x for x in values if x is not None and math.isfinite(x))
    if not v:
        return float('nan')
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def efficiency(planned, traveled):
    if planned is None or traveled is None or traveled < 0.05 or not math.isfinite(planned):
        return float('nan')
    return planned / traveled


def summarize(rows):
    """rows: [{'label', 'result', 'time_s', 'planned_m', 'traveled_m', 'recoveries'}, ...] -> {label: 요약}."""
    out = {}
    for label in sorted({r['label'] for r in rows}):
        rs = [r for r in rows if r['label'] == label]
        ok = [r for r in rs if r['result'] == 'SUCCEEDED']
        effs = [efficiency(float(r['planned_m']), float(r['traveled_m'])) for r in ok]
        effs = [e for e in effs if math.isfinite(e)]
        times = [float(r['time_s']) for r in ok]
        out[label] = {
            'goals': len(rs),
            'success_rate': round(len(ok) / len(rs), 3) if rs else float('nan'),
            'path_efficiency': round(statistics.mean(effs), 3) if effs else float('nan'),
            'time_p50_s': round(percentile(times, 50), 1),
            'time_p90_s': round(percentile(times, 90), 1),
            'recoveries_per_goal': round(sum(int(r['recoveries']) for r in rs) / len(rs), 2) if rs else 0.0,
            'failures': sorted({r.get('error', '') or r['result'] for r in rs if r['result'] != 'SUCCEEDED'}),
        }
    return out


def to_markdown(summary):
    head = '| 조건 | 목표 수 | 주행 성공률 | 경로 효율 | 소요 시간 p50 (s) | p90 (s) | 목표당 복구 | 실패 유형 |\n'
    head += '|---|---|---|---|---|---|---|---|\n'
    rows = []
    for label, s in summary.items():
        rows.append(f'| {label} | {s["goals"]} | {s["success_rate"]:.0%} | {s["path_efficiency"]:.3f} | '
                    f'{s["time_p50_s"]} | {s["time_p90_s"]} | {s["recoveries_per_goal"]} | '
                    f'{", ".join(s["failures"]) or "-"} |')
    return head + '\n'.join(rows) + '\n'
