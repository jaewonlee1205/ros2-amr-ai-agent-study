from amr_eval.mission_kpi import run_kpi, split_runs, to_markdown


def ev(t, idx, name, event, detail='', robot='robot', mission='night_patrol'):
    return {'t': str(t), 'robot': robot, 'mission': mission, 'step_index': str(idx), 'step_name': name,
            'event': event, 'detail': detail}


EVENTS = [
    ev(0, -1, '-', 'MISSION_START', '3 steps'),
    ev(1, 0, 'B통로 점검', 'START'), ev(5, 0, 'B통로 점검', 'FAILED', 'BLOCKED 전방 0.4 m 막힘'),
    ev(5, 0, 'B통로 점검', 'REROUTE', 'aisle_B_mid-aisle_B_west 회피'),
    ev(30, 0, 'B통로 점검', 'FINDING', 'aisle_B_mid BLOCKED 앞 0.62 m 에 장애물'),
    ev(30, 0, 'B통로 점검', 'SUCCEEDED'),
    ev(31, 1, 'A통로 점검', 'START'), ev(40, 1, 'A통로 점검', 'FAILED', 'FAILED Nav2 결과 2'),
    ev(40, 1, 'A통로 점검', 'SKIPPED'),
    ev(41, 2, '도크 복귀', 'START'), ev(60, 2, '도크 복귀', 'SUCCEEDED'),
    ev(60, -1, '-', 'MISSION_END', '2/3 완료, 실패 2회, 복구 1회, 발견 1건'),
]


def test_kpi_from_events():
    runs = split_runs(EVENTS)
    assert len(runs) == 1
    k = run_kpi(runs[0])
    assert k['steps_total'] == 3 and k['steps_done'] == 2 and k['completion_rate'] == round(2 / 3, 3)
    assert k['recoverable_failures'] == 2 and k['recovered'] == 1 and k['recovery_rate'] == 0.5
    assert len(k['issues']) == 1 and k['duration_s'] == 60.0
    md = to_markdown([k], {'items': [{'status': 'moved', 'label': 'red', 'base': {'x': 7.2, 'y': 0.0},
                                      'current': {'x': 6.4, 'y': 0.0}}]})
    assert '67% (2/3)' in md and '50% (1/2)' in md and '이동: red' in md


def test_loc_lost_is_not_recoverable_and_robots_are_separate():
    e = [ev(0, -1, '-', 'MISSION_START', robot='r1'), ev(0, -1, '-', 'MISSION_START', robot='r2'),
         ev(3, 0, 'x', 'FAILED', 'LOC_LOST 주행 중 위치 추정 실패', robot='r1'),
         ev(4, 0, 'y', 'SUCCEEDED', robot='r2'),
         ev(5, -1, '-', 'MISSION_END', '0/1 완료', robot='r1'), ev(6, -1, '-', 'MISSION_END', '1/1 완료', robot='r2')]
    ks = [run_kpi(r) for r in split_runs(e)]
    assert {k['robot'] for k in ks} == {'r1', 'r2'}
    r1 = next(k for k in ks if k['robot'] == 'r1')
    assert r1['recoverable_failures'] == 0 and r1['recovery_rate'] is None
