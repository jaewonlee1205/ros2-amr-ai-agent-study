from amr_perception.semantic_diff import MISSING, MOVED, NEW, SAME, diff, summarize


def obj(i, label, x, y):
    return {'id': i, 'label': label, 'x': x, 'y': y}


def test_same_moved_missing_new():
    base = [obj('a', 'red', 7.2, 0.0), obj('b', 'blue', 7.4, 4.4), obj('c', 'green', -0.4, 4.4)]
    cur = [obj('1', 'red', 7.25, 0.1),          # 0.11 m: 위치 오차 범위 -> 그대로
           obj('2', 'blue', 6.6, 4.4),          # 0.8 m: 이동
           obj('3', 'red', 4.0, 1.1)]           # 통로 B 한가운데 새 빨간 물체
    r = diff(base, cur)
    s = summarize(r)
    assert s == {SAME: 1, MOVED: 1, MISSING: 1, NEW: 1}
    assert next(x for x in r if x['status'] == MISSING)['label'] == 'green'


def test_label_must_match_and_nearest_wins():
    base = [obj('a', 'red', 0.0, 0.0), obj('b', 'red', 1.0, 0.0)]
    cur = [obj('1', 'red', 0.9, 0.0), obj('2', 'blue', 0.0, 0.0)]
    r = diff(base, cur)
    same = [x for x in r if x['status'] == SAME]
    assert len(same) == 1 and same[0]['base']['id'] == 'b'
    assert summarize(r)[MISSING] == 1 and summarize(r)[NEW] == 1
