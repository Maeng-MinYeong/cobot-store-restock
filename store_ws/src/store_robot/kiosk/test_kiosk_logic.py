from kiosk_logic import PresenceFilter, ScanGate, add_scanned, total


def run(gate, frames, dt=0.1):
    added = []
    for k, ids in enumerate(frames):
        added += gate.update(k * dt, set(ids))
    return added


def test_scan_hold_and_no_double_count():
    g = ScanGate(hold_s=0.5, gone_s=1.0)
    assert run(g, [[0]] * 4) == []                       # 0.3초: 아직
    g = ScanGate(hold_s=0.5, gone_s=1.0)
    assert run(g, [[0]] * 30) == [0]                     # 3초 계속 보여도 한 번
    g = ScanGate(hold_s=0.5, gone_s=1.0)
    frames = [[0]] * 8 + [[]] * 5 + [[0]] * 8            # 0.5초 사라짐
    assert run(g, frames) == [0]
    g = ScanGate(hold_s=0.5, gone_s=1.0)
    frames = [[0]] * 8 + [[]] * 12 + [[0]] * 8           # 1.2초 사라짐
    assert run(g, frames) == [0, 0]
    g = ScanGate(hold_s=0.5, gone_s=1.0)
    frames = [[0]] * 3 + [[]] + [[0]] * 4
    assert run(g, frames) == [0]
    g = ScanGate()
    assert run(g, [[0, 2]] * 8) == [0, 2]                # 두 상품 동시에


def test_presence_and_total():
    f = PresenceFilter(hold_s=1.5)
    assert f.update(0.0, False) is False
    assert f.update(1.0, True) is True
    assert f.update(2.4, False) is True                  # 1.4초 전에 봤음
    assert f.update(2.6, False) is False
    assert total({0: 2, 3: 1}, {0: 1500, 3: 2000}) == 5000


def test_add_scanned_no_double_pay():
    cart, scanned = {}, set()
    assert add_scanned(cart, scanned, [0]) == [0]
    assert add_scanned(cart, scanned, [0]) == []
    assert add_scanned(cart, scanned, [1, 5]) == [0, 1]
    assert cart == {0: 2, 1: 1}


def test_three_cases_per_product():
    cart = {}
    assert add_scanned(cart, set(), [2, 3, 5, 6, 8, 9, 11, 12, 20]) == [0, 1, 1, 2, 2, 3, 3]
    assert cart == {0: 1, 1: 2, 2: 2, 3: 2}
