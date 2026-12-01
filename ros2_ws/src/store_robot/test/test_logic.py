from store_robot.logic import EMPTY, MISPLACED, OK, UNKNOWN, case_ids, classify, plan_fixes, product_of
from store_robot.store_db import StoreDB


def test_classify():
    assert classify('S1', [0]) == (OK, 0)
    assert classify('S1', [3]) == (OK, 0)                # 케이스 0~3은 모두 상품0
    assert classify('S1', [9]) == (MISPLACED, 2)         # 케이스 9 = 상품2
    assert classify('S4', [15]) == (OK, 3)
    assert classify('S2', [21]) == (EMPTY, -1)
    assert classify('S2', [20]) == (UNKNOWN, -1)        # 다른 칸 마커만 보임
    assert classify('S3', []) == (UNKNOWN, -1)
    assert classify('S3', [0, 1]) == (UNKNOWN, -1)
    assert classify('S3', [16]) == (UNKNOWN, -1)        # 쓰지 않는 ID
    assert case_ids(2) == {8, 9, 10, 11} and product_of(20) == -1


def test_plan_move_return_swap_refill():
    # MOVE 후 REFILL
    st = {'S1': (MISPLACED, 1), 'S2': (EMPTY, -1), 'S3': (OK, 2), 'S4': (OK, 3)}
    assert plan_fixes(st) == [('MOVE', 'S1', 'S2', 1), ('REFILL', 'BOX1', 'S1', 0)]
    # 맞바뀜
    st = {'S1': (OK, 0), 'S2': (OK, 1), 'S3': (MISPLACED, 3), 'S4': (MISPLACED, 2)}
    assert plan_fixes(st) == [('MOVE', 'S3', 'DROP', 3), ('MOVE', 'S4', 'S3', 2), ('MOVE', 'DROP', 'S4', 3)]
    # RETURN 후 REFILL
    st = {'S1': (MISPLACED, 1), 'S2': (OK, 1), 'S3': (OK, 2), 'S4': (OK, 3)}
    assert plan_fixes(st) == [('RETURN', 'S1', 'BOX2', 1), ('REFILL', 'BOX1', 'S1', 0)]
    st = {'S1': (UNKNOWN, -1), 'S2': (OK, 1), 'S3': (OK, 2), 'S4': (OK, 3)}
    assert plan_fixes(st) == []


def test_db():
    db = StoreDB(':memory:', [dict(id=0, name='a', price=1000, slot='S1', displayed=1, spare=2)])
    assert db.sale('o1', 0, 1) == 'OK'
    assert db.sale('o1', 0, 1) == 'DUP'
    assert db.sale('o2', 0, 1) == 'OUT_OF_STOCK'
    assert db.inventory()[0] == (0, 2)
    db.record('REFILL', 'BOX1', 'S1', 0)
    assert db.inventory()[0] == (1, 1)
    db.record('REFILL', 'BOX1', 'S1', 0, result='FAIL')     # 실패는 재고 그대로
    assert db.inventory()[0] == (1, 1)
    db.record('RESTOCK', '', 'BOX1', 0, qty=3)
    assert db.inventory()[0] == (1, 4)
    assert db.sales_summary() == (1, 1000)
    assert db.products() == {0: ('a', 1000)}
