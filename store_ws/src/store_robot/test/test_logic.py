from store_robot.logic import BOXES, case_ids, product_of
from store_robot.store_db import StoreDB


def test_home_uses_three_case_ids_per_product():
    for pid, box in enumerate(BOXES):
        ids = set(range(3 * pid, 3 * pid + 3))
        assert case_ids(pid) == ids
        for mid in ids:
            assert product_of(mid) == pid
    assert product_of(-1) == product_of(12) == -1


def test_counts_are_absolute_and_checkout_does_not_double_count(tmp_path):
    products = [dict(id=i, name=b, price=1000, slot=b, displayed=4, spare=4) for i, b in enumerate(BOXES)]
    path = tmp_path / 'store.db'
    db = StoreDB(path, products)
    assert db.observed_inventory()[1] == (-1, -1)
    db.observe('HOME', [3, 4])
    for count in (3, 3, 2, 0):
        db.observe('S2', [3, 4, 5][:count])
        assert db.observed_inventory()[1] == (2, count)
    db.observe('HOME', [])
    db.observe('HOME', [3, 4])
    db.record('REFILL', 'S2', 'BOX2', 1)
    db.record('REFILL', 'S2', 'BOX2', 1, result='FAIL')
    assert db.observed_inventory()[1] == (2, 0)
    db.observe('HOME', [4])  # 손님이 3번을 들고 결제
    assert db.sale('order1', 1, 1) == 'OK'
    assert db.sale('order1', 1, 1) == 'DUP'
    db.observe('HOME', [4])
    assert db.observed_inventory()[1] == (1, 0)
    db.observe('HOME', [])
    db = StoreDB(path, products)
    assert db.sale('order2', 1, 1) == 'OK'
    assert db.sale('order3', 1, 1) == 'OUT_OF_STOCK'
    assert db.observed_inventory()[1] == (0, 0)
    assert db.sales_summary() == (2, 2000)
