"""순찰·재고 판단 규칙

케이스 마커 0~15 (종류 = ID // 4), 칸 마커 20~23 (S1~S4)
"""
EMPTY, OK, MISPLACED, UNKNOWN = 0, 1, 2, 3
SLOTS = ['S1', 'S2', 'S3', 'S4']
CASES_PER_PRODUCT = 4
SLOT_MARKER_BASE = 20


def product_of(marker_id):
    return marker_id // CASES_PER_PRODUCT if 0 <= marker_id < len(SLOTS) * CASES_PER_PRODUCT else -1


def case_ids(product_id):
    return set(range(product_id * CASES_PER_PRODUCT, (product_id + 1) * CASES_PER_PRODUCT))


def home_slot(product_id):
    return SLOTS[product_id]


def box_of(product_id):
    return f'BOX{product_id + 1}'


def classify(slot, marker_ids):
    idx = SLOTS.index(slot)
    products = [product_of(m) for m in marker_ids if product_of(m) >= 0]
    if len(products) == 1:
        p = products[0]
        return (OK if p == idx else MISPLACED), p
    if not products and SLOT_MARKER_BASE + idx in marker_ids:
        return EMPTY, -1
    return UNKNOWN, -1


def plan_fixes(states):
    st = dict(states)
    tasks = []
    for slot in SLOTS:
        status, p = st[slot]
        if status != MISPLACED:
            continue
        home = home_slot(p)
        h_status, h_p = st[home]
        if h_status == EMPTY:
            tasks.append(('MOVE', slot, home, p))
            st[home], st[slot] = (OK, p), (EMPTY, -1)
        elif h_status == MISPLACED and home_slot(h_p) == slot:
            tasks += [('MOVE', slot, 'DROP', p), ('MOVE', home, slot, h_p), ('MOVE', 'DROP', home, p)]
            st[home], st[slot] = (OK, p), (OK, h_p)
        else:
            tasks.append(('RETURN', slot, box_of(p), p))
            st[slot] = (EMPTY, -1)
    for slot in SLOTS:
        if st[slot][0] == EMPTY:
            p = SLOTS.index(slot)
            tasks.append(('REFILL', box_of(p), slot, p))
    return tasks


# 사건별 (진열, 여분) 변화량
STOCK_DELTA = {
    'SALE': (-1, 0),
    'REFILL': (1, -1),
    'RETURN': (-1, 1),
    'MOVE': (0, 0),
    'PATROL': (0, 0),
    'RESTOCK': (0, 1),
}
