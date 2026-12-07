"""순찰·재고 판단 규칙

상품 마커 0~11 (종류 = ID // 3), 재고 S1~S4 → 진열 BOX1~BOX4
"""
EMPTY, OK, MISPLACED, UNKNOWN = 0, 1, 2, 3
SLOTS = ['S1', 'S2', 'S3', 'S4']
BOXES = ['BOX1', 'BOX2', 'BOX3', 'BOX4']
CASES_PER_PRODUCT = 3
SLOT_MARKER_BASE = 20


class MissedGrasp(RuntimeError):
    """집기 후에도 같은 마커가 원래 위치에 남아 있는 경우."""
    action_message = 'TARGET_STILL_AT_SOURCE'


def product_of(marker_id):
    return marker_id // CASES_PER_PRODUCT if 0 <= marker_id < len(SLOTS) * CASES_PER_PRODUCT else -1


def case_ids(product_id):
    if product_id not in range(len(SLOTS)):
        return set()
    return set(range(product_id * CASES_PER_PRODUCT, (product_id + 1) * CASES_PER_PRODUCT))


def home_slot(product_id):
    return SLOTS[product_id]


def box_of(product_id):
    return BOXES[product_id]
