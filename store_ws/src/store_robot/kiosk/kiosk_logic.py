"""키오스크 판단 규칙"""


class ScanGate:
    """hold_s 동안 보인 마커를 한 번만 담음"""

    def __init__(self, hold_s=0.5, gone_s=1.0, gap_s=0.2):
        self.hold_s, self.gone_s, self.gap_s = hold_s, gone_s, gap_s
        self.since = {}       # id -> 연속으로 보이기 시작한 시각
        self.last = {}        # id -> 마지막으로 보인 시각
        self.armed = {}       # id -> 담을 수 있는 상태

    def update(self, now, visible):
        added = []
        for i in list(self.last):
            if i not in visible and now - self.last[i] >= self.gone_s:
                self.armed[i] = True
        for i in visible:
            if i not in self.last or now - self.last[i] > self.gap_s:
                self.since[i] = now
            self.last[i] = now
            if self.armed.get(i, True) and now - self.since[i] >= self.hold_s:
                added.append(i)
                self.armed[i] = False
        return added


CASES_PER_PRODUCT = 3


def add_scanned(cart, scanned, case_ids):
    """같은 주문에서 같은 케이스는 한 번만 담음"""
    added = []
    for i in case_ids:
        if not 0 <= i < 4 * CASES_PER_PRODUCT or i in scanned:
            continue
        scanned.add(i)
        p = i // CASES_PER_PRODUCT
        cart[p] = cart.get(p, 0) + 1
        added.append(p)
    return added


class PresenceFilter:

    def __init__(self, hold_s=1.5):
        self.hold_s = hold_s
        self.last_seen = None

    def update(self, now, detected):
        if detected:
            self.last_seen = now
        return self.last_seen is not None and now - self.last_seen <= self.hold_s


def total(cart, prices):
    return sum(prices.get(p, 0) * q for p, q in cart.items())
