"""매장 DB (sqlite3)"""
import sqlite3
import threading
import time

from store_robot.logic import SLOTS, case_ids, product_of

SCHEMA = """
CREATE TABLE IF NOT EXISTS products (id INTEGER PRIMARY KEY, name TEXT, price INTEGER, slot TEXT);
CREATE TABLE IF NOT EXISTS inventory (product_id INTEGER PRIMARY KEY, displayed INTEGER, spare INTEGER);
CREATE TABLE IF NOT EXISTS observations (place TEXT PRIMARY KEY, marker_mask INTEGER NOT NULL,
    checkout_mask INTEGER NOT NULL DEFAULT 0);
CREATE TABLE IF NOT EXISTS sales (order_id TEXT PRIMARY KEY, ts REAL, product_id INTEGER, qty INTEGER, amount INTEGER);
CREATE TABLE IF NOT EXISTS sales_baseline (id INTEGER PRIMARY KEY CHECK (id = 1),
    sale_count INTEGER NOT NULL, amount INTEGER NOT NULL);
INSERT OR IGNORE INTO sales_baseline (id, sale_count, amount) VALUES (1, 0, 0);
CREATE TABLE IF NOT EXISTS robot_log (id INTEGER PRIMARY KEY AUTOINCREMENT, ts REAL, event TEXT, src TEXT,
    dst TEXT, product_id INTEGER, qty INTEGER, result TEXT, detail TEXT);
"""


class StoreDB:
    def __init__(self, path, products):
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.lock = threading.Lock()
        with self.lock, self.db:
            self.db.executescript(SCHEMA)
            for p in products:
                self.db.execute('INSERT OR IGNORE INTO products VALUES (?,?,?,?)',
                                (p['id'], p['name'], p['price'], p['slot']))
                self.db.execute('UPDATE products SET slot=? WHERE id=? AND slot=?',
                                (p['slot'], p['id'], f"S{p['id'] + 1}"))
                self.db.execute('INSERT OR IGNORE INTO inventory VALUES (?,?,?)',
                                (p['id'], p['displayed'], p['spare']))

    def inventory(self):
        with self.lock:
            return {pid: (d, s) for pid, d, s in self.db.execute('SELECT * FROM inventory ORDER BY product_id')}

    def observed_inventory(self):
        """촬영 이력이 없는 위치는 -1로 표시한다. 예전 장부값은 관측값이 아니다."""
        with self.lock:
            known = {row[0] for row in self.db.execute('SELECT place FROM observations')}
            return {pid: (d if 'HOME' in known else -1, s if SLOTS[pid] in known else -1)
                    for pid, d, s in self.db.execute('SELECT * FROM inventory ORDER BY product_id')}

    def observe(self, place, markers):
        """한 위치의 마지막 확정 마커 집합을 교체한다. 같은 관측은 재고를 바꾸지 않는다."""
        ids = set(markers)
        if (len(ids) != len(markers) or any(product_of(mid) < 0 for mid in ids)
                or (place != 'HOME' and (place not in SLOTS or not ids <= case_ids(SLOTS.index(place))))):
            raise ValueError(f'{place} 관측 마커 오류: {markers}')
        mask = sum(1 << mid for mid in ids)
        with self.lock, self.db:
            row = self.db.execute('SELECT marker_mask, checkout_mask FROM observations WHERE place=?',
                                  (place,)).fetchone()
            if row is not None and row[0] == mask:
                return
            previous, checkout = row or (0, 0)
            if place == 'HOME':
                # 손님이 집어 든 상품도 결제할 수 있게 실제 판매대 수량과 결제 가능 ID를 분리한다.
                checkout |= mask & ~previous
                self.db.executemany('UPDATE inventory SET displayed=? WHERE product_id=?',
                                    [(len(ids & case_ids(pid)), pid) for pid in range(len(SLOTS))])
            else:
                self.db.execute('UPDATE inventory SET spare=? WHERE product_id=?', (len(ids), SLOTS.index(place)))
                self.db.execute("UPDATE observations SET checkout_mask=checkout_mask & ? WHERE place='HOME'", (~mask,))
            self.db.execute('INSERT OR REPLACE INTO observations VALUES (?,?,?)', (place, mask, checkout))

    def products(self):
        with self.lock:
            return {i: (name, price) for i, name, price, _ in self.db.execute('SELECT * FROM products ORDER BY id')}

    def sales_summary(self):
        with self.lock:
            return self.db.execute('''
                SELECT (SELECT COUNT(*) FROM sales) - sale_count,
                       (SELECT COALESCE(SUM(amount), 0) FROM sales) - amount
                FROM sales_baseline WHERE id = 1
            ''').fetchone()

    def reset_sales_summary(self):
        with self.lock, self.db:
            self.db.execute('''
                UPDATE sales_baseline SET (sale_count, amount) =
                    (SELECT COUNT(*), COALESCE(SUM(amount), 0) FROM sales)
                WHERE id = 1
            ''')

    def sale(self, order_id, product_id, qty):
        with self.lock, self.db:
            if self.db.execute('SELECT 1 FROM sales WHERE order_id=?', (order_id,)).fetchone():
                return 'DUP'
            row = self.db.execute('SELECT price FROM products WHERE id=?', (product_id,)).fetchone()
            if row is None:
                return 'UNKNOWN_PRODUCT'
            home = self.db.execute("SELECT marker_mask, checkout_mask FROM observations WHERE place='HOME'").fetchone()
            if home is None:
                return 'OUT_OF_STOCK'
            available = [mid for mid in sorted(case_ids(product_id)) if home[1] & (1 << mid)]
            # 먼저 판매대에서 사라진 케이스에 결제를 대응시킨다.
            available.sort(key=lambda mid: bool(home[0] & (1 << mid)))
            if not 0 < qty <= len(available):
                return 'OUT_OF_STOCK'
            self.db.execute('INSERT INTO sales VALUES (?,?,?,?,?)', (order_id, time.time(), product_id, qty, qty * row[0]))
            sold = sum(1 << mid for mid in available[:qty])
            self.db.execute("UPDATE observations SET checkout_mask=checkout_mask & ? WHERE place='HOME'", (~sold,))
            return 'OK'

    def record(self, event, src, dst, product_id, qty=1, result='OK', detail=''):
        if event not in ('REFILL', 'RETURN', 'MOVE', 'PATROL'):
            raise ValueError(f'지원하지 않는 사건: {event}')
        with self.lock, self.db:
            self.db.execute('INSERT INTO robot_log (ts,event,src,dst,product_id,qty,result,detail) VALUES (?,?,?,?,?,?,?,?)',
                            (time.time(), event, src, dst, product_id, qty, result, detail))
