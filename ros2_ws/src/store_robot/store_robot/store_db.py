"""매장 DB (sqlite3)"""
import sqlite3
import threading
import time

from store_robot.logic import STOCK_DELTA

SCHEMA = """
CREATE TABLE IF NOT EXISTS products (id INTEGER PRIMARY KEY, name TEXT, price INTEGER, slot TEXT);
CREATE TABLE IF NOT EXISTS inventory (product_id INTEGER PRIMARY KEY, displayed INTEGER, spare INTEGER);
CREATE TABLE IF NOT EXISTS sales (order_id TEXT PRIMARY KEY, ts REAL, product_id INTEGER, qty INTEGER, amount INTEGER);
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
                self.db.execute('INSERT OR IGNORE INTO inventory VALUES (?,?,?)',
                                (p['id'], p['displayed'], p['spare']))

    def inventory(self):
        with self.lock:
            return {pid: (d, s) for pid, d, s in self.db.execute('SELECT * FROM inventory ORDER BY product_id')}

    def products(self):
        with self.lock:
            return {i: (name, price) for i, name, price, _ in self.db.execute('SELECT * FROM products ORDER BY id')}

    def sales_summary(self):
        with self.lock:
            n, amount = self.db.execute('SELECT COUNT(*), COALESCE(SUM(amount), 0) FROM sales').fetchone()
            return n, amount

    def sale(self, order_id, product_id, qty):
        with self.lock, self.db:
            if self.db.execute('SELECT 1 FROM sales WHERE order_id=?', (order_id,)).fetchone():
                return 'DUP'
            row = self.db.execute('SELECT i.displayed, p.price FROM inventory i JOIN products p ON p.id=i.product_id '
                                  'WHERE i.product_id=?', (product_id,)).fetchone()
            if row is None:
                return 'UNKNOWN_PRODUCT'
            if qty <= 0 or row[0] < qty:
                return 'OUT_OF_STOCK'
            self.db.execute('INSERT INTO sales VALUES (?,?,?,?,?)', (order_id, time.time(), product_id, qty, qty * row[1]))
            self.db.execute('UPDATE inventory SET displayed=displayed-? WHERE product_id=?', (qty, product_id))
            return 'OK'

    def record(self, event, src, dst, product_id, qty=1, result='OK', detail=''):
        if event not in STOCK_DELTA or event == 'SALE':
            raise ValueError(f'지원하지 않는 사건: {event}')
        with self.lock, self.db:
            self.db.execute('INSERT INTO robot_log (ts,event,src,dst,product_id,qty,result,detail) VALUES (?,?,?,?,?,?,?,?)',
                            (time.time(), event, src, dst, product_id, qty, result, detail))
            if result == 'OK' and product_id >= 0:
                dd, ds = STOCK_DELTA[event]
                self.db.execute('UPDATE inventory SET displayed=displayed+?, spare=spare+? WHERE product_id=?',
                                (dd * qty, ds * qty, product_id))
