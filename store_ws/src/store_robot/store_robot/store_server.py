"""키오스크 TCP 서버와 매장 DB 노드"""
import json
import os
import socketserver
import sqlite3
import threading

from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from store_robot_interfaces.msg import MarkerArray, Sale, SlotState, StoreState
from store_robot_interfaces.srv import Record, Stock
from rclpy.node import Node

from store_robot.logic import BOXES, SLOTS, UNKNOWN
from store_robot.ros_util import CB, spin
from store_robot.store_db import StoreDB


class StoreServer(Node):
    def __init__(self):
        super().__init__('store_server')
        self.declare_parameter('port', 21000)
        self.declare_parameter('db_path', os.path.expanduser('~/.ros/store.db'))
        self.declare_parameter('products', '[]')
        products = json.loads(self.get_parameter('products').value)
        self.db = StoreDB(self.get_parameter('db_path').value, products)
        self.slot_status = {s: (UNKNOWN, -1) for s in BOXES}
        self.pub_person = self.create_publisher(Bool, '/store/person_present', 10)
        self.pub_sale = self.create_publisher(Sale, '/store/sale', 10)
        self.pub_state = self.create_publisher(StoreState, '/store/state', 10)
        self.create_service(Trigger, '/store/reset_sales', self.on_reset_sales)
        self.create_service(Record, '/store/record', self.on_record, callback_group=CB)
        self.create_service(Stock, '/store/patrol_stock', self.on_stock, callback_group=CB)
        self.create_subscription(StoreState, '/planner/slot_states', self.on_slots, 10)
        self.last_frame = {}
        for place in ['HOME', *SLOTS]:
            self.create_subscription(MarkerArray, f'/inventory/observed/{place}',
                                     lambda msg, p=place: self.on_observation(p, msg), 5)
        self.create_timer(1.0, self.publish_state)
        self.start_tcp(self.get_parameter('port').value)

    def start_tcp(self, port):
        node = self

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                node.get_logger().info(f'키오스크 접속 {self.client_address[0]}')
                for raw in self.rfile:
                    reply = node.on_line(raw.decode('utf-8', 'replace').strip())
                    if reply:
                        self.wfile.write((reply + '\n').encode())
                node.get_logger().warn('키오스크 연결 끊김 (safety가 3초 뒤 사람 있음으로 처리)')

        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.tcp = socketserver.ThreadingTCPServer(('0.0.0.0', port), Handler)
        threading.Thread(target=self.tcp.serve_forever, daemon=True).start()
        self.get_logger().info(f'키오스크 대기 TCP {port}')

    def on_line(self, line):
        parts = line.split(',')
        try:
            if parts[0] == 'PERSON' and len(parts) == 2:
                self.pub_person.publish(Bool(data=parts[1] == '1'))
                return None
            if parts[0] == 'SALE' and len(parts) == 4:
                order, pid, qty = parts[1], int(parts[2]), int(parts[3])
                result = self.db.sale(order, pid, qty)
                if result == 'OK':
                    self.pub_sale.publish(Sale(order_id=order, product_id=pid, qty=qty))
                self.get_logger().info(f'결제 {order} 상품 {pid} x{qty}: {result}')
                return result
        except ValueError:
            pass
        return 'BAD_REQUEST'

    def on_reset_sales(self, _req, res):
        try:
            self.db.reset_sales_summary()
        except sqlite3.Error as exc:
            res.success, res.message = False, f'매출 초기화 실패 · {exc}'
            return res
        res.success, res.message = True, '매출 초기화 완료 · 지금부터 새 결제를 집계합니다.'
        return res

    def on_stock(self, req, res):
        if req.previous or req.quantities:
            res.success, res.message = False, '수량은 카메라가 자동으로 갱신합니다'
        else:
            res.quantities = [s for _, s in self.db.observed_inventory().values()]
            res.success = True
        return res

    def on_observation(self, place, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= self.last_frame.get(place, 0):
            return
        try:
            self.db.observe(place, [m.id for m in msg.markers])
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return
        self.last_frame[place] = stamp

    def on_record(self, req, res):
        try:
            self.db.record(req.event, req.src, req.dst, req.product_id, req.qty or 1, req.result, req.detail)
            res.success, res.message = True, ''
        except ValueError as exc:
            res.success, res.message = False, str(exc)
        return res

    def on_slots(self, msg):
        for s in msg.slots:
            if s.slot in self.slot_status:
                self.slot_status[s.slot] = (s.status, s.product_id)

    def publish_state(self):
        inv = self.db.observed_inventory()
        msg = StoreState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, slot in enumerate(BOXES):
            status, pid = self.slot_status[slot]
            msg.slots.append(SlotState(slot=slot, status=status, product_id=pid, displayed=inv.get(i, (0, 0))[0]))
        prods = self.db.products()
        msg.product_names = [prods[k][0] for k in sorted(prods)]
        msg.prices = [prods[k][1] for k in sorted(prods)]
        msg.displayed = [inv[k][0] for k in sorted(inv)]
        msg.box_stock = [inv[k][1] for k in sorted(inv)]
        msg.sales_count, msg.sales_amount = self.db.sales_summary()
        self.pub_state.publish(msg)

    def destroy_node(self):
        self.tcp.shutdown()
        super().destroy_node()


def main():
    spin(StoreServer)
