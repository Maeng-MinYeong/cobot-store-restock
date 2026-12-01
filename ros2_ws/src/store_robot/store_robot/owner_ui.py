"""사장용 관리 화면"""
import signal
import sys
import threading
import time

import rclpy
from cv_bridge import CvBridge
from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QImage, QPixmap
from PyQt6.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QListWidget, QMainWindow,
                             QPushButton, QSizePolicy, QVBoxLayout, QWidget)
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from store_robot_interfaces.msg import StoreState
from store_robot_interfaces.srv import Record

STATUS = {0: ('빈칸', '#9ca3af'), 1: ('정상', '#16a34a'), 2: ('오배치', '#f59e0b'), 3: ('인식 불가', '#dc2626')}

STYLE = """
QMainWindow, #root { background: #f3f5f9; }
QLabel { color: #1f2937; }
#title { font-size: 26px; font-weight: 800; }
#chip { border-radius: 14px; padding: 6px 14px; font-size: 15px; font-weight: 600; color: white; }
#card { background: white; border-radius: 18px; }
#cardTitle { font-size: 19px; font-weight: 800; }
#sub { font-size: 14px; color: #6b7280; }
#slot { border-radius: 14px; }
#slotName { font-size: 22px; font-weight: 900; color: white; }
#slotState { font-size: 16px; font-weight: 700; color: white; }
#slotInfo { font-size: 14px; color: white; }
#camera { background: #111827; border-radius: 14px; color: #9ca3af; font-size: 16px; }
#th { font-size: 14px; color: #6b7280; font-weight: 700; }
#td { font-size: 17px; font-weight: 600; }
#low { font-size: 17px; font-weight: 800; color: #dc2626; }
#money { font-size: 30px; font-weight: 900; color: #1d4ed8; }
#primary { background: #2563eb; color: white; border-radius: 14px; font-size: 19px; font-weight: 800; min-height: 52px; }
#primary:disabled { background: #93c5fd; }
#toggleOn { background: #16a34a; color: white; border-radius: 14px; font-size: 17px; font-weight: 800; min-height: 52px; }
#toggleOff { background: #e5e7eb; color: #374151; border-radius: 14px; font-size: 17px; font-weight: 800; min-height: 52px; }
#small { background: #e5e7eb; color: #374151; border-radius: 10px; font-size: 14px; font-weight: 700; padding: 4px 10px; }
QListWidget { border: none; font-size: 14px; color: #374151; }
QListWidget::item { padding: 4px 2px; border-bottom: 1px solid #f1f5f9; }
"""


def card(title, sub=None):
    f = QFrame(objectName='card')
    lay = QVBoxLayout(f)
    lay.setContentsMargins(18, 16, 18, 16)
    head = QHBoxLayout()
    head.addWidget(QLabel(title, objectName='cardTitle'))
    head.addStretch()
    if sub:
        head.addWidget(sub)
    lay.addLayout(head)
    return f, lay


class SlotCard(QFrame):
    def __init__(self, name):
        super().__init__(objectName='slot')
        self.setMinimumHeight(110)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 10, 14, 10)
        top = QHBoxLayout()
        top.addWidget(QLabel(name, objectName='slotName'))
        top.addStretch()
        self.state = QLabel(objectName='slotState')
        top.addWidget(self.state)
        lay.addLayout(top)
        lay.addStretch()
        self.info = QLabel(objectName='slotInfo')
        lay.addWidget(self.info)
        self.set(3, '', 0)

    def set(self, status, product, displayed):
        text, color = STATUS.get(status, ('?', '#6b7280'))
        self.setStyleSheet(f'#slot {{ background: {color}; }}')
        self.state.setText(text)
        self.info.setText(f'칸의 상품: {product or "-"}   ·   DB 진열 {displayed}개')


class Window(QMainWindow):
    state_sig = pyqtSignal(object)
    log_sig = pyqtSignal(str)
    hold_sig = pyqtSignal(bool)
    image_sig = pyqtSignal(object)

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.clients = {}
        self.auto = False
        self.names = []
        self.last_hold = None
        self.setWindowTitle('매장 관리')
        self.resize(1360, 820)
        self.setStyleSheet(STYLE)
        root = QWidget(objectName='root')
        outer = QVBoxLayout(root)
        outer.setContentsMargins(24, 18, 24, 24)
        outer.setSpacing(16)

        top = QHBoxLayout()
        top.addWidget(QLabel('매장 관리 · 진열대 자동 보충', objectName='title'))
        top.addStretch()
        self.robot_chip = QLabel(objectName='chip')
        self.safety_chip = QLabel(objectName='chip')
        top.addWidget(self.robot_chip)
        top.addWidget(self.safety_chip)
        outer.addLayout(top)

        body = QHBoxLayout()
        body.setSpacing(20)
        left = QVBoxLayout()
        left.setSpacing(16)
        # 진열대
        shelf, sl = card('진열대', QLabel('마지막 순찰 결과 · 고객 쪽에서 본 배치', objectName='sub'))
        grid = QGridLayout()
        grid.setSpacing(12)
        self.slots = {}
        for k, s in enumerate(('S1', 'S2', 'S3', 'S4')):
            self.slots[s] = SlotCard(s)
            grid.addWidget(self.slots[s], k // 2, k % 2)
        sl.addLayout(grid)
        left.addWidget(shelf, 3)
        # 재고·매출
        stock, stl = card('재고 · 매출')
        self.table = QGridLayout()
        self.table.setHorizontalSpacing(18)
        for c, h in enumerate(('상품', '가격', '진열', '여분', '')):
            self.table.addWidget(QLabel(h, objectName='th'), 0, c)
        stl.addLayout(self.table)
        stl.addStretch()
        money = QHBoxLayout()
        self.sales_n = QLabel('판매 0건', objectName='sub')
        money.addWidget(self.sales_n)
        money.addStretch()
        self.sales_amount = QLabel('0원', objectName='money')
        money.addWidget(self.sales_amount)
        stl.addLayout(money)
        left.addWidget(stock, 2)
        body.addLayout(left, 5)

        right = QVBoxLayout()
        right.setSpacing(16)
        cam, cl = card('손목 카메라')
        self.cam = QLabel('영상 없음 (RealSense 연결 확인)', objectName='camera')
        self.cam.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.cam.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        cl.addWidget(self.cam, 1)
        right.addWidget(cam, 4)
        logc, ll = card('작업 로그')
        self.log = QListWidget(wordWrap=True)
        self.log.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        ll.addWidget(self.log, 1)
        btns = QHBoxLayout()
        self.patrol = QPushButton('순찰 시작', objectName='primary')
        self.patrol.clicked.connect(lambda: self.request(Trigger, '/planner/patrol', Trigger.Request()))
        self.auto_btn = QPushButton(objectName='toggleOff')
        self.auto_btn.clicked.connect(self.toggle_auto)
        btns.addWidget(self.patrol, 1)
        btns.addWidget(self.auto_btn, 1)
        ll.addLayout(btns)
        right.addWidget(logc, 4)
        body.addLayout(right, 6)
        outer.addLayout(body, 1)
        self.setCentralWidget(root)

        self.state_sig.connect(self.show_state)
        self.log_sig.connect(self.add_log)
        self.hold_sig.connect(self.show_hold)
        self.image_sig.connect(lambda img: self.cam.setPixmap(QPixmap.fromImage(img).scaled(
            self.cam.size(), Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation)))
        self.show_auto()
        self.show_hold(None)
        self.robot_chip.setText('로봇: 대기')
        self.robot_chip.setStyleSheet('background: #64748b;')

    def request(self, srv, name, req):
        if name not in self.clients:
            self.clients[name] = self.node.create_client(srv, name)
        c = self.clients[name]
        if not c.wait_for_service(timeout_sec=1.0):
            self.add_log(f'[오류] {name} 없음 (해당 노드 실행 확인)')
            return
        c.call_async(req).add_done_callback(
            lambda f: self.log_sig.emit(f'{name}: {getattr(f.result(), "message", "") or "완료"}'))

    def toggle_auto(self):
        self.auto = not self.auto
        self.request(SetBool, '/planner/auto', SetBool.Request(data=self.auto))
        self.show_auto()

    def show_auto(self):
        self.auto_btn.setText('자동 보충 켜짐' if self.auto else '자동 보충 꺼짐')
        self.auto_btn.setObjectName('toggleOn' if self.auto else 'toggleOff')
        self.auto_btn.setStyle(self.auto_btn.style())

    def restock(self, pid):
        self.request(Record, '/store/record', Record.Request(event='RESTOCK', src='', dst=f'BOX{pid + 1}',
                                                             product_id=pid, qty=1, result='OK', detail='관리 화면 입고'))

    def add_log(self, text):
        self.log.insertItem(0, f'{time.strftime("%H:%M:%S")}  {text}')
        if self.log.count() > 300:
            self.log.takeItem(self.log.count() - 1)
        if any(k in text for k in ('보충:', '순찰 시작')):
            self.robot_chip.setText('로봇: 작업 중')
            self.robot_chip.setStyleSheet('background: #2563eb;')
        elif '작업 실패' in text:
            self.robot_chip.setText('로봇: 오류 (로그 확인)')
            self.robot_chip.setStyleSheet('background: #dc2626;')
            self.failed = True
        elif '작업 끝' in text:
            if not getattr(self, 'failed', False):
                self.robot_chip.setText('로봇: 대기')
                self.robot_chip.setStyleSheet('background: #64748b;')
            self.failed = False

    def show_hold(self, hold):
        if hold is None:
            self.safety_chip.setText('안전 신호 없음')
            self.safety_chip.setStyleSheet('background: #9ca3af;')
            return
        self.safety_chip.setText('정지 · 고객 감지 또는 키오스크 신호 없음' if hold else '안전 · 작업 가능')
        self.safety_chip.setStyleSheet(f'background: {"#f59e0b" if hold else "#16a34a"};')
        if hold != self.last_hold and self.last_hold is not None:
            self.add_log('안전: 로봇 일시정지' if hold else '안전: 다시 작업 가능')
        self.last_hold = hold

    def show_state(self, msg):
        self.names = list(msg.product_names)
        name = lambda i: self.names[i] if 0 <= i < len(self.names) else (f'상품{i}' if i >= 0 else '')
        for s in msg.slots:
            self.slots[s.slot].set(s.status, name(s.product_id), s.displayed)
        rows = len(msg.product_names)
        if self.table.rowCount() - 1 != rows:
            self.cells = []
            for i in range(rows):
                cells = [QLabel(objectName='td') for _ in range(4)]
                for c, w in enumerate(cells):
                    self.table.addWidget(w, i + 1, c)
                b = QPushButton('입고 +1', objectName='small')
                b.clicked.connect(lambda _=0, p=i: self.restock(p))
                self.table.addWidget(b, i + 1, 4)
                self.cells.append(cells)
        for i, cells in enumerate(self.cells):
            spare = msg.box_stock[i]
            vals = (msg.product_names[i], f'{msg.prices[i]:,}원', f'{msg.displayed[i]}개', f'{spare}개')
            for c, (w, v) in enumerate(zip(cells, vals)):
                w.setText(v)
                w.setObjectName('low' if c == 3 and spare == 0 else 'td')
                w.setStyle(w.style())
        self.sales_n.setText(f'판매 {msg.sales_count}건')
        self.sales_amount.setText(f'{msg.sales_amount:,}원')


def main():
    rclpy.init(args=sys.argv)
    node = Node('owner_ui')
    node.declare_parameter('screenshot', '')
    node.declare_parameter('screenshot_times', '10',
                           ParameterDescriptor(dynamic_typing=True))
    app = QApplication(sys.argv)
    win = Window(node)
    bridge = CvBridge()

    def on_image(msg):
        img = bridge.imgmsg_to_cv2(msg, 'rgb8')
        win.image_sig.emit(QImage(img.data, img.shape[1], img.shape[0], img.strides[0],
                                  QImage.Format.Format_RGB888).copy())
    node.create_subscription(StoreState, '/store/state', win.state_sig.emit, 10)
    node.create_subscription(String, '/planner/log', lambda m: win.log_sig.emit(m.data), 50)
    node.create_subscription(Bool, '/safety/hold', lambda m: win.hold_sig.emit(m.data), 10)
    node.create_subscription(Image, '/vision/debug_image', on_image, 2)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    shot = node.get_parameter('screenshot').value
    if shot:
        times = [float(t) for t in str(node.get_parameter('screenshot_times').value).split()]
        base, ext = shot.rsplit('.', 1)
        for k, t in enumerate(times):
            path = shot if len(times) == 1 else f'{base}_{k + 1}.{ext}'
            QTimer.singleShot(int(t * 1000), lambda p=path, last=(k == len(times) - 1):
                              (win.grab().save(p), app.quit() if last else None))
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.quit())
    tick = QTimer(timeout=lambda: None, interval=200)
    tick.start()
    win.show()
    code = app.exec()
    rclpy.shutdown()
    sys.exit(code)
