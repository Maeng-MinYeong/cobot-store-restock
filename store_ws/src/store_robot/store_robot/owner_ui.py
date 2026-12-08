"""사장용 관리 화면"""
import signal
import sys
import threading
import time

import rclpy
from cv_bridge import CvBridge
from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QImage, QPixmap
from PyQt6.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel, QListWidget, QListWidgetItem, QMainWindow,
                             QPushButton, QSizePolicy, QSpinBox, QVBoxLayout, QWidget)
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32MultiArray, String
from std_srvs.srv import Trigger
from store_robot_interfaces.msg import StoreState
from store_robot_interfaces.srv import Stock

from store_robot.home_roi import SHELF_CONFIRM_S
from store_robot.logic import BOXES, SLOTS

STATUS = {0: ('빈칸', '#997400'), 1: ('정상', '#16a34a'), 2: ('오배치', '#c73630'), 3: ('인식 불가', '#64748b')}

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
#money { font-size: 30px; font-weight: 900; color: #1d4ed8; }
#primary { background: #2563eb; color: white; border-radius: 14px; font-size: 19px; font-weight: 800; min-height: 52px; }
#primary:disabled { background: #93c5fd; }
#stop { background: #e5e7eb; color: #374151; border-radius: 14px; font-size: 17px; font-weight: 800; min-height: 52px; }
QSpinBox { font-size: 16px; padding: 3px; }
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
        self.set(3, '', '')

    def set(self, status, product, expected):
        text, color = STATUS.get(status, ('?', '#6b7280'))
        self.setStyleSheet(f'#slot {{ background: {color}; }}')
        self.state.setText(text)
        self.info.setText(' · '.join(filter(None, (f'{expected} 자리' if expected else '',
                                                  f'{product} 감지' if product else ''))))


class Window(QMainWindow):
    state_sig = pyqtSignal(object)
    log_sig = pyqtSignal(str)
    hold_sig = pyqtSignal(bool)
    image_sig = pyqtSignal(object)
    status_sig = pyqtSignal(str)
    started_sig = pyqtSignal(str)
    expected_sig = pyqtSignal(object)

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.clients = {}
        self.phase = None
        self.start_pending = False
        self.cells = []
        self.inputs = []
        self.saved_expected = []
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
        shelf, sl = card('판매대', QLabel(f'HOME 감시 · 오배치 {SHELF_CONFIRM_S}초 후 정리 · 빈칸 {SHELF_CONFIRM_S}초 후 보충', objectName='sub'))
        grid = QGridLayout()
        grid.setSpacing(12)
        self.slots = {}
        for k, s in enumerate(reversed(BOXES)):
            self.slots[s] = SlotCard(s)
            grid.addWidget(self.slots[s], k // 2, k % 2)
        sl.addLayout(grid)
        left.addWidget(shelf, 3)
        # 재고·매출
        stock, stl = card('상품별 재고 · 매출')
        stl.addWidget(QLabel('입고 예정 수량을 입력한 뒤 재고 확인을 누르세요.', objectName='sub'))
        self.table = QGridLayout()
        self.table.setHorizontalSpacing(18)
        for c, h in enumerate(('상품', '가격', '판매대 수량', '보관함 수량', '입고 예정 수량')):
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
        self.audit_btn = QPushButton('재고 확인', objectName='primary')
        self.audit_btn.clicked.connect(self.check_stock)
        self.patrol = QPushButton('자동 순찰', objectName='primary')
        self.patrol.clicked.connect(lambda: self.request(Stock, '/planner/start_auto', Stock.Request()))
        self.stop_btn = QPushButton('작업 정지', objectName='stop')
        self.stop_btn.setToolTip('진행 중인 운반을 끝내고 HOME으로 복귀합니다.')
        self.stop_btn.clicked.connect(lambda: self.request(Trigger, '/planner/stop', Trigger.Request()))
        for button in (self.audit_btn, self.patrol, self.stop_btn):
            btns.addWidget(button, 1)
        ll.addLayout(btns)
        right.addWidget(logc, 4)
        body.addLayout(right, 6)
        outer.addLayout(body, 1)
        self.setCentralWidget(root)

        self.state_sig.connect(self.show_state)
        self.log_sig.connect(self.add_log)
        self.hold_sig.connect(self.show_hold)
        self.image_sig.connect(self.show_image)
        self.status_sig.connect(self.show_phase)
        self.started_sig.connect(self.on_started)
        self.expected_sig.connect(self.show_expected)
        self.last_image = None
        self.camera_timer = QTimer(self, interval=500, timeout=self.check_image)
        self.camera_timer.start()
        self.update_controls()
        self.show_hold(None)
        self.robot_chip.setText('로봇: 대기')
        self.robot_chip.setStyleSheet('background: #64748b;')

    def show_image(self, img):
        self.last_image = time.monotonic()
        self.cam.setPixmap(QPixmap.fromImage(img).scaled(
            self.cam.size(), Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))

    def check_image(self):
        if self.last_image is not None and time.monotonic() - self.last_image > 1.5:
            self.cam.setText('카메라 영상 대기')
            self.last_image = None

    def request(self, srv, name, req):
        if name not in self.clients:
            self.clients[name] = self.node.create_client(srv, name)
        client = self.clients[name]
        if not client.service_is_ready() and not client.wait_for_service(timeout_sec=.3):
            self.add_log('[오류] 작업 서비스 연결 대기')
            return
        self.start_pending = True
        self.update_controls()

        def received(future):
            try:
                reply = future.result()
                self.started_sig.emit(reply.message if reply.success else f'[오류] {reply.message}')
            except Exception as exc:
                self.started_sig.emit(f'[오류] {exc}')
        client.call_async(req).add_done_callback(received)

    def check_stock(self):
        self.request(Stock, '/planner/check_stock', Stock.Request(quantities=[w.value() for w in self.inputs]))

    def show_expected(self, quantities):
        self.saved_expected = list(quantities)
        for widget, value in zip(self.inputs, self.saved_expected):
            widget.setValue(value)
        self.update_controls()

    def on_started(self, message):
        self.start_pending = False
        self.add_log(message)
        self.update_controls()

    def show_phase(self, phase):
        self.phase = phase
        labels = {'NEEDS_AUDIT': '입고 확인 대기', 'AUDIT': '입고 수량 확인 중', 'IDLE': '재고 확인 완료',
                  'STARTING': '자동 순찰 준비', 'AUTO_WAIT': '자동 순찰 · 판매대 감시', 'SHELF': '정리·보충 중',
                  'STOPPING': '작업 정지 · HOME 복귀 중', 'ERROR': '작업 실패 · 로그 확인',
                  'AUDIT_ERROR': '재고 확인 미완료 · 로그 확인'}
        self.robot_chip.setText(f'로봇 · {labels.get(phase, phase)}')
        color = '#dc2626' if phase in ('ERROR', 'AUDIT_ERROR') else '#2563eb'
        self.robot_chip.setStyleSheet(f'background: {color};')
        self.update_controls()

    def update_controls(self):
        ready = self.phase in ('IDLE', 'NEEDS_AUDIT', 'ERROR', 'AUDIT_ERROR') and not self.start_pending
        values = [w.value() for w in self.inputs]
        entered = len(values) == len(SLOTS) and all(n >= 0 for n in values)
        for w in self.inputs:
            w.setEnabled(ready)
        self.audit_btn.setEnabled(ready and entered)
        self.patrol.setEnabled(ready and self.phase in ('IDLE', 'ERROR') and entered and values == self.saved_expected)
        self.stop_btn.setEnabled(self.phase is not None and self.phase != 'STOPPING')

    def add_log(self, text):
        item = QListWidgetItem(f'{time.strftime("%H:%M:%S")}  {text}')
        if text.startswith(('[입고 불일치]', '[오류]', '[작업 실패]')):
            item.setForeground(QColor('#b91c1c'))
        self.log.insertItem(0, item)
        if self.log.count() > 300:
            self.log.takeItem(self.log.count() - 1)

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
            if s.slot in self.slots:
                self.slots[s.slot].set(s.status, name(s.product_id), name(BOXES.index(s.slot)))
        rows = len(msg.product_names)
        if not self.cells:
            for i in range(rows):
                cells = [QLabel(objectName='td') for _ in range(4)]
                for c, w in enumerate(cells):
                    self.table.addWidget(w, i + 1, c)
                self.cells.append(cells)
                field = QSpinBox()
                field.setRange(-1, 2**31 - 1)
                field.setSpecialValueText('입력')
                field.setValue(self.saved_expected[i] if i < len(self.saved_expected) else -1)
                field.setAccessibleName(f'{self.names[i]} 입고 예정 수량')
                field.valueChanged.connect(self.update_controls)
                self.inputs.append(field)
                self.table.addWidget(field, i + 1, 4)
        for i, cells in enumerate(self.cells):
            shelf, supply = msg.displayed[i], msg.box_stock[i]
            vals = (msg.product_names[i], f'{msg.prices[i]:,}원',
                    f'{shelf}개' if shelf >= 0 else '확인 전',
                    f'{SLOTS[i]} · {supply}개' if supply >= 0 else f'{SLOTS[i]} · 확인 전')
            for w, v in zip(cells, vals):
                w.setText(v)
        self.sales_n.setText(f'판매 {msg.sales_count}건')
        self.sales_amount.setText(f'{msg.sales_amount:,}원')
        self.update_controls()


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
    node.create_subscription(Int32MultiArray, '/planner/expected_stock', lambda m: win.expected_sig.emit(list(m.data)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, '/planner/log', lambda m: win.log_sig.emit(m.data), 50)
    node.create_subscription(String, '/planner/status', lambda m: win.status_sig.emit(m.data), 10)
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
