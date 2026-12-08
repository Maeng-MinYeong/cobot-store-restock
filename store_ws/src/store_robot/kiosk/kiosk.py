"""고객용 키오스크 화면

  ~/.venvs/kiosk/bin/python kiosk.py --host <사장용 PC IP> [--camera 0] [--fullscreen]
"""
import argparse
import os
import sys
import threading
import time
import uuid

import cv2
import yaml
from PyQt6.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt6.QtGui import QImage, QPixmap
from PyQt6.QtWidgets import (QApplication, QDialog, QFrame, QHBoxLayout, QLabel, QMainWindow, QPushButton, QScrollArea,
                             QSizePolicy, QStackedWidget, QVBoxLayout, QWidget)

from kiosk_core import Link, Scanner
from kiosk_logic import CASES_PER_PRODUCT, add_scanned, total

HERE = os.path.dirname(os.path.abspath(__file__))
HINT = '상품 케이스 뒷면의 마커를 사각형 안에 보여 주세요'
FAIL_TEXT = {                           # 서버 응답 -> 손님에게 보일 문구
    'OUT_OF_STOCK': '판매대에서 확인되지 않은 상품입니다',
    'UNKNOWN_PRODUCT': '등록되지 않은 상품입니다',
    'BAD_REQUEST': '결제 요청을 처리하지 못했습니다',
}

STYLE = """
QMainWindow, #root { background: #f3f5f9; }
QLabel { color: #1f2937; }
#title { font-size: 26px; font-weight: 800; }
#chip, QPushButton#chip { border-radius: 14px; padding: 6px 14px; font-size: 15px; font-weight: 600; color: white; }
#card { background: white; border-radius: 18px; }
#camera { background: #111827; border-radius: 14px; }
#hint { font-size: 17px; color: #4b5563; }
#cartTitle { font-size: 22px; font-weight: 800; }
QScrollArea, #cartList { background: transparent; }
#empty { font-size: 17px; color: #9ca3af; }
#row { background: #f8fafc; border-radius: 12px; }
#rowName { font-size: 19px; font-weight: 700; }
#rowPrice { font-size: 19px; font-weight: 700; color: #111827; }
#qty { font-size: 20px; font-weight: 800; min-width: 34px; }
#step { background: #e5e7eb; border-radius: 18px; font-size: 22px; font-weight: 800; min-width: 36px; min-height: 36px; }
#totalLabel { font-size: 18px; color: #6b7280; }
#total { font-size: 38px; font-weight: 900; color: #1d4ed8; }
#pay { background: #2563eb; color: white; border-radius: 16px; font-size: 26px; font-weight: 800; min-height: 72px; }
#pay:disabled { background: #93c5fd; }
#clear { background: #e5e7eb; color: #374151; border-radius: 16px; font-size: 18px; font-weight: 700; min-height: 72px; }
#card { border-radius: 14px; font-size: 18px; font-weight: 700; min-height: 52px; color: white; }
#popup { background: white; border-radius: 20px; }
#popupTitle { font-size: 30px; font-weight: 900; color: #dc2626; }
#popupBody { font-size: 19px; color: #4b5563; }
#resultIcon { font-size: 110px; font-weight: 900; }
#resultTitle { font-size: 40px; font-weight: 900; }
#resultBody { font-size: 20px; color: #4b5563; }
"""


class CameraWorker(QThread):
    frame = pyqtSignal(QImage)
    added = pyqtSignal(list)
    person = pyqtSignal(bool)
    ended = pyqtSignal()

    def __init__(self, source, pose_model, detect_people=False):
        super().__init__()
        self.source, self.pose_model, self.running = source, pose_model, True
        self.detect_people = detect_people

    def run(self):
        cap = cv2.VideoCapture(self.source)
        scanner = Scanner(self.pose_model)
        is_file = isinstance(self.source, str)
        fps = cap.get(cv2.CAP_PROP_FPS) or 30
        n = 0
        while self.running:
            ok, img = cap.read()
            if not ok:
                break
            now = n / fps if is_file else time.monotonic()
            scanner.detect_people = self.detect_people
            img, new, person = scanner.process(img, now)
            n += 1
            rgb = cv2.cvtColor(img if is_file else cv2.flip(img, 1), cv2.COLOR_BGR2RGB)
            self.frame.emit(QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0],
                                   QImage.Format.Format_RGB888).copy())
            if new:
                self.added.emit(new)
            self.person.emit(person)
            if is_file:
                time.sleep(1 / fps)
        cap.release()
        self.ended.emit()


class CartRow(QFrame):
    def __init__(self, name, qty, amount, on_minus, on_plus):
        super().__init__(objectName='row')
        lay = QHBoxLayout(self)
        lay.setContentsMargins(16, 10, 16, 10)
        lay.addWidget(QLabel(name, objectName='rowName'), 1)
        minus = QPushButton('−', objectName='step')
        minus.clicked.connect(on_minus)
        q = QLabel(str(qty), objectName='qty')
        q.setAlignment(Qt.AlignmentFlag.AlignCenter)
        plus = QPushButton('+', objectName='step')
        plus.clicked.connect(on_plus)
        price = QLabel(f'{amount:,}원', objectName='rowPrice')
        price.setMinimumWidth(110)
        price.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        for w in (minus, q, plus, price):
            lay.addWidget(w)


class Kiosk(QMainWindow):
    pay_done = pyqtSignal(str, dict, str)

    def __init__(self, args):
        super().__init__()
        self.args = args
        products = yaml.safe_load(open(args.store_yaml, encoding='utf-8'))['products']
        self.names = {p['id']: p['name'] for p in products}
        self.prices = {p['id']: p['price'] for p in products}
        self.cart = {}
        self.scanned = set()
        self.order = None
        self.video_done = False
        self.person = False
        self.card_in = args.card            # 카드 꽂힘 여부 (시연용 스위치)
        self.link = Link(args.host)
        self.shot_no = 0
        self.setWindowTitle('무인 계산대')
        self.resize(1280, 720)
        self.setStyleSheet(STYLE)
        self.stack = QStackedWidget()
        self.stack.addWidget(self.build_main())
        self.stack.addWidget(self.build_result())
        self.setCentralWidget(self.stack)
        self.pay_done.connect(self.show_result)
        self.status_timer = QTimer(self, timeout=self.update_status, interval=500)
        self.status_timer.start()
        self.worker = CameraWorker(args.video or args.camera, args.pose_model, args.people)
        self.worker.frame.connect(self.show_frame)
        self.worker.added.connect(self.add_items)
        self.worker.person.connect(self.set_person)
        self.worker.ended.connect(self.on_video_end)
        self.worker.start()
        self.refresh_cart()
        self.update_status()

    def build_main(self):
        root = QWidget(objectName='root')
        outer = QVBoxLayout(root)
        outer.setContentsMargins(24, 18, 24, 24)
        top = QHBoxLayout()
        top.addWidget(QLabel('무인 계산대', objectName='title'))
        top.addStretch()
        self.person_chip = QPushButton(objectName='chip')   # 고객 인식 켜기/끄기 (시연용, 로봇에는 알리지 않음)
        self.person_chip.clicked.connect(self.toggle_people)
        self.conn_chip = QLabel(objectName='chip')
        top.addWidget(self.person_chip)
        top.addWidget(self.conn_chip)
        outer.addLayout(top)

        body = QHBoxLayout()
        body.setSpacing(20)
        left = QFrame(objectName='card')
        ll = QVBoxLayout(left)
        ll.setContentsMargins(16, 16, 16, 16)
        self.camera = QLabel(objectName='camera')
        self.camera.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.camera.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        ll.addWidget(self.camera, 1)
        self.hint = QLabel(HINT, objectName='hint')
        self.hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        ll.addWidget(self.hint)
        body.addWidget(left, 3)

        right = QFrame(objectName='card')
        rl = QVBoxLayout(right)
        rl.setContentsMargins(20, 20, 20, 20)
        rl.addWidget(QLabel('장바구니', objectName='cartTitle'))
        holder = QWidget(objectName='cartList')
        self.rows = QVBoxLayout(holder)
        self.rows.setSpacing(10)
        scroll = QScrollArea(widgetResizable=True, frameShape=QFrame.Shape.NoFrame)
        scroll.setWidget(holder)
        rl.addWidget(scroll, 1)
        tl = QHBoxLayout()
        tl.addWidget(QLabel('합계', objectName='totalLabel'))
        tl.addStretch()
        self.total = QLabel(objectName='total')
        tl.addWidget(self.total)
        rl.addLayout(tl)
        self.card_btn = QPushButton(objectName='card')     # 카드 꽂힘/없음 스위치 (시연용)
        self.card_btn.clicked.connect(self.toggle_card)
        rl.addWidget(self.card_btn)
        self.update_card()
        bl = QHBoxLayout()
        clear = QPushButton('비우기', objectName='clear')
        clear.clicked.connect(self.clear_cart)
        self.pay_btn = QPushButton('결제하기', objectName='pay')
        self.pay_btn.clicked.connect(self.pay)
        bl.addWidget(clear, 1)
        bl.addWidget(self.pay_btn, 2)
        rl.addLayout(bl)
        body.addWidget(right, 2)
        outer.addLayout(body, 1)
        return root

    def build_result(self):
        page = QWidget(objectName='root')
        lay = QVBoxLayout(page)
        lay.addStretch()
        self.r_icon = QLabel(objectName='resultIcon')
        self.r_title = QLabel(objectName='resultTitle')
        self.r_body = QLabel(objectName='resultBody')
        for w in (self.r_icon, self.r_title, self.r_body):
            w.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lay.addWidget(w)
        self.r_retry = QPushButton('다시 시도', objectName='pay')
        self.r_retry.setFixedWidth(320)
        self.r_retry.clicked.connect(self.pay)
        self.r_back = QPushButton('돌아가기', objectName='clear')
        self.r_back.setFixedWidth(320)
        self.r_back.clicked.connect(lambda: self.stack.setCurrentIndex(0))
        for b in (self.r_retry, self.r_back):
            lay.addWidget(b, alignment=Qt.AlignmentFlag.AlignHCenter)
        lay.addStretch()
        return page

    def show_frame(self, img):
        self.camera.setPixmap(QPixmap.fromImage(img).scaled(
            self.camera.size(), Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation))

    def set_person(self, person):
        if person != self.person:
            print(f'고객 {"감지됨" if person else "없음"}', flush=True)
        self.person = person

    def toggle_people(self):
        self.worker.detect_people = not self.worker.detect_people
        print(f'고객 인식 {"켜짐" if self.worker.detect_people else "꺼짐"}', flush=True)
        self.update_status()

    def update_status(self):
        ok = self.link.connected
        self.conn_chip.setText('● 서버 연결됨' if ok else '● 서버 연결 안 됨')
        self.conn_chip.setStyleSheet(f'background: {"#16a34a" if ok else "#dc2626"};')
        if not self.worker.detect_people:
            text, color = '고객 인식 꺼짐', '#9ca3af'
        elif self.person:
            text, color = '고객 인식 켜짐 · 고객 감지됨', '#f59e0b'
        else:
            text, color = '고객 인식 켜짐 · 고객 없음', '#0ea5e9'
        self.person_chip.setText(text)
        self.person_chip.setStyleSheet(f'background: {color};')

    def add_items(self, ids):
        if self.stack.currentIndex() != 0:
            return
        for pid in add_scanned(self.cart, self.scanned, ids):
            self.hint.setText(f'✔  {self.names[pid]} 담았습니다')
            print(f'담음: {self.names[pid]}', flush=True)
        self.order = None
        self.refresh_cart()
        self.shot('scan')

    def change(self, pid, d):
        self.cart[pid] = self.cart.get(pid, 0) + d
        if self.cart[pid] <= 0:
            del self.cart[pid]
            self.scanned -= set(range(pid * CASES_PER_PRODUCT, (pid + 1) * CASES_PER_PRODUCT))
        self.order = None
        self.refresh_cart()

    def clear_cart(self):
        self.cart, self.order, self.scanned = {}, None, set()
        self.hint.setText(HINT)
        self.refresh_cart()

    def refresh_cart(self):
        while self.rows.count():
            w = self.rows.takeAt(0).widget()
            if w:
                w.deleteLater()
        if not self.cart:
            empty = QLabel('담긴 상품이 없습니다', objectName='empty')
            empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.rows.addWidget(empty)
        for pid, qty in sorted(self.cart.items()):
            self.rows.addWidget(CartRow(self.names[pid], qty, self.prices[pid] * qty,
                                        lambda _=0, p=pid: self.change(p, -1), lambda _=0, p=pid: self.change(p, 1)))
        self.rows.addStretch()
        self.total.setText(f'{total(self.cart, self.prices):,}원')
        self.pay_btn.setEnabled(bool(self.cart))

    def toggle_card(self):
        self.card_in = not self.card_in
        print(f'카드 {"꽂힘" if self.card_in else "없음"}', flush=True)
        self.update_card()

    def update_card(self):
        self.card_btn.setText('카드 꽂힘' if self.card_in else '카드 없음 · 눌러서 꽂기')
        self.card_btn.setStyleSheet(f'background: {"#16a34a" if self.card_in else "#9ca3af"};')

    def no_card_popup(self):
        """카드가 없으면 결제 불가. 닫기를 누르거나 2초 뒤 저절로 닫히고 장바구니는 그대로"""
        box = QDialog(self, objectName='popup')
        box.setWindowFlags(Qt.WindowType.Dialog | Qt.WindowType.FramelessWindowHint)
        box.setModal(True)
        lay = QVBoxLayout(box)
        lay.setContentsMargins(40, 32, 40, 28)
        for text, name in (('결제할 수 없습니다', 'popupTitle'),
                           ('카드가 꽂혀 있지 않습니다.\n카드를 꽂은 뒤 다시 결제해 주세요.', 'popupBody')):
            label = QLabel(text, objectName=name)
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lay.addWidget(label)
        close = QPushButton('닫기', objectName='clear')
        close.clicked.connect(box.accept)
        lay.addWidget(close)
        QTimer.singleShot(2000, box.accept)
        box.finished.connect(lambda: print('결제 불가 팝업 닫힘', flush=True))
        print('카드 없음 -> 결제 불가', flush=True)
        box.open()
        self.shot('nocard', box)

    def pay(self):
        if not self.cart:
            return
        if not self.card_in:
            self.no_card_popup()
            return
        self.order = self.order or uuid.uuid4().hex[:10]
        self.pay_btn.setEnabled(False)
        self.r_retry.setEnabled(False)
        cart, order = dict(self.cart), self.order

        def work():
            try:
                self.pay_done.emit(order, self.link.pay(order, cart), '')
            except ConnectionError as exc:
                self.pay_done.emit(order, {}, str(exc))
        threading.Thread(target=work, daemon=True).start()

    def show_result(self, order, results, error):
        fails = {p: r for p, r in results.items() if r not in ('OK', 'DUP')}
        ok = not error and not fails
        if ok:
            self.r_icon.setText('✔')
            self.r_icon.setStyleSheet('color: #16a34a;')
            self.r_title.setText('결제가 완료되었습니다')
            self.r_body.setText(f'주문번호 {order}  ·  {total(self.cart, self.prices):,}원\n'
                                '감사합니다. 잠시 후 처음 화면으로 돌아갑니다.')
            self.cart, self.order, self.scanned = {}, None, set()
            self.refresh_cart()
            self.hint.setText(HINT)
            QTimer.singleShot(3000, lambda: self.stack.setCurrentIndex(0))
        else:
            self.r_icon.setText('!')
            self.r_icon.setStyleSheet('color: #dc2626;')
            self.r_title.setText('결제하지 못했습니다')
            why = error or '\n'.join(f'{self.names[p]}: {FAIL_TEXT.get(r, r)}' for p, r in fails.items())
            self.r_body.setText(f'{why}\n직원에게 문의하거나 다시 시도해 주세요.')
        self.r_retry.setVisible(not ok)
        self.r_retry.setEnabled(True)
        self.r_back.setVisible(not ok)
        self.stack.setCurrentIndex(1)
        print(f'결제 {order}: {results or error}', flush=True)
        self.pay_btn.setEnabled(bool(self.cart))
        self.shot('result')
        if self.args.pay_on_end and self.video_done:
            QTimer.singleShot(800, self.close)

    def on_video_end(self):
        if self.args.pay_on_end:
            self.video_done = True
            QTimer.singleShot(300, self.pay if self.cart else self.close)

    def shot(self, tag, popup=None):
        if self.args.shots:
            os.makedirs(self.args.shots, exist_ok=True)
            self.shot_no += 1
            QTimer.singleShot(200, lambda n=self.shot_no: self.grab().save(
                os.path.join(self.args.shots, f'{n:02d}_{tag}.png')))
            if popup is not None:
                QTimer.singleShot(200, lambda n=self.shot_no: popup.grab().save(
                    os.path.join(self.args.shots, f'{n:02d}_{tag}_popup.png')))

    def closeEvent(self, e):
        self.worker.running = False
        self.worker.wait(2000)
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--video')
    ap.add_argument('--fullscreen', action='store_true')
    ap.add_argument('--card', action='store_true', help='카드를 꽂은 상태로 시작 (화면 스위치로도 바꿈)')
    ap.add_argument('--people', action='store_true', help='고객 인식을 켠 채로 시작 (화면 버튼으로도 켜고 끔)')
    ap.add_argument('--pay-on-end', action='store_true')
    ap.add_argument('--shots')
    ap.add_argument('--store-yaml', default=os.path.join(HERE, '..', 'config', 'store.yaml'))
    ap.add_argument('--pose-model', default=os.path.join(HERE, 'models', 'pose_landmarker_lite.task'))
    args = ap.parse_args()
    app = QApplication(sys.argv)
    w = Kiosk(args)
    w.showFullScreen() if args.fullscreen else w.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
