from unittest.mock import Mock
import time

import pytest

pytest.importorskip('rclpy')


def test_inventory_shows_latest_camera_counts_and_checks_intake_from_operator_input(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt6.QtWidgets import QApplication
    from store_robot.owner_ui import Window
    from store_robot_interfaces.msg import Sale, SlotState, StoreState

    app = QApplication.instance() or QApplication([])
    win = Window(Mock())
    msg = StoreState(product_names=['물', '우유', '차', '커피'], prices=[1000]*4, displayed=[1]*4,
                     box_stock=[2]*4, slots=[SlotState(slot='BOX1', status=2, product_id=3)])
    win.show_state(msg)
    win.sale_sig.emit(Sale(order_id='b14ffacb02-1', product_id=1, qty=1))
    assert win.log.item(0).text().endswith('결제 OK · 우유 1개 · 주문 b14ffacb02-1')
    win.show_phase('IDLE')
    assert '커피 감지' in win.slots['BOX1'].info.text() and '물 자리' in win.slots['BOX1'].info.text()
    assert [win.table.itemAtPosition(0, i).widget().text() for i in (2, 3)] == ['판매대 수량', '보관함 수량']
    win.show_phase('NEEDS_AUDIT')
    assert not win.audit_btn.isEnabled() and not win.patrol.isEnabled()
    for field, value in zip(win.inputs, [3, 0, 2, 1]):
        field.setValue(value)
    for count in [3, 3, 2, 0, -1]:
        msg.box_stock[1] = count
        win.show_state(msg)
        assert win.cells[1][3].text() == ('S2 · 확인 전' if count < 0 else f'S2 · {count}개')
        assert win.inputs[1].value() == 0
    win.audit_btn.click()
    assert win.node.create_client.call_args.args[1] == '/planner/check_stock'
    assert list(win.node.create_client.return_value.call_async.call_args.args[0].quantities) == [3, 0, 2, 1]
    win.on_started('접수')
    win.show_expected([3, 0, 2, 1])
    win.show_phase('AUDIT')
    assert not win.audit_btn.isEnabled() and not win.patrol.isEnabled()
    win.add_log('[입고 불일치] 상품0 · 1개 부족 · 추가 주문 필요')
    assert win.log.item(0).foreground().color().name() == '#b91c1c'
    win.show_phase('IDLE')
    win.patrol.click()
    assert win.node.create_client.call_args.args[1] == '/planner/start_auto'
    win.on_started('접수')
    win.show_phase('AUTO_WAIT')
    assert not win.patrol.isEnabled() and not win.audit_btn.isEnabled()
    win.stop_btn.click()
    assert win.node.create_client.call_args.args[1] == '/planner/stop'
    win.close()
    app.processEvents()


def test_camera_previews_and_table_outline_are_independent(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt6.QtGui import QColor, QImage
    from PyQt6.QtWidgets import QApplication
    from store_robot.owner_ui import Window, draw_table_roi

    app = QApplication.instance() or QApplication([])
    win = Window(Mock())
    frame = QImage(80, 60, QImage.Format.Format_RGB888)
    frame.fill(QColor('black'))
    table = {'image_size': [160, 120], 'table_roi': [[0, 40], [159, 40], [159, 119], [0, 119]]}
    top = frame.copy()
    assert draw_table_roi(top, table)
    assert top.pixelColor(40, 20) == QColor('#41ffc4')
    assert top.pixelColor(40, 30) == frame.pixelColor(40, 20) == QColor('black')
    assert not draw_table_roi(QImage(80, 50, frame.format()), table)
    win.show()
    app.processEvents()
    win.image_sig.emit('top', top)
    win.image_sig.emit('wrist', frame)
    win.last_image['wrist'] -= 2
    win.check_image()
    assert win.camera_labels['wrist'].text() == '영상 연결 대기'
    assert not win.camera_labels['top'].pixmap().isNull()
    win.close()


def test_sales_reset_requires_confirmation_and_displays_server_reply(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt6.QtCore import QTimer
    from PyQt6.QtWidgets import QApplication, QMessageBox
    from std_srvs.srv import Trigger
    from store_robot.owner_ui import Window

    app = QApplication.instance() or QApplication([])
    win = Window(Mock())
    request = Mock(return_value=Trigger.Response(success=True, message='매출 초기화 완료'))
    monkeypatch.setattr('store_robot.owner_ui.call', request)

    def choose(role):
        dialog = app.activeModalWidget()
        next(b for b in dialog.buttons() if dialog.buttonRole(b) == role).click()

    QTimer.singleShot(0, lambda: choose(QMessageBox.ButtonRole.RejectRole))
    win.reset_sales_btn.click()
    request.assert_not_called()
    QTimer.singleShot(0, lambda: choose(QMessageBox.ButtonRole.AcceptRole))
    win.reset_sales_btn.click()
    deadline = time.monotonic() + 2.
    while not win.reset_sales_btn.isEnabled() and time.monotonic() < deadline:
        app.processEvents()
        time.sleep(.01)
    request.assert_called_once_with(win.node, win.clients, Trigger, '/store/reset_sales', timeout=5.)
    assert win.reset_sales_btn.isEnabled()
    assert win.log.item(0).text().endswith('매출 초기화 완료')
    win.close()
