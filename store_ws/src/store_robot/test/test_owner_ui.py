from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')


def test_inventory_shows_latest_camera_counts_and_checks_intake_from_operator_input(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt6.QtWidgets import QApplication
    from store_robot.owner_ui import Window
    from store_robot_interfaces.msg import SlotState, StoreState

    app = QApplication.instance() or QApplication([])
    win = Window(Mock())
    msg = StoreState(product_names=['물', '우유', '차', '커피'], prices=[1000]*4, displayed=[1]*4,
                     box_stock=[2]*4, slots=[SlotState(slot='BOX1', status=2, product_id=3)])
    win.show_state(msg)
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
