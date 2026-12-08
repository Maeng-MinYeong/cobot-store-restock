from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

pytest.importorskip('rclpy')
from store_robot.safety import HandWatch, Safety
from store_robot.table_hands import TableRegion


def test_fingertip_crosses_roi_even_with_wrist_outside():
    roi = TableRegion({'image_size': [640, 480], 'table_roi': [[0, 157], [639, 135], [639, 479], [0, 479]]})
    hand = [SimpleNamespace(x=.4, y=.1)] * 21
    assert not roi.overlaps_hand([]) and not roi.overlaps_hand([hand])
    hand[8] = SimpleNamespace(x=.45, y=.36)
    assert roi.overlaps_hand([hand])


def test_release_needs_continuous_new_frames_after_hand_or_lost_camera():
    watch = HandWatch()
    assert watch.state(0) == 'OFF'
    watch.enabled = True
    watch.reset(100)
    def frame(ms, present=False):
        now = 100 + ms * 1_000_000
        watch.observe(now, now, present)
        return watch.state(now)
    assert frame(0) == 'WAITING'
    assert frame(100, True) == 'HAND'
    assert [frame(ms) for ms in (200, 600, 1000, 1200)] == ['CLEARING'] * 3 + ['CLEAR']
    assert watch.state(1_800_000_100) == 'WAITING'
    assert frame(1900) == 'CLEARING'
    watch.observe(100, 1_900_000_100, False)
    assert frame(2000, True) == 'HAND'


def test_resume_only_an_acknowledged_pause_after_all_inputs_clear():
    safety = Mock(pending=None, paused=False, off_held=False, hold=None, hand_status=None,
                  person=False, last_msg=None, last_seen=float('-inf'))
    safety.get_parameter.side_effect = lambda name: SimpleNamespace(value={'require_kiosk': False, 'clear_s': 3.}[name])
    def tick(status):
        safety.hand.state.return_value = status
        Safety.tick(safety)
    def ack(op, **kw):
        future = Mock()
        future.result.return_value = SimpleNamespace(success=True, **kw)
        safety.pending = op, future, 0.
    safety.send.side_effect = lambda op: setattr(safety, 'pending', (op, Mock(), 0.))
    tick('OFF')
    safety.send.assert_not_called()
    tick('HAND')
    ack('state', robot_state=2)
    tick('HAND')
    assert safety.hold and safety.send.call_args == call('pause')
    ack('pause')
    tick('WAITING')
    assert safety.paused and safety.hold
    safety.person = True
    tick('CLEAR')
    assert safety.send.call_args == call('pause')
    safety.person = False
    tick('CLEAR')
    ack('state', robot_state=2)
    tick('CLEAR')
    assert safety.send.call_args == call('resume') and safety.hold
    ack('resume')
    tick('CLEAR')
    assert not safety.hold and not safety.paused
