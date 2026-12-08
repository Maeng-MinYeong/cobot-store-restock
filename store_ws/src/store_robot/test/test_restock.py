from types import SimpleNamespace
import threading
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip('rclpy')
from store_robot.logic import BOXES, MissedGrasp, case_ids
from store_robot.home_roi import ShelfWatch
from store_robot.restock_vision import BITE_M, CLEAR_M, OBSERVE_Z_M, TIP_M, RestockCamera
from store_robot.robot_link import RobotLink
from store_robot.task_planner import TaskPlanner


class ShelfSimulation(TaskPlanner):
    """물체 상태는 PLACE가 실제로 호출될 때만 바뀐다."""
    def __init__(self, tmp_path, markers):
        self.items = dict(zip(BOXES, markers))
        self.items['DROP'] = -1
        self.held = None
        self.pose = 'HOME'
        self.occluded = set()
        self.auto = True
        self.control = threading.Lock()
        self.stop_requested = threading.Event()
        self.in_transfer = False
        self.awaiting_home = {}
        self.drop_file = tmp_path / 'drop.yaml'
        self.record = Mock()
        self.log = Mock()
        self.steps = []
        self.publish_layout = Mock()
        self.get_clock = Mock()
        self.layout_changed = threading.Condition()
        self.watch = ShelfWatch()
        self.shelf_job = False
        self.available_boxes = set(BOXES)
        self.audited = True

    def sustained_layout(self):
        layout = {b: -1 if b in self.occluded else self.items[b] for b in BOXES}
        self.watch.clear()
        for tick in range(33):
            self.watch.update(layout, tick * 500_000_000)
        return self.watch.ready()

    def patrol(self, due=None):
        if due is None:
            due = self.sustained_layout()
            self.available_boxes = {b for i, b in enumerate(BOXES) if self.items.get(f'S{i+1}', -1) >= 0}
        return super().patrol(due)

    def observe_home(self):
        self.robot_task('HOME', '')
        for b in BOXES:
            if b not in self.occluded and self.items[b] >= 0:
                self.awaiting_home.pop(b, None)
        return {b: -1 if b in self.occluded else self.items[b] for b in BOXES}

    def look(self, place):
        self.robot_task('LOOK', place)
        mid = self.items.get(place, -1)
        return {mid} if mid >= 0 else set()

    def robot_task(self, kind, place, *, marker_id=-1):
        self.steps.append((kind, place))
        if kind in ('LOOK', 'HOME'):
            self.pose = place or 'HOME'
        elif kind in ('PICK', 'PICK_VISIBLE'):
            self.in_transfer = True
            if kind == 'PICK':
                assert marker_id == self.items[place]
            assert self.pose == place and self.held is None and self.items[place] >= 0
            self.held, self.items[place] = self.items[place], -1
            return str(self.held)
        elif kind == 'PLACE':
            assert self.pose == place and self.items[place] == -1 and self.held is not None
            self.items[place], self.held = self.held, None


def check_home_route(steps):
    assert steps[0] == steps[-1] == ('HOME', '')
    for i, (kind, place) in enumerate(steps):
        if kind in ('PICK', 'PICK_VISIBLE'):
            j = next(j for j in range(i+1, len(steps)) if steps[j][0] == 'PLACE')
            assert ('HOME', '') in steps[i+1:j]
            dst = steps[j][1]
            assert steps[j-1:j+3] == [('LOOK', dst), ('PLACE', dst), ('LOOK', dst), ('HOME', '')]


@pytest.mark.parametrize('pid', range(4))
def test_refills_only_empty_roi(tmp_path, pid):
    markers = [0, 3, 6, 9]
    markers[pid] = -1
    sim = ShelfSimulation(tmp_path, markers)
    box, source, mid = BOXES[pid], f'S{pid + 1}', pid*3 + 2
    sim.items[source] = mid
    sim.patrol()
    assert sim.items[box] == mid
    check_home_route(sim.steps)
    sim.record.assert_called_once_with('REFILL', source, box, pid)


@pytest.mark.parametrize('initial,legs', [
    ([3, -1, 6, 9], [('BOX1', 'BOX2')]),
    ([3, 1, 6, 9], [('BOX1', 'DROP'), ('BOX2', 'BOX1'), ('DROP', 'BOX2')]),
    ([3, 6, 9, 1], [('BOX1', 'DROP'), ('BOX4', 'BOX1'), ('BOX3', 'BOX4'),
                     ('BOX2', 'BOX3'), ('DROP', 'BOX2')]),
])
def test_relocates_through_home_without_inventory_change(tmp_path, initial, legs):
    sim = ShelfSimulation(tmp_path, initial)
    sim.patrol()
    moves = [c.args[1:3] for c in sim.record.call_args_list if c.args[0] == 'MOVE']
    assert moves == legs
    assert sim.items['DROP'] == -1 and not sim.drop_file.exists()
    for i, b in enumerate(BOXES):
        assert sim.items[b] < 0 or sim.items[b] in case_ids(i)
    check_home_route(sim.steps)


def test_occupied_drop_unknown_box_and_no_matching_stock(tmp_path):
    sim = ShelfSimulation(tmp_path, [3, 1, 6, 9])
    sim.items['DROP'] = 2
    with pytest.raises(RuntimeError, match='DROP 사용 중'):
        sim.patrol()
    assert all(k not in ('PICK', 'PLACE') for k, _ in sim.steps)
    sim.items.update(BOX1=-1, BOX2=3, BOX3=-2)
    sim.patrol()
    assert not sim.record.called
    sim.items.update(BOX3=6, S1=4)
    sim.patrol()
    sim.record.assert_called_once_with('REFILL', 'S1', 'BOX1', 0, 'NO_STOCK', '재고 마커 미검출')
    assert not any(k == 'PICK_VISIBLE' for k, _ in sim.steps)


def test_recovers_staged_swap_after_restart(tmp_path):
    sim = ShelfSimulation(tmp_path, [-1, 1, 6, 9])
    sim.items['DROP'] = 3
    sim.save_staged(3)
    sim.patrol()
    assert sim.items['BOX1'] == 1 and sim.items['BOX2'] == 3 and sim.items['DROP'] == -1
    assert not sim.drop_file.exists()
    check_home_route(sim.steps)


def test_pending_drop_requires_fresh_confirmation_in_assigned_supply(tmp_path):
    sim = ShelfSimulation(tmp_path, [-1]*4)
    sim.save_staged(9)
    layout = dict.fromkeys(BOXES, -1)
    with pytest.raises(RuntimeError, match='위치 확인 필요'):
        sim.recover_drop(layout)
    assert sim.drop_file.exists()
    sim.items['S4'] = 9
    assert sim.recover_drop(layout) == (None, layout)
    assert not sim.drop_file.exists()
    assert all(k not in ('PICK', 'PLACE') for k, _ in sim.steps)


def test_does_not_stack_when_released_case_is_occluded(tmp_path):
    sim = ShelfSimulation(tmp_path, [-1, 3, 6, 9])
    sim.occluded.add('BOX1')
    sim.items['S1'] = 2
    sim.patrol()
    sim.items['S1'] = 1
    sim.patrol()
    assert sim.items['S1'] == 1 and sim.items['BOX1'] == 2
    sim.items['BOX1'] = -1
    sim.patrol()
    assert sim.items['S1'] == -1 and sim.items['BOX1'] == 1


def test_visible_pick_locks_one_id_and_lifts_before_transfer():
    robot = Mock()
    flange = np.diag([1., -1., -1., 1.])
    robot.flange.return_value = flange
    pose = np.eye(4)
    pose[:3, 3] = [.57, -.09, .15]
    robot.camera.handle.return_value = 5, pose
    assert RobotLink.pick_visible(robot, 'S2') == 5
    assert robot.camera.handle.call_args_list[0].args[1] == {3, 4, 5}
    assert robot.camera.handle.call_args_list[1].args[1] == {5}
    z = [c.args[0][2]/1000 for c in robot.movel.call_args_list]
    assert np.allclose(z, [OBSERVE_Z_M, .15+TIP_M+CLEAR_M, .15+TIP_M-BITE_M,
                           .15+TIP_M-BITE_M+CLEAR_M, OBSERVE_Z_M])
    assert [c.kwargs for c in robot.movel.call_args_list] == [{}, {}, {'arrival_mm': 5.}, {}, {}]
    assert [c.args for c in robot.gripper.call_args_list] == [(False,), (True,)]


def test_handle_uses_aligned_depth_and_rejects_missing_surface():
    def marker(mid):
        return SimpleNamespace(id=mid, pose=SimpleNamespace(
            position=SimpleNamespace(x=0., y=0., z=.31), orientation=SimpleNamespace(x=1., y=0., z=0., w=0.)))
    optical = np.diag([1., -1., -1., 1.])
    optical[2, 3] = .45
    K = np.array([[100, 0, 10], [0, 100, 10], [0, 0, 1]])
    depth = np.full((20, 20), 300, np.uint16)
    camera = Mock()
    camera.frames.return_value = [(optical, K, depth, [marker(2), marker(3)])] * 5
    mid, pose = RestockCamera.handle(camera, optical, case_ids(1), close_view=True)
    assert mid == 3 and np.allclose(pose[:3, 3], [0, 0, .15])
    depth[:] = 0
    with pytest.raises(RuntimeError, match='깊이'):
        RestockCamera.handle(camera, optical, {3}, close_view=True)


def test_planner_uses_only_a_window_after_home_arrival():
    from unittest.mock import MagicMock

    from rclpy.serialization import deserialize_message, serialize_message
    from rclpy.time import Time
    from store_robot_interfaces.msg import HomeLayout

    planner = Mock(layout_changed=MagicMock(), awaiting_home={})
    times = iter([100, 220, 220, 220, 220])
    planner.get_clock.return_value.now.side_effect = lambda: Time(nanoseconds=next(times))
    latest = HomeLayout(marker_ids=[3, -1, 7, 9], first_stamp=Time(nanoseconds=110).to_msg())
    latest.header.stamp = Time(nanoseconds=210).to_msg()
    fresh = deserialize_message(serialize_message(latest), HomeLayout)
    planner.latest_layout = HomeLayout(marker_ids=[0, 3, 6, 9], first_stamp=Time(nanoseconds=90).to_msg())
    planner.latest_layout.header.stamp = latest.header.stamp
    planner.layout_changed.wait.side_effect = lambda _: setattr(planner, 'latest_layout', fresh)
    assert list(TaskPlanner.observe_home(planner).values()) == [3, -1, 7, 9]
    planner.layout_changed.wait.assert_called_once()
    TaskPlanner.publish_layout(planner, *planner.publish_layout.call_args.args)
    slots = planner.pub_slots.publish.call_args.args[0].slots
    assert [(s.status, s.product_id) for s in slots] == [(2, 1), (0, -1), (1, 2), (1, 3)]


def test_idle_home_camera_product_ids_publish_as_ros_integers():
    from threading import Condition, Lock
    from rclpy.time import Time
    from store_robot_interfaces.msg import HomeLayout

    planner = Mock(layout_changed=Condition(), control=Lock(), busy=Lock(), hold=False, failed=False,
                   awaiting_home={}, watch=ShelfWatch(), latest_layout=None, auto=False)
    planner.publish_layout.side_effect = lambda *args: TaskPlanner.publish_layout(planner, *args)
    msg = HomeLayout(marker_ids=[0, 3, -1, -1])
    now = Time(nanoseconds=1_000_000_000)
    msg.header.stamp = now.to_msg()
    planner.get_clock.return_value.now.return_value = now
    TaskPlanner.on_layout(planner, msg)
    assert [s.product_id for s in planner.pub_slots.publish.call_args.args[0].slots] == [0, 1, -1, -1]


@pytest.mark.parametrize('feedback,expected_speeds,fails', [
    ([0., 8., 9.5], [55.], False),                         # 늦게 갱신된 도착값
    ([0., 8., 8., 8., 8., 10.], [55., 10.], False),       # 같은 절대 목표로 저속 보정
    ([0., 8., 8., 8., 8., 8., 8., 8., 8.], [55., 10.], True),
    ([0., 6., 6., 6., 6.], [55.], True),
])
def test_joint_move_rechecks_arrival_and_only_retries_small_errors(feedback, expected_speeds, fails):
    from dsr_msgs2.srv import MoveJoint

    robot = Mock()
    robot.get_parameter.return_value.value = 55.
    robot.joint_angles.side_effect = [np.array([0., angle, 0., 0., 0., 0.]) for angle in feedback]
    target = [0., 10., 0., 0., 0., 0.]
    if fails:
        with pytest.raises(RuntimeError, match='관절 목표 미도달 · J2'):
            RobotLink.movej(robot, target)
    else:
        RobotLink.movej(robot, target)
    commands = [c.kwargs for c in robot.srv.call_args_list if c.args[0] == MoveJoint]
    assert [c['vel'] for c in commands] == expected_speeds
    assert all(c['pos'] == target and c['mode'] == 0 for c in commands)
    robot.wait_correction_ready.assert_called()


@pytest.mark.parametrize('feedback,expected,failed', [
    ([0., 101.85, 101.85, 151.85, 200.], [200., 151.85, 200.], False),
    ([0., 101.85, 200.], [200.], False),
    ([0., 101.85, 101.85, 101.85], [200., 151.85], True),
])
def test_line_move_replans_only_remaining_distance(feedback, expected, failed):
    from store_robot.handeye_math import posx_to_T
    robot = Mock()
    robot.get_parameter.return_value.value = 80.
    robot.flange.side_effect = [posx_to_T([x, 0., 0., 0., 0., 0.]) for x in feedback]
    goal = [195., 0., 0., 0., 0., 0.]
    if failed:
        with pytest.raises(RuntimeError, match='보정 후 미도달'):
            RobotLink.movel(robot, goal, (.005, 0., 0.))
    else:
        RobotLink.movel(robot, goal, (.005, 0., 0.))
    assert [c.args[0][0] for c in robot.line_command.call_args_list] == pytest.approx(expected)


@pytest.mark.parametrize('limit,offset_mm,angle_deg,accepted', [
    (5., 5., .04, True),
    (3., 3.84, .04, False),
    (5., 5.1, .04, False),
    (5., 4.5, 2., False),
])
def test_grip_arrival_rechecks_position_before_accepting(limit, offset_mm, angle_deg, accepted):
    from store_robot.handeye_math import posx_to_T

    robot = Mock()
    robot.get_parameter.return_value.value = 90.
    goal = [100., 0., 0., 0., 0., 0.]
    actual = posx_to_T([100., offset_mm, 0., angle_deg, 0., 0.])
    robot.flange.side_effect = [np.eye(4), actual, actual]
    if accepted:
        RobotLink.movel(robot, goal, arrival_mm=limit)
    else:
        with pytest.raises(RuntimeError, match='경로 또는 방향 이탈'):
            RobotLink.movel(robot, goal, arrival_mm=limit)
    robot.wait_correction_ready.assert_called_once()
    robot.line_command.assert_called_once()


@pytest.mark.parametrize('shelf,expected', [
    ([3, -1, 6, 9], ('MOVE', 'BOX1', 'BOX2', 1)),
    ([0, -1, 6, 9], ('REFILL', 'S2', 'BOX2', 1)),
])
def test_home_monitor_dispatches_only_after_continuous_observation(tmp_path, monkeypatch, shelf, expected):
    from rclpy.time import Time
    from store_robot_interfaces.msg import HomeLayout
    sim = ShelfSimulation(tmp_path, shelf)
    sim.busy = threading.Lock()
    sim.latest_layout = None
    sim.hold = sim.failed = False
    sim.publish_status = Mock()
    start_worker = Mock()
    monkeypatch.setattr('store_robot.task_planner.threading.Thread', start_worker)
    sim.items['S2'] = 4

    def frame(t, ids):
        now = Time(nanoseconds=int((1 + t) * 1e9))
        sim.get_clock.return_value.now.return_value = now
        msg = HomeLayout(marker_ids=ids)
        msg.header.stamp = now.to_msg()
        sim.on_layout(msg)

    seconds = 3
    for tick in range(seconds * 2):
        frame(tick / 2, shelf)
    start_worker.assert_not_called()
    frame(seconds, [0, 3, 6, 9])
    for tick in range(seconds * 2):
        frame(seconds + .5 + tick / 2, shelf)
    start_worker.assert_not_called()
    frame(2 * seconds + .5, shelf)
    start_worker.return_value.start.assert_called_once()
    due = start_worker.call_args.kwargs['kwargs']['due']
    sim.patrol(due)
    sim.record.assert_called_once_with(*expected)
    assert not any(place in ('S1', 'S3', 'S4') for _, place in sim.steps)


def test_line_correction_requires_controller_standby():
    import time
    robot = Mock(goal=None, safety_sample=(False, time.monotonic()))
    robot.srv.side_effect = [SimpleNamespace(robot_state=2), SimpleNamespace(robot_state=1),
                             SimpleNamespace(robot_state=5)]
    RobotLink.wait_correction_ready(robot)
    with pytest.raises(RuntimeError, match='로봇 상태 5'):
        RobotLink.wait_correction_ready(robot)
    robot.line_command.assert_not_called()


def test_overlay_requires_current_home_joints_and_frame():
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Header
    from store_robot.home_roi import HomeWindow
    from store_robot.wrist_vision import WristVision

    from threading import Lock

    vision = Mock(home_j=np.radians([90., -72., 85., 0., 80., -90.]), drop_j=np.zeros(6),
                  window=HomeWindow(), lock=Lock(), supply_j={}, supply_place=None)
    order = [0, 1, 3, 4, 2, 5]
    stamp = Time(nanoseconds=1_000_000_000)
    header = Header(stamp=stamp.to_msg())
    joints = JointState(header=header, name=[f'joint_{i+1}' for i in order],
                        position=[float(vision.home_j[i]) for i in order])
    WristVision.on_joints(vision, joints)
    assert vision.home_stamp == stamp.nanoseconds
    vision.get_clock.return_value.now.return_value = Time(nanoseconds=2_000_000_000)
    WristVision.home_overlay(vision, np.zeros((480, 640, 3), np.uint8), header, [])
    vision.rois.pixels.assert_not_called()
    joints.position[1] += .1
    WristVision.on_joints(vision, joints)
    assert vision.home_stamp is None
    vision.get_clock.return_value.now.return_value = stamp
    WristVision.home_overlay(vision, np.zeros((480, 640, 3), np.uint8), header, [])
    vision.home_pub.publish.assert_not_called()


def test_drop_view_uses_only_markers_in_the_calibrated_tray():
    from ament_index_python.packages import get_package_share_directory
    from pathlib import Path
    from rclpy.time import Time
    from std_msgs.msg import Header
    from store_robot_interfaces.msg import Marker
    from store_robot.home_roi import HomeRois
    from store_robot.wrist_vision import WristVision

    stamp = Time(nanoseconds=1_000_000_000)
    header = Header(stamp=stamp.to_msg())
    rois = HomeRois.load(Path(get_package_share_directory('store_robot')) / 'config' / 'home_rois.yaml')
    vision = Mock(rois=rois, drop_stamp=stamp.nanoseconds)
    vision.get_clock.return_value.now.return_value = stamp
    image = np.zeros((480, 640, 3), np.uint8)
    adjacent = (Marker(id=6), (56.5, 281.))
    target = (Marker(id=5), (391.25, 252.5))
    for inside in (target, (Marker(id=6), target[1])):
        result = WristVision.drop_overlay(vision, image, header, [adjacent, inside])
        assert [m.id for m in result.markers] == [inside[0].id]
    assert not WristVision.drop_overlay(vision, image, header, [adjacent]).markers
    assert WristVision.drop_overlay(vision, image, header, [target, target]) is None
    vision.drop_stamp = None
    assert WristVision.drop_overlay(vision, image, header, [target]) is None


def test_drop_look_requires_three_new_matching_roi_results(monkeypatch):
    from rclpy.time import Time
    from store_robot_interfaces.msg import Marker, MarkerArray
    from std_msgs.msg import Header
    import store_robot.task_planner as planner_module

    monkeypatch.setattr(planner_module.time, 'sleep', lambda _: None)
    planner = Mock()
    planner.get_clock.return_value.now.return_value = Time(nanoseconds=10)
    sequence = [[], [5], [], [5], [5], [5]]
    planner.snapshot.side_effect = [
        MarkerArray(header=Header(stamp=Time(nanoseconds=15+i).to_msg()), markers=[Marker(id=m) for m in ids])
        for i, ids in enumerate(sequence)]
    assert TaskPlanner.visible_ids(planner, drop=True) == {5}
    assert len(planner.snapshot.call_args_list) == len(sequence)
    assert all(call.kwargs == {'drop': True} for call in planner.snapshot.call_args_list)


@pytest.mark.parametrize('source,mid', [('BOX1', 5), ('BOX2', 0), ('BOX3', 10), ('BOX4', 7), ('DROP', 5)])
def test_measured_grasp_tracks_shift_and_turn_and_retracts(source, mid):
    from pathlib import Path
    import yaml
    from scipy.spatial.transform import Rotation
    from store_robot.handeye_math import approach_of, posx_to_T

    places = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/poses.yaml').read_text())['places']
    place = places[source]
    place['approach_x'] = approach_of(place, 80)
    nominal = posx_to_T(place['grip_x'])
    axis = nominal[:3, 2]
    turn = Rotation.from_rotvec(np.radians(18) * axis).as_matrix()
    marker = nominal.copy()
    marker[:3, :3] = turn @ nominal[:3, :3] @ np.diag([1., -1., -1.])
    shift = .033 * nominal[:3, 0] + .012 * nominal[:3, 1]
    marker[:3, 3] += shift + axis * (TIP_M - BITE_M)
    robot = Mock(places=places, max_offset=.03)
    upper = source in ('BOX3', 'BOX4')
    retreat = place['grip_x'].copy()
    retreat[1] -= 400.
    retreat[2] += 10.
    robot.grasp_path.choose.side_effect = lambda box, joints, flange, a, g: (a, g, retreat)
    robot.camera.handle.return_value = mid, marker
    robot.camera.still_at_source.return_value = False
    assert RobotLink.pick_station(robot, source, mid) == mid
    assert robot.grasp_path.choose.called == upper
    assert robot.movej.call_count == (1 if upper else 2)
    assert robot.camera.still_at_source.call_args.kwargs['require_source_in_view'] == upper
    _, ids = robot.camera.handle.call_args.args
    assert ids == {mid}
    assert robot.camera.handle.call_args.kwargs['drop'] is (source == 'DROP')
    assert np.allclose(robot.camera.handle.call_args.kwargs['outward'], -axis)
    assert [c.kwargs for c in robot.movel.call_args_list] == [{}, {'arrival_mm': 5.}, {}]
    before, grasp, after = (posx_to_T(c.args[0]) for c in robot.movel.call_args_list)
    assert np.allclose(grasp[:3, 3], nominal[:3, 3] + shift)
    assert np.allclose(grasp[:3, :3], turn @ nominal[:3, :3])
    assert np.allclose(before[:3, 3], grasp[:3, 3] - .08 * axis)
    assert np.allclose(posx_to_T(retreat) if upper else before, after)
    assert [c.args for c in robot.gripper.call_args_list] == [(False,), (True,)]


def test_unknown_depth_has_no_fixed_pose_fallback():
    robot = Mock(places={'DROP': {'look_j': [0.]*6, 'grip_x': [0., 0., 300., 0., 180., 0.]}})
    robot.camera.handle.side_effect = RuntimeError('깊이 확인 실패')
    with pytest.raises(RuntimeError, match='깊이'):
        RobotLink.pick_station(robot, 'DROP', 5)
    robot.movel.assert_not_called()
    robot.gripper.assert_not_called()


def test_side_facing_marker_uses_depth_along_shelf_approach():
    from store_robot.restock_vision import measured_surface
    K = np.array([[100., 0., 10.], [0., 100., 10.], [0., 0., 1.]])
    # 카메라 광축(+Z)이 로봇 +Y를 보는 진열대 정면 자세.
    camera = np.eye(4)
    camera[:3, :3] = [[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]]
    marker = SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=0., y=0., z=.41), orientation=SimpleNamespace(x=1., y=0., z=0., w=0.)))
    outward = np.array([0., -1., 0.])
    depth = np.full((21, 21), 405, np.uint16)
    pose = measured_surface(camera, K, depth, marker, .09, outward)
    assert np.allclose(pose[:3, 3], [0., .405, 0.])
    assert measured_surface(camera, K, depth, marker, .09) is None
    depth[:] = 555
    assert measured_surface(camera, K, depth, marker, .09, outward) is None


def test_intake_compares_user_quantities_without_filling_shelves(tmp_path):
    sim = ShelfSimulation(tmp_path, [-1]*4)
    sim.intake_file = tmp_path / 'intake.yaml'
    sim.pub_expected = Mock()
    sim.items.update(S1=1, S2=4)
    expected = [2, 0, 0, 0]
    sim.save_intake(expected, False)
    sim.audit_stock(expected)
    assert [p for kind, p in sim.steps if kind == 'LOOK'] == ['S1', 'S2', 'S3', 'S4']
    assert all(k not in ('PICK_VISIBLE', 'PICK', 'PLACE') for k, _ in sim.steps)
    details = [c.args for c in sim.record.call_args_list]
    assert [d[-2] for d in details] == ['MISMATCH', 'MISMATCH', 'OK', 'OK']
    assert '1개 부족 · 추가 주문 필요' in details[0][-1] and '1개 초과' in details[1][-1]
    assert sim.expected == [2, 0, 0, 0]


@pytest.mark.parametrize('stop_after_pick', [False, True])
def test_stop_finishes_only_committed_transfer_then_returns_home(tmp_path, stop_after_pick, monkeypatch):
    from std_srvs.srv import Trigger
    sim = ShelfSimulation(tmp_path, [-1, -1, 6, 9])
    sim.srv_clients = {}
    monkeypatch.setattr('store_robot.task_planner.call',
                        lambda *args, **kw: SimpleNamespace(success=True, quantities=[-1]*4))
    sim.items.update(S1=1, S2=4)
    sim.busy = threading.Lock()
    sim.busy.acquire()
    sim.patrolling = True
    sim.pub_status = Mock()
    sim.get_parameter = Mock(return_value=SimpleNamespace(value=5.))
    robot_task = sim.robot_task

    def execute(kind, place, **kwargs):
        result = robot_task(kind, place, **kwargs)
        if (kind, place) == (('PICK_VISIBLE', 'S1') if stop_after_pick else ('LOOK', 'S1')):
            assert sim.on_stop(None, Trigger.Response()).success
        return result

    sim.robot_task = execute
    sim.run_locked(due=sim.sustained_layout())
    assert sim.pose == 'HOME' and sim.held is None and not sim.busy.locked() and not sim.auto
    assert sim.pub_status.publish.call_args.args[0].data == 'IDLE'
    assert sim.items['S2'] == 4
    if stop_after_pick:
        sim.record.assert_called_once_with('REFILL', 'S1', 'BOX1', 0)
    else:
        assert not any(k.startswith('PICK') for k, _ in sim.steps) and sim.steps[-1] == ('HOME', '')
        sim.record.assert_not_called()


@pytest.mark.parametrize('source,controller_pose', [
    ('BOX3', [155.3547, 96.3877, 754.2995, 88.8826, 91.8124, -90.1080]),
    ('BOX4', [-265.453, 73.494, 741.270, 90.8144, 89.2721, -88.4620]),
])
def test_upper_shelf_model_matches_controller_and_checks_entire_retreat(source, controller_pose):
    from pathlib import Path
    import yaml
    from store_robot.grasp_path import GraspPath, ModelPoseMismatch
    from store_robot.handeye_math import approach_of, posx_to_T
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/poses.yaml').read_text())
    place = cfg['places'][source]
    model = GraspPath(cfg['model_base_z_mm'])
    flange = posx_to_T(controller_pose)
    target = {'grip_x': list(place['grip_x'])}
    target['grip_x'][1] -= 30.
    approach = approach_of(target, 80)
    selected = model.choose(source, place['look_j'], flange, approach, target['grip_x'])
    before, grasp, end = map(posx_to_T, selected)
    for actual, expected in zip((before, grasp), (approach, target['grip_x'])):
        assert np.allclose(actual[:3, 2:], posx_to_T(expected)[:3, 2:])
    axis = before[:3, 3] - grasp[:3, 3]
    axis /= np.linalg.norm(axis)
    distance = axis @ (flange[:3, 3] - grasp[:3, 3])
    assert .34 < distance < .40
    assert np.allclose(end[:2, 3], grasp[:2, 3] + distance * axis[:2])
    assert end[2, 3] - grasp[2, 3] == pytest.approx(.010)
    assert np.allclose(end[:3, :3], grasp[:3, :3])
    with pytest.raises(ModelPoseMismatch, match='mm'):
        GraspPath(0.).choose(source, place['look_j'], flange, approach, target['grip_x'])
    target['grip_x'][1] += 1000
    with pytest.raises(RuntimeError, match='집기 보류'):
        model.choose(source, place['look_j'], flange, approach_of(target, 80), target['grip_x'])


def test_upper_grasp_rechecks_mismatched_feedback_before_moving():
    from pathlib import Path
    import yaml
    from store_robot.grasp_path import ModelPoseMismatch
    from store_robot.handeye_math import approach_of, posx_to_T
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/poses.yaml').read_text())
    places = cfg['places']
    p = places['BOX4']
    p['approach_x'] = approach_of(p, cfg['approach_mm'])
    marker = posx_to_T(p['grip_x'])
    marker[:3, 3] += marker[:3, 2] * (TIP_M - BITE_M)
    robot = Mock(places=places, max_offset=.03)
    robot.camera.handle.return_value = 0, marker
    robot.grasp_path.choose.side_effect = ModelPoseMismatch('35 mm')
    with pytest.raises(ModelPoseMismatch):
        RobotLink.pick_station(robot, 'BOX4', 0)
    assert robot.grasp_path.choose.call_count == robot.camera.handle.call_count == 2
    robot.wait_correction_ready.assert_called_once()
    robot.gripper.assert_not_called()
    robot.movel.assert_not_called()


def test_first_robot_action_applies_percentage_before_moving():
    from dsr_msgs2.srv import ChangeOperationSpeed
    from store_robot_interfaces.action import RobotTask
    robot = Mock(home_j=[0.] * 6, speed_percent=60, speed_applied=False, max_offset=.03, places={})
    robot.srv.return_value.robot_state = 1
    goal = Mock(request=RobotTask.Goal(kind='HOME'))
    assert RobotLink.execute(robot, goal).success
    speed = next(c for c in robot.srv.call_args_list if c.args[0] == ChangeOperationSpeed)
    assert speed.kwargs == {'speed': 60}
    assert RobotLink.execute(robot, goal).success
    assert sum(c.args[0] == ChangeOperationSpeed for c in robot.srv.call_args_list) == 1


@pytest.mark.parametrize('box,approach_z,release_z', [
    ('BOX3', 760., 760.), ('BOX4', 760., 760.),
    ('BOX1', 752., 750.), ('BOX2', 752., 750.), ('DROP', 752., 750.),
])
def test_place_opens_at_target_height_then_withdraws(box, approach_z, release_z):
    from unittest.mock import call
    from store_robot_interfaces.action import RobotTask
    approach = [100., 400., 752., 90., 91., -90.]
    release = [101., 480., 750., 90., 91., -90.]
    robot = Mock(places={box: {'approach_x': approach, 'grip_x': release}}, max_offset=.03, speed_applied=True)
    robot.srv.return_value.robot_state = 1
    goal = Mock(request=RobotTask.Goal(kind='PLACE', place=box))
    goal.request.offset.z = .002
    assert RobotLink.execute(robot, goal).success
    off = (0., 0., .002)
    entry = [100., 400., approach_z, 90., 91., -90.]
    target = [101., 480., release_z, 90., 91., -90.]
    assert [c for c in robot.method_calls if c[0] in ('movel', 'gripper')] == [
        call.movel(entry, off), call.movel(target, off), call.gripper(False), call.movel(entry, off)]
    assert (approach[2], release[2]) == (752., 750.)


@pytest.mark.parametrize('outputs,ready', [((0, 0), False), ((0, 1), True), ((1, 0), True), ((1, 1), False)])
def test_gripper_readiness_only_reads_tool_outputs(outputs, ready):
    from dsr_msgs2.srv import GetToolDigitalOutput
    from std_srvs.srv import Trigger

    robot = Mock(spec=RobotLink)
    robot.gripper_outputs.side_effect = lambda **kw: RobotLink.gripper_outputs(robot, **kw)
    robot.srv.side_effect = [SimpleNamespace(value=value) for value in outputs]
    response = RobotLink.on_gripper_ready(robot, None, Trigger.Response())
    assert response.success == ready
    assert [(c.args[0], c.kwargs['index']) for c in robot.srv.call_args_list] == [
        (GetToolDigitalOutput, 1), (GetToolDigitalOutput, 2)]


@pytest.mark.parametrize('stop', [True, False])
def test_unset_gripper_at_start_waits_at_home(tmp_path, monkeypatch, stop):
    sim = ShelfSimulation(tmp_path, [-1, 3, 6, 9])
    sim.srv_clients = {}
    sim.busy = threading.Lock()
    sim.busy.acquire()
    sim.pub_status = Mock()
    sim.patrolling = True
    sim.sustained_layout()
    readings = []

    def service(node, clients, kind, name, **kw):
        if name == '/store/patrol_stock':
            return SimpleNamespace(success=True, quantities=[1]*4)
        assert name == '/robot/gripper_ready' and sim.pose == 'HOME'
        readings.append(name)
        return SimpleNamespace(success=len(readings) == 2, message='그리퍼 출력 (0, 0)')

    def wait(seconds):
        if stop:
            sim.auto = False
            sim.stop_requested.set()

    monkeypatch.setattr('store_robot.task_planner.call', service)
    monkeypatch.setattr(sim.stop_requested, 'wait', wait)
    sim.run_locked()
    assert sim.auto == (not stop) and not sim.failed and not sim.busy.locked()
    assert len(readings) == (1 if stop else 2)
    assert all(step == ('HOME', '') for step in sim.steps)
    if not stop:
        assert not sim.watch.ready()


@pytest.mark.parametrize('marker', range(12))
@pytest.mark.parametrize('route', ['box_to_box', 'box_to_drop', 'drop_to_box'])
def test_confirmed_miss_retries_same_item_once(tmp_path, marker, route):
    dst = BOXES[marker // 3] if route != 'box_to_drop' else 'DROP'
    src = BOXES[(marker // 3 + 1) % 4] if route != 'drop_to_box' else 'DROP'
    sim = ShelfSimulation(tmp_path, [-1]*4)
    sim.items[src] = marker
    if src == 'DROP':
        sim.save_staged(marker)
    execute = sim.robot_task
    attempts = []

    def miss_once(kind, place, *, marker_id=-1):
        if kind == 'PICK':
            attempts.append((place, marker_id))
            if len(attempts) == 1:
                sim.in_transfer = True
                raise MissedGrasp('출발 위치에 남음')
        return execute(kind, place, marker_id=marker_id)

    sim.robot_task = miss_once
    sim.transfer(src, dst, marker, False)
    assert attempts == [(src, marker)]*2
    assert sim.items[dst] == marker and sim.items[src] == -1
    assert sim.steps.count(('PLACE', dst)) == 1 and sim.pose == 'HOME'
    assert sim.drop_file.exists() == (dst == 'DROP')
    sim.record.assert_called_once_with('MOVE', src, dst, marker//3)


@pytest.mark.parametrize('outcome', ['later_visible', 'still_at_source', 'lost', 'occupied', 'no_camera'])
def test_rechecks_after_release_without_double_counting(tmp_path, outcome):
    from store_robot.task_planner import ObservationUnavailable
    sim = ShelfSimulation(tmp_path, [9, -1, -1, -1])
    inspect = sim.inspect_from_home
    inspections = []

    def observe(place):
        if place == 'DROP' and sim.steps.count(('PLACE', place)) == 1:
            inspections.append(place)
            if len(inspections) == 1:
                if outcome == 'still_at_source':
                    sim.items.update(BOX1=9, DROP=-1)
                elif outcome == 'lost':
                    sim.items['DROP'] = -1
                elif outcome == 'occupied':
                    sim.items.update(BOX1=9, DROP=7)
            if outcome == 'no_camera':
                raise ObservationUnavailable('새 영상 없음')
            if outcome == 'later_visible' and len(inspections) == 1:
                return set(), sim.observe_home()
        return inspect(place)

    sim.inspect_from_home = observe
    if outcome in ('lost', 'occupied', 'no_camera'):
        with pytest.raises(RuntimeError):
            sim.transfer('BOX1', 'DROP', 9, False)
        assert sim.steps.count(('PICK', 'BOX1')) == 1 and sim.drop_file.exists()
        assert sim.record.call_args.args[4] == 'UNVERIFIED'
    else:
        sim.transfer('BOX1', 'DROP', 9, False)
        assert sim.steps.count(('PICK', 'BOX1')) == (2 if outcome == 'still_at_source' else 1)
        sim.record.assert_called_once_with('MOVE', 'BOX1', 'DROP', 3)
    assert len(inspections) >= 2


@pytest.mark.parametrize('outcome', ['repeated_miss', 'stop', 'driver_fault'])
def test_no_unbounded_pick_retry(tmp_path, outcome):
    from store_robot.task_planner import PatrolStopped
    sim = ShelfSimulation(tmp_path, [9, -1, -1, -1])
    execute = sim.robot_task
    attempts = []

    def miss(kind, place, **kwargs):
        if kind == 'PICK':
            attempts.append(place)
            sim.in_transfer = True
            if outcome == 'driver_fault':
                raise RuntimeError('관절 목표에 도착하지 않음')
            if outcome == 'stop':
                sim.stop_requested.set()
            raise MissedGrasp('원래 위치에 남음')
        return execute(kind, place, **kwargs)

    sim.robot_task = miss
    with pytest.raises(PatrolStopped if outcome == 'stop' else RuntimeError):
        sim.transfer('BOX1', 'DROP', 9, False)
    assert len(attempts) == (2 if outcome == 'repeated_miss' else 1)
    assert ('PLACE', 'DROP') not in sim.steps
    if outcome == 'repeated_miss':
        assert sim.record.call_args.args[4] == 'MISSED_GRASP'
        assert not sim.drop_file.exists() and sim.pose == 'HOME'


def test_pick_miss_requires_fresh_depth_at_original_position():
    camera = Mock()
    optical = np.diag([1., -1., -1., 1.])
    optical[2, 3] = .45
    K = np.array([[100., 0., 10.], [0., 100., 10.], [0., 0., 1.]])
    def shot(mid, mm):
        m = SimpleNamespace(id=mid, pose=SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=mm/1000),
                            orientation=SimpleNamespace(x=1., y=0., z=0., w=0.)))
        return optical, K, np.full((21, 21), mm, np.uint16), [m]
    at_source = shot(9, 300)
    for frames, expected in [([at_source]*3, True), ([shot(9, 120)]*5, False),
                             ([shot(8, 300)]*5, False), ([at_source, shot(8, 300)]*2 + [at_source], False)]:
        camera.frames.return_value = frames
        assert RestockCamera.still_at_source(camera, optical, 9, np.array([0., 0., .15]), [0., 0., 1.]) == expected
