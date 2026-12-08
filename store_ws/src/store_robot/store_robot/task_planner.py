"""보충·순찰 작업 계획"""
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import threading
import time

import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int32MultiArray, String
from std_srvs.srv import SetBool, Trigger
from store_robot_interfaces.action import RobotTask
from store_robot_interfaces.msg import HomeLayout, Marker, MarkerArray, SlotState, StoreState
from store_robot_interfaces.srv import Look, Record, Stock, TeachRef
from tf2_ros import Buffer, TransformListener

from store_robot.home_roi import INDETERMINATE, NO_ITEM, SHELF_CONFIRM_S, ShelfWatch, next_shelf_task, status
from store_robot.logic import BOXES, MISPLACED, SLOTS, MissedGrasp, case_ids, home_slot, product_of
from store_robot.offset import make_T, marker_in_base, nearest, robust_mean, yaw_deg
from store_robot.ros_util import CB, call, spin


class PatrolStopped(Exception):
    pass


class ObservationUnavailable(RuntimeError):
    pass


class TaskPlanner(Node):
    def __init__(self):
        super().__init__('task_planner')
        self.declare_parameter('refs_file', os.path.expanduser('~/.ros/store_marker_refs.yaml'))
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('samples', 5)
        self.srv_clients = {}
        self.hold = True
        self.auto = False
        self.busy = threading.Lock()
        self.control = threading.Lock()
        self.patrolling = False
        self.failed = False
        self.stop_requested = threading.Event()
        self.in_transfer = False
        self.awaiting_home = {}
        self.watch = ShelfWatch()
        self.available_boxes = set()
        self.intake_file = Path(self.declare_parameter('intake_file', os.path.expanduser('~/.ros/store_intake.yaml')).value)
        intake = yaml.safe_load(self.intake_file.read_text()) if self.intake_file.exists() else {}
        self.expected = intake.get('expected', [])
        self.audited = intake.get('completed', False) and len(self.expected) == len(SLOTS)
        self.shelf_job = False
        self.drop_file = Path(self.declare_parameter('drop_file', os.path.expanduser('~/.ros/store_drop.yaml')).value)
        self.layout_changed = threading.Condition()
        self.latest_layout = None
        self.create_subscription(HomeLayout, '/vision/home_layout', self.on_layout, 2)
        self.refs = self.load_refs()
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.robot = ActionClient(self, RobotTask, '/robot/task', callback_group=CB)
        self.pub_slots = self.create_publisher(StoreState, '/planner/slot_states', 10)
        self.pub_shelf = self.create_publisher(MarkerArray, '/inventory/observed/HOME', 5)
        self.pub_log = self.create_publisher(String, '/planner/log', 10)
        self.pub_status = self.create_publisher(String, '/planner/status', 10)
        self.create_subscription(Bool, '/safety/hold', self.on_hold, 10, callback_group=CB)
        self.pub_expected = self.create_publisher(Int32MultiArray, '/planner/expected_stock',
                                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_expected.publish(Int32MultiArray(data=self.expected))
        self.create_service(Stock, '/planner/check_stock', self.on_check_stock, callback_group=CB)
        self.create_service(Trigger, '/planner/patrol', self.on_start_auto, callback_group=CB)
        self.create_service(Stock, '/planner/start_patrol', self.on_start_auto, callback_group=CB)
        self.create_service(Stock, '/planner/start_auto', self.on_start_auto, callback_group=CB)
        self.create_service(Trigger, '/planner/stop', self.on_stop, callback_group=CB)
        self.create_service(SetBool, '/planner/auto', self.on_auto, callback_group=CB)
        self.create_service(TeachRef, '/planner/teach_ref', self.on_teach, callback_group=CB)
        self.create_timer(1.0, self.tick, callback_group=CB)

    def log(self, text):
        self.get_logger().info(text)
        self.pub_log.publish(String(data=text))

    def on_hold(self, msg):
        with self.control:
            self.hold = msg.data
            if self.hold:
                with self.layout_changed:
                    self.watch.clear()

    def on_auto(self, req, res):
        return self.on_start_auto(req, res) if req.data else self.on_stop(req, res)

    def publish_status(self):
        if self.stop_requested.is_set():
            phase = 'STOPPING'
        elif self.shelf_job:
            phase = 'SHELF'
        elif self.patrolling:
            phase = 'STARTING' if self.auto else 'AUDIT'
        elif self.failed:
            phase = 'ERROR' if self.audited else 'AUDIT_ERROR'
        elif self.auto:
            phase = 'AUTO_WAIT'
        else:
            phase = 'IDLE' if self.audited else 'NEEDS_AUDIT'
        self.pub_status.publish(String(data=phase))

    def save_intake(self, expected, completed):
        data = {'expected': list(expected), 'completed': completed}
        self.write_yaml(self.intake_file, data)
        self.expected, self.audited = data['expected'], completed
        self.pub_expected.publish(Int32MultiArray(data=self.expected))

    def on_check_stock(self, req, res):
        expected = list(req.quantities)
        if len(expected) != len(SLOTS) or any(n < 0 for n in expected):
            res.success, res.message = False, '상품별 입고 예정 수량을 입력해 주세요 (0개 이상)'
            return res
        with self.control:
            if self.auto or not self.busy.acquire(blocking=False):
                res.success, res.message = False, '현재 작업을 정지한 뒤 재고를 확인해 주세요'
                return res
            try:
                self.save_intake(expected, False)
            except OSError as exc:
                self.busy.release()
                res.success, res.message = False, f'입고 예정 수량 저장 실패 · {exc}'
                return res
            self.patrolling, self.failed = True, False
            self.publish_status()
        threading.Thread(target=self.run_locked, kwargs={'expected': expected}, daemon=True).start()
        res.success, res.message = True, '입고 예정 수량 저장 · 재고 확인 시작'
        return res

    def on_start_auto(self, req, res):
        with self.control:
            if not self.audited:
                res.success, res.message = False, '입고 예정 수량을 입력하고 재고 확인을 먼저 완료해 주세요'
                return res
            if self.auto or not self.busy.acquire(blocking=False):
                res.success, res.message = False, '이미 작업 중'
                return res
            self.auto = self.patrolling = True
            self.failed = False
            self.watch.clear()
            self.publish_status()
        threading.Thread(target=self.run_locked, daemon=True).start()
        res.success, res.message = True, '자동 순찰 시작 · HOME에서 판매대 감시'
        return res

    def on_stop(self, req, res):
        with self.control:
            self.auto = False
            if not self.patrolling:
                if not self.busy.acquire(blocking=False):
                    res.success, res.message = False, '티칭 작업 중'
                    return res
                self.patrolling = True
                self.stop_requested.set()
                threading.Thread(target=self.finish_or_home, daemon=True).start()
            else:
                self.stop_requested.set()
            with self.layout_changed:
                self.watch.clear()
                self.layout_changed.notify_all()
            self.publish_status()
        res.success, res.message = True, '순찰 정지 접수 · 현재 동작 후 HOME 복귀'
        return res

    def on_teach(self, req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, '다른 작업 중'
            return res
        try:
            self.look(req.place)
            ids = case_ids(product_of(req.marker_id)) if req.kind == 'case' else {req.marker_id}
            xyz, yaw = self.locate(ids)
            key = f'{req.place}:{req.kind}'
            self.refs[key] = {'marker_id': req.marker_id, 'xyz_m': [round(float(v), 5) for v in xyz],
                              'yaw_deg': round(yaw, 2)}
            path = self.get_parameter('refs_file').value
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(self.refs, f, allow_unicode=True, sort_keys=True)
            res.success, res.message = True, f'{key} = {self.refs[key]}'
        except Exception as exc:
            res.success, res.message = False, str(exc)
        finally:
            self.busy.release()
        self.log(f'기준 기록: {res.message}')
        return res

    def tick(self):
        with self.control:
            self.publish_status()

    def run_locked(self, expected=None, due=None):
        failed = False
        try:
            self.check_stop()
            stock = call(self, self.srv_clients, Stock, '/store/patrol_stock', timeout=5.)
            if not stock.success or len(stock.quantities) != len(SLOTS):
                raise RuntimeError('재고 서버 연결 확인 필요')
            if expected is not None:
                self.audit_stock(expected)
                self.robot_task('HOME', '')
                with self.control:
                    self.check_stop()
                    self.save_intake(expected, True)
                self.log('재고 확인 완료 · 자동 순찰 시작 가능')
            else:
                if due is None:
                    self.available_boxes = {b for b, qty in zip(BOXES, stock.quantities) if qty != 0}
                    self.observe_home()
                    self.wait_for_gripper()
                if due is not None or self.drop_file.exists():
                    self.patrol(due or set())
        except PatrolStopped:
            pass
        except Exception as exc:
            failed = True
            with self.control:
                self.auto = False
            self.log(f'[작업 실패] {exc}')
        finally:
            self.finish_or_home(failed)

    def finish_or_home(self, failed=False):
        # 정지 요청의 접수와 작업 소유권 해제를 같은 잠금에서 결정한다.
        with self.control:
            if failed or not self.stop_requested.is_set():
                if failed and self.stop_requested.is_set():
                    self.log('동작 실패 · HOME 복귀 미확인')
                self.release_patrol(failed)
                return
        try:
            self.robot_task('HOME', '')
            self.log('순찰 정지 · HOME 도착')
        except Exception as exc:
            failed = True
            self.log(f'[작업 실패] HOME 복귀 실패 · {exc}')
        finally:
            with self.control:
                self.release_patrol(failed)

    def release_patrol(self, failed):
        self.patrolling = False
        self.shelf_job = False
        self.failed = failed
        self.stop_requested.clear()
        self.busy.release()
        self.publish_status()

    def check_stop(self):
        if not self.in_transfer and self.stop_requested.is_set():
            raise PatrolStopped()

    def wait_for_gripper(self):
        waiting = False
        while True:
            self.check_stop()
            state = call(self, self.srv_clients, Trigger, '/robot/gripper_ready', timeout=12.)
            if state.success:
                if waiting:
                    with self.layout_changed:
                        self.watch.clear()
                    self.log('그리퍼 출력 확인 · HOME에서 판매대 감시 재개')
                return
            if not waiting:
                self.log(f'{state.message} · HOME에서 그리퍼 출력 복구 대기')
                waiting = True
            self.stop_requested.wait(1.)

    def wait_clear(self, returning=False):
        # 안전 노드가 동작을 멈추고 재개한다. 정지 중에는 추가 동작을 보내지 않는다.
        while self.hold:
            if not returning:
                self.check_stop()
            time.sleep(.2)

    def robot_task(self, kind, place, offset=(0.0, 0.0, 0.0), *, marker_id=-1):
        if not self.robot.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('robot_link 없음')
        goal = RobotTask.Goal(kind=kind, place=place, marker_id=marker_id)
        goal.offset.x, goal.offset.y, goal.offset.z = offset
        done = threading.Event()
        box = {}

        def on_result(f):
            try:
                box['r'] = f.result().result
            except Exception as exc:
                box['error'] = exc
            finally:
                done.set()

        def on_goal(f):
            try:
                handle = f.result()
                if handle.accepted:
                    handle.get_result_async().add_done_callback(on_result)
                    return
            except Exception as exc:
                box['error'] = exc
            done.set()

        while True:
            self.wait_clear(returning=(kind == 'HOME'))
            with self.control:
                if self.hold:
                    continue
                if kind != 'HOME':
                    self.check_stop()
                if kind in ('PICK', 'PICK_VISIBLE'):
                    self.in_transfer = True
                self.robot.send_goal_async(goal).add_done_callback(on_goal)
                break
        active_s, last = 0., time.monotonic()
        while not done.wait(.2):
            now = time.monotonic()
            if not self.hold:
                active_s += now - last
            last = now
            if active_s > 300.:
                raise RuntimeError(f'{kind} {place} 시간 초과')
        if 'error' in box:
            raise RuntimeError(f'{kind} {place} 응답 오류: {box["error"]}')
        r = box.get('r')
        if kind == 'PICK' and r is not None and not r.success and r.message == MissedGrasp.action_message:
            raise MissedGrasp(f'{place} 마커 {marker_id}번이 집기 전 위치에 남음')
        if r is None or not r.success:
            raise RuntimeError(f'{kind} {place}: {r.message if r else "거절됨"}')
        return r.message

    def snapshot(self, drop=False):
        service = '/vision/look_drop' if drop else '/vision/look'
        res = call(self, self.srv_clients, Look, service, timeout=10.0, max_age_s=0.3, retries=10)
        return res.markers if res.success else None

    def visible_ids(self, drop=False, stable=False):
        """도착 후 촬영된 서로 다른 세 프레임. 촬영 실패와 실제 미검출을 구분한다."""
        after = self.get_clock().now().nanoseconds
        visible = set()
        samples = 0
        deadline = time.monotonic() + 4.
        while time.monotonic() < deadline:
            self.check_stop()
            arr = self.snapshot(drop=drop)
            if arr is not None:
                stamp = Time.from_msg(arr.header.stamp).nanoseconds
                if stamp > after:
                    after = stamp
                    products = [m.id for m in arr.markers if product_of(m.id) >= 0]
                    ids = set(products)
                    if (drop or stable) and len(ids) != len(products):
                        visible.clear()
                        samples = 0
                        continue
                    if (drop or stable) and ids != visible:
                        samples = 0
                        visible.clear()
                    visible.update(ids)
                    samples += 1
                    if samples == 3:
                        return visible
            time.sleep(.12)
        return None

    def look(self, place):
        self.robot_task('LOOK', place)
        try:
            visible = self.visible_ids(drop=(place == 'DROP'), stable=(place in SLOTS))
            if visible is None:
                raise RuntimeError(f'{place} 카메라 영상 확인 실패')
        except RuntimeError as exc:
            self.robot_task('HOME', '')
            raise ObservationUnavailable(str(exc)) from exc
        return visible

    def locate(self, ids, near=None):
        """ids 중 한 마커의 base 기준 (위치, yaw) 중앙값. 여럿 보이면 near(기준 위치)에 가장 가까운 것, 없으면 번호가 작은 것"""
        ids, samples = set(ids), []
        for _ in range(int(self.get_parameter('samples').value)):
            arr = self.snapshot()
            cands = sorted((m for m in arr.markers if m.id in ids), key=lambda m: m.id) if arr else []
            if cands:
                tf = self.tf.lookup_transform(self.get_parameter('base_frame').value, arr.header.frame_id, Time())
                t, q = tf.transform.translation, tf.transform.rotation
                T = make_T([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
                poses = [marker_in_base(T, [m.pose.position.x, m.pose.position.y, m.pose.position.z],
                                        [m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
                                         m.pose.orientation.w]) for m in cands]
                k = nearest([p[0] for p in poses], near) if near is not None and len(cands) > 1 else 0
                ids = {cands[k].id}             # 한 번 고른 케이스만 계속 본다
                samples.append((poses[k][0], yaw_deg(poses[k][1])))
            time.sleep(0.07)
        if len(samples) < 3:
            raise RuntimeError(f'마커 {sorted(ids)} 인식 부족 ({len(samples)}프레임)')
        return robust_mean(samples)

    def record(self, event, src, dst, pid, result='OK', detail=''):
        res = call(self, self.srv_clients, Record, '/store/record', event=event, src=src, dst=dst,
                   product_id=pid, qty=1, result=result, detail=detail)
        if not res.success:
            raise RuntimeError(f'재고 기록 실패: {res.message}')

    def on_layout(self, msg):
        layout = dict(zip(BOXES, map(int, msg.marker_ids)))
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        with self.control:
            age = self.get_clock().now().nanoseconds - stamp
            with self.layout_changed:
                if not 0 <= age <= 500_000_000:
                    return
                if self.latest_layout is not None and stamp <= Time.from_msg(self.latest_layout.header.stamp).nanoseconds:
                    return
                self.latest_layout = msg
                if self.auto and not self.hold:
                    self.watch.update(layout, stamp)
                else:
                    self.watch.clear()
                due = self.watch.ready()
                self.layout_changed.notify_all()
            if self.busy.locked() or self.failed or self.hold:
                return
            for box, marker in layout.items():
                if marker >= 0:
                    self.awaiting_home.pop(box, None)
            self.publish_layout(layout, msg.header.stamp)
            if due and next_shelf_task(layout, None, due, self.available_boxes) and self.busy.acquire(blocking=False):
                self.shelf_job = self.patrolling = True
                self.publish_status()
                self.log('판매대 자동 대응 · ' + ', '.join(
                    f'{box} 빈칸 {SHELF_CONFIRM_S}초' if m == NO_ITEM else f'{box} 마커 {m}번 오배치 {SHELF_CONFIRM_S}초'
                    for box, m in sorted(due)))
                threading.Thread(target=self.run_locked, kwargs={'due': due}, daemon=True).start()

    def publish_layout(self, layout, stamp):
        state = StoreState()
        state.header.stamp = stamp
        for box, marker in layout.items():
            if marker == NO_ITEM and box in self.awaiting_home:
                marker = INDETERMINATE
            state.slots.append(SlotState(slot=box, status=status(box, marker), product_id=product_of(marker)))
        self.pub_slots.publish(state)
        if all(s.status != SlotState.UNKNOWN for s in state.slots):
            markers = [Marker(id=int(m)) for m in layout.values() if m >= 0]
            self.pub_shelf.publish(MarkerArray(header=state.header, markers=markers))

    def observe_home(self):
        self.robot_task('HOME', '')
        after = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 4.
        layout = dict.fromkeys(BOXES, INDETERMINATE)
        msg = None
        with self.layout_changed:
            while time.monotonic() < deadline:
                self.check_stop()
                msg = self.latest_layout
                if msg is not None:
                    first = Time.from_msg(msg.first_stamp).nanoseconds
                    last = Time.from_msg(msg.header.stamp).nanoseconds
                    age = self.get_clock().now().nanoseconds - last
                    if after < first <= last and 0 <= age <= 500_000_000:
                        layout = dict(zip(BOXES, map(int, msg.marker_ids)))
                        if INDETERMINATE not in layout.values():
                            break
                    else:
                        layout = dict.fromkeys(BOXES, INDETERMINATE)
                self.layout_changed.wait(max(0., deadline - time.monotonic()))
        # 대기 중 카메라 송신이 끊어진 경우 마지막 판정도 만료시킨다.
        if msg is None or self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds > 500_000_000:
            layout = dict.fromkeys(BOXES, INDETERMINATE)
        for box, marker in layout.items():
            if marker >= 0:
                self.awaiting_home.pop(box, None)
        self.publish_layout(layout, self.get_clock().now().to_msg())
        return layout

    def save_staged(self, marker):
        if marker is None:
            self.drop_file.unlink(missing_ok=True)
            return
        self.write_yaml(self.drop_file, {'marker_id': marker})

    @staticmethod
    def write_yaml(path, data):
        path.parent.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile('w', dir=path.parent, delete=False) as f:
            yaml.safe_dump(data, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(f.name, path)

    def inspect_from_home(self, place):
        seen = self.look(place)
        return seen, self.observe_home()

    def recover_drop(self, layout):
        if not self.drop_file.exists():
            return None, layout
        with self.drop_file.open() as f:
            marker = yaml.safe_load(f)['marker_id']
        if type(marker) is not int or product_of(marker) < 0:
            raise RuntimeError('DROP 기록의 마커 번호 확인 필요')
        source = home_slot(product_of(marker))
        source_seen, layout = self.inspect_from_home(source)
        in_supply_view = marker in source_seen
        previous_drop_empty = False
        for check in (1, 2):
            seen, layout = self.inspect_from_home('DROP')
            if seen == {marker} and marker not in layout.values() and not in_supply_view:
                return marker, layout
            if not seen and marker in layout.values():
                self.save_staged(None)
                return None, layout
            if (previous_drop_empty and not seen and INDETERMINATE not in layout.values()
                    and in_supply_view):
                stock_seen, layout = self.inspect_from_home(source)
                if marker in stock_seen and INDETERMINATE not in layout.values() and marker not in layout.values():
                    self.check_stop()
                    self.save_staged(None)
                    self.log(f'DROP 비어 있음 · {source} 보기에서 {marker}번 재확인 · 미완료 기록 해제')
                    return None, layout
            detail = f'DROP 기록 {marker}번 · DROP {sorted(seen)} · HOME {layout} · {source} {sorted(source_seen)}'
            previous_drop_empty = not seen
            if check == 1:
                self.log(f'DROP 복구 위치 재촬영 · {detail}')
        raise RuntimeError(f'{detail} · 위치 확인 필요')

    def transfer(self, src, dst, marker, automatic):
        supply = src in SLOTS
        event = 'REFILL' if supply else 'MOVE'
        pid = SLOTS.index(src) if supply else product_of(marker)
        try:
            for attempt in (1, 2):
                seen = self.look(src)
                if supply and not seen.intersection(case_ids(pid)):
                    self.available_boxes.discard(dst)
                    self.log(f'{src} 상품{pid} 재고 없음 · {dst} 보충 대기')
                    self.record(event, src, dst, pid, 'NO_STOCK', '재고 마커 미검출')
                    return self.observe_home()
                if not supply and (marker not in seen or (src == 'DROP' and seen != {marker})):
                    self.observe_home()
                    raise RuntimeError(f'{src}에서 집을 마커 {marker}번 미확인')
                if automatic and not self.auto:
                    return self.observe_home()
                self.check_stop()
                try:
                    return self.finish_transfer(src, dst, marker, supply, event, pid)
                except MissedGrasp as exc:
                    self.log(f'{exc} · 출발지와 목적지 재확인')
                    self.in_transfer = False
                    self.check_stop()
                    self.confirm_retry(src, dst, marker)
                    if attempt == 2:
                        detail = f'{src}에 {marker}번이 남음 · 2회 집기 실패, HOME에서 보류'
                        self.record(event, src, dst, pid, 'MISSED_GRASP', detail)
                        raise RuntimeError(detail) from exc
                    self.log(f'{src} 마커 {marker}번 재집기 · 좌표 재측정 (2/2)')
        finally:
            self.in_transfer = False

    def confirm_retry(self, src, dst, marker):
        if 'DROP' in (src, dst):
            self.robot_task('HOME', '')
            drop, layout = self.inspect_from_home('DROP')
        else:
            drop, layout = set(), self.observe_home()
        at_source = drop == {marker} if src == 'DROP' else layout[src] == marker
        dest_empty = not drop if dst == 'DROP' else layout[dst] == NO_ITEM
        other_copy = any(mid == marker for box, mid in layout.items() if box != src)
        if not at_source or not dest_empty or other_copy:
            detail = f'{src} → {dst} 재집기 보류 · HOME {layout}'
            if 'DROP' in (src, dst):
                detail += f' · DROP {sorted(drop)}'
            self.record('MOVE', src, dst, product_of(marker), 'UNVERIFIED', detail)
            raise RuntimeError(detail)
        if dst == 'DROP':
            self.save_staged(None)
        elif self.awaiting_home.get(dst) == marker:
            self.awaiting_home.pop(dst)

    def finish_transfer(self, src, dst, marker, supply, event, pid):
        if dst == 'DROP':
            self.save_staged(marker)
        if supply:
            marker = int(self.robot_task('PICK_VISIBLE', src))
        else:
            picked = int(self.robot_task('PICK', src, marker_id=marker))
            if picked != marker:
                raise RuntimeError(f'{src} 대상은 {marker}번이나 집기 응답은 {picked}번 · 위치 확인 필요')
        if dst in BOXES:
            fresh = self.observe_home()
            if fresh[dst] != NO_ITEM:
                raise RuntimeError(f'{dst} 놓기 전 빈칸 재확인 필요 · HOME {fresh}')
        else:
            self.robot_task('HOME', '')
        if product_of(marker) != pid:
            raise RuntimeError(f'{src}에서 잡은 마커 {marker}번 확인 필요')
        self.robot_task('LOOK', dst)
        if dst in BOXES:
            self.awaiting_home[dst] = marker
        self.robot_task('PLACE', dst)
        for check in (1, 2):
            try:
                close, layout = self.inspect_from_home(dst)
                drop = None
                if src == 'DROP' and layout[dst] == NO_ITEM and marker in close:
                    # 목적지 근접 영상에는 바구니도 보일 수 있다.
                    drop, layout = self.inspect_from_home('DROP')
            except ObservationUnavailable as exc:
                detail = f'{src} → {dst} 마커 {marker}번 · 카메라 확인 실패 · {exc}'
                if check == 1:
                    self.log(f'놓기 결과 재촬영 · {detail}')
                    continue
                self.record(event, src, dst, pid, 'UNVERIFIED', detail)
                raise ObservationUnavailable(detail) from exc
            if dst == 'DROP':
                verified = close == {marker}
            else:
                verified = not drop and (layout[dst] == marker or (layout[dst] == NO_ITEM and marker in close))
            duplicate = any(mid == marker for box, mid in layout.items() if box != dst)
            if verified and not duplicate and layout.get(src) != INDETERMINATE:
                break
            detail = f'{src} → {dst} 마커 {marker}번 · {dst} 근접 {sorted(close)} · HOME {layout}'
            if drop is not None:
                detail += f' · DROP {sorted(drop)}'
            if check == 1:
                self.log(f'놓기 결과 재촬영 · {detail}')
        else:
            # BOX 근접 영상에 옆 칸 마커가 들어와도 HOME에서 위치가 확인되면 구분한다.
            elsewhere = {mid for box, mid in layout.items() if box != dst and mid >= 0}
            if drop:
                elsewhere.update(drop)
            empty = not close if dst == 'DROP' else layout[dst] == NO_ITEM and close <= elsewhere
            if not supply and empty and (src == 'DROP' or layout[src] == marker):
                raise MissedGrasp(f'목적지에서 상품 미확인 · {detail}')
            self.record(event, src, dst, pid, 'UNVERIFIED', detail)
            raise RuntimeError(f'상품 위치 확인 필요 · {detail}')
        if src == 'DROP':
            self.save_staged(None)
        self.record(event, src, dst, pid)
        if dst in BOXES and layout[dst] == NO_ITEM and marker in close:
            self.publish_layout({**layout, dst: marker}, self.get_clock().now().to_msg())
        if supply:
            # 놓기를 마치고 손이 빈 상태에서 보관함의 남은 수량을 새로 읽는다.
            self.in_transfer = False
            self.check_stop()
            seen, layout = self.inspect_from_home(src)
            if not seen.intersection(case_ids(pid)):
                self.available_boxes.discard(dst)
        return layout

    def audit_stock(self, expected):
        for pid, source in enumerate(SLOTS):
            self.check_stop()
            self.robot_task('HOME', '')
            ids = self.look(source)
            actual = len(ids & case_ids(pid))
            difference = expected[pid] - actual
            detail = f'상품{pid}({source}) · 입고 예정 {expected[pid]}개 / 실측 {actual}개'
            if difference > 0:
                detail = f'[입고 불일치] {detail} · {difference}개 부족 · 추가 주문 필요'
            elif difference < 0:
                detail = f'[입고 불일치] {detail} · {-difference}개 초과 · 입고 수량 확인 필요'
            self.log(detail)
            self.record('PATROL', source, '', pid, 'MISMATCH' if difference else 'OK', detail)

    def patrol(self, due):
        self.check_stop()
        layout = self.observe_home()
        with self.layout_changed:
            qualified = self.watch.ready() & due
        staged, layout = self.recover_drop(layout)
        refill_boxes = self.available_boxes.copy()
        occluded = {}
        while self.auto:
            self.check_stop()
            if INDETERMINATE in layout.values():
                self.log('HOME ROI 인식 불가 · 다음 순찰에서 다시 확인')
                break
            # 놓은 직후 안 보였던 칸은 새 상품을 올리기 전에 근접 확인한다.
            for box, marker in list(self.awaiting_home.items()):
                if (box, NO_ITEM) not in qualified or layout[box] != NO_ITEM or box in occluded:
                    continue
                seen, layout = self.inspect_from_home(box)
                if layout[box] == NO_ITEM and seen:
                    if marker not in seen or marker in layout.values():
                        raise RuntimeError(f'{box} 근접 마커 {sorted(seen)} · 놓았던 {marker}번 위치 확인 필요')
                    occluded[box] = marker
                    self.log(f'{box} HOME에서 가려짐 · 근접 확인한 {marker}번 유지')
                elif layout[box] == NO_ITEM:
                    self.awaiting_home.pop(box, None)
                if INDETERMINATE in layout.values():
                    break
            if INDETERMINATE in layout.values():
                break
            occupied = dict(layout)
            for box, marker in occluded.items():
                if occupied[box] == NO_ITEM and box in self.awaiting_home:
                    if marker in layout.values():
                        raise RuntimeError(f'{marker}번 근접 확인 위치와 HOME 인식 위치 불일치')
                    occupied[box] = marker
            if occluded:
                self.publish_layout(occupied, self.get_clock().now().to_msg())
            qualified.intersection_update(occupied.items())
            for box, marker in self.awaiting_home.items():
                if occupied[box] == NO_ITEM:
                    occupied[box] = marker
            move = next_shelf_task(occupied, staged, qualified, refill_boxes)
            if move:
                src, dst, marker = move
                if src in SLOTS:
                    refill_boxes.discard(dst)
                    self.log(f'보충 · {dst} 빈칸 {SHELF_CONFIRM_S}초 확인 · {src} 재고 확인')
                    layout = self.transfer(src, dst, None, True)
                    continue
                if dst == 'DROP':
                    seen, fresh = self.inspect_from_home('DROP')
                    if seen:
                        raise RuntimeError(f'DROP 사용 중 · 마커 {sorted(seen)}')
                    if fresh != layout:
                        layout = fresh
                        continue
                self.log(f'오배치 이동 · {marker}번 {src} → {dst}')
                layout = self.transfer(src, dst, marker, True)
                if dst == 'DROP' and self.drop_file.exists():
                    staged = marker
                elif src == 'DROP' and not self.drop_file.exists():
                    staged = None
                continue
            if staged is not None or any(status(b, m) == MISPLACED for b, m in occupied.items()):
                self.log('오배치 목적지 사용 중 · 순찰 보류')
            break
        self.log('작업 끝 · 대기 자세')

    def load_refs(self):
        path = self.get_parameter('refs_file').value
        if not os.path.exists(path):
            return {}
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}


def main():
    spin(TaskPlanner)
