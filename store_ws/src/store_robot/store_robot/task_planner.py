"""보충·순찰 작업 계획"""
import os
import threading
import time

import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from store_robot_interfaces.action import RobotTask
from store_robot_interfaces.msg import Sale, SlotState, StoreState
from store_robot_interfaces.srv import Look, Record, TeachRef
from tf2_ros import Buffer, TransformListener

from store_robot.logic import (EMPTY, SLOT_MARKER_BASE, SLOTS, box_of, case_ids, classify, home_slot, plan_fixes,
                                product_of)
from store_robot.offset import compute_offset, make_T, marker_in_base, nearest, robust_mean, yaw_deg
from store_robot.ros_util import CB, call, spin


class TaskPlanner(Node):
    def __init__(self):
        super().__init__('task_planner')
        self.declare_parameter('refs_file', os.path.expanduser('~/.ros/store_marker_refs.yaml'))
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('samples', 5)
        self.declare_parameter('max_offset_m', 0.03)
        self.declare_parameter('max_yaw_deg', 10.0)
        self.declare_parameter('poses_file', '')
        self.max_off = {}                   # 위치별 보정 허용 범위 (poses.yaml, 박스는 2x2 배치라 크게)
        if self.get_parameter('poses_file').value:
            with open(self.get_parameter('poses_file').value, encoding='utf-8') as f:
                cfg = yaml.safe_load(f)
            default = cfg.get('max_offset_m', self.get_parameter('max_offset_m').value)
            self.max_off = {p: v.get('max_offset_m', default) for p, v in cfg['places'].items()}
        self.srv_clients = {}
        self.hold = True
        self.auto = False
        self.busy = threading.Lock()
        self.queue = []
        self.refs = self.load_refs()
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.robot = ActionClient(self, RobotTask, '/robot/task', callback_group=CB)
        self.pub_slots = self.create_publisher(StoreState, '/planner/slot_states', 10)
        self.pub_log = self.create_publisher(String, '/planner/log', 10)
        self.create_subscription(Sale, '/store/sale', self.on_sale, 10, callback_group=CB)
        self.create_subscription(Bool, '/safety/hold', lambda m: setattr(self, 'hold', m.data), 10, callback_group=CB)
        self.create_service(Trigger, '/planner/patrol', self.on_patrol, callback_group=CB)
        self.create_service(SetBool, '/planner/auto', self.on_auto, callback_group=CB)
        self.create_service(TeachRef, '/planner/teach_ref', self.on_teach, callback_group=CB)
        self.create_timer(1.0, self.tick, callback_group=CB)

    def log(self, text):
        self.get_logger().info(text)
        self.pub_log.publish(String(data=text))

    def on_sale(self, msg):
        self.queue += [msg.product_id] * msg.qty
        self.log(f'보충 대기 추가: 상품 {msg.product_id} x{msg.qty} (대기 {len(self.queue)})')

    def on_auto(self, req, res):
        self.auto = req.data
        res.success, res.message = True, f'자동 보충 {"켜짐" if self.auto else "꺼짐"}'
        self.log(res.message)
        return res

    def on_patrol(self, req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, '다른 작업 중'
            return res
        threading.Thread(target=self.run_locked, args=(self.patrol,), daemon=True).start()
        res.success, res.message = True, '순찰 시작'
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
        if self.auto and self.queue and not self.hold and self.busy.acquire(blocking=False):
            p = self.queue.pop(0)
            threading.Thread(target=self.run_locked, args=(lambda: self.refill(p),), daemon=True).start()

    def run_locked(self, fn):
        try:
            fn()
        except Exception as exc:
            self.log(f'[작업 실패] {exc}')
        finally:
            self.robot_task('HOME', '')
            self.busy.release()
            self.log('작업 끝 · 대기 자세')

    def wait_clear(self):
        if self.hold:
            self.log('사람 감지: 대기 자세에서 기다림')
            self.robot_task('HOME', '')
            while self.hold:
                time.sleep(0.2)

    def robot_task(self, kind, place, offset=(0.0, 0.0, 0.0)):
        if not self.robot.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('robot_link 없음')
        goal = RobotTask.Goal(kind=kind, place=place)
        goal.offset.x, goal.offset.y, goal.offset.z = offset
        done = threading.Event()
        box = {}

        def on_goal(f):
            box['h'] = f.result()
            if not box['h'].accepted:
                done.set()
                return
            box['h'].get_result_async().add_done_callback(lambda r: (box.update(r=r.result().result), done.set()))
        self.robot.send_goal_async(goal).add_done_callback(on_goal)
        if not done.wait(300):
            raise RuntimeError(f'{kind} {place} 시간 초과')
        r = box.get('r')
        if r is None or not r.success:
            raise RuntimeError(f'{kind} {place}: {r.message if r else "거절됨"}')

    def snapshot(self):
        res = call(self, self.srv_clients, Look, '/vision/look', timeout=10.0, max_age_s=0.3, retries=10)
        return res.markers if res.success else None

    def look(self, place, retries=2):
        self.wait_clear()
        self.robot_task('LOOK', place)
        for k in range(retries + 1):
            time.sleep(0.5)
            arr = self.snapshot()
            ids = [m.id for m in arr.markers] if arr else []
            if ids:
                return ids
        self.log(f'{place}: 마커가 보이지 않음 ({retries + 1}번 촬영)')
        return []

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

    def offset_here(self, place, kind, ids):
        ref = self.refs.get(f'{place}:{kind}')
        if ref is None:
            self.log(f'{place}:{kind} 기준 없음 -> 보정 0 (teach_ref 필요)')
            return (0.0, 0.0, 0.0)
        xyz, yaw = self.locate(ids, near=ref['xyz_m'])
        max_m = self.max_off.get(place, self.get_parameter('max_offset_m').value)
        try:
            off = compute_offset(ref['xyz_m'], ref['yaw_deg'], xyz, yaw, max_m, self.get_parameter('max_yaw_deg').value)
        except ValueError as exc:
            raise RuntimeError(f'{place} 보정 중단: {exc}') from exc
        self.log(f'{place}:{kind} 보정 {tuple(round(v * 1000, 1) for v in off)} mm')
        return off

    def record(self, event, src, dst, pid, result='OK', detail=''):
        call(self, self.srv_clients, Record, '/store/record', event=event, src=src, dst=dst,
             product_id=pid, qty=1, result=result, detail=detail)

    def place_offset(self, dst):
        if dst not in SLOTS:
            return (0.0, 0.0, 0.0)
        self.look(dst)
        return self.offset_here(dst, 'slot', {SLOT_MARKER_BASE + SLOTS.index(dst)})

    def move_case(self, src, dst, pid):
        if not case_ids(pid) & set(self.look(src)):
            raise RuntimeError(f'{src} 에서 상품 {pid} 마커를 못 찾음')
        off_pick = self.offset_here(src, 'case', case_ids(pid))
        off_place = self.place_offset(dst)
        self.wait_clear()
        self.robot_task('PICK', src, off_pick)
        self.wait_clear()
        self.robot_task('PLACE', dst, off_place)

    def refill(self, p):
        slot = home_slot(p)
        self.log(f'보충: 상품 {p} {box_of(p)} -> {slot}')
        status, _ = classify(slot, self.look(slot))
        if status != EMPTY:
            self.record('REFILL', box_of(p), slot, p, 'SKIP', f'칸 상태 {status}')
            self.log(f'{slot} 이 비어 있지 않아 보충 중단')
            return
        try:
            self.move_case(box_of(p), slot, p)
        except RuntimeError as exc:
            if '마커를 못 찾음' in str(exc):
                self.record('REFILL', box_of(p), slot, p, 'NO_STOCK', str(exc))
            raise
        self.record('REFILL', box_of(p), slot, p)

    def patrol(self):
        self.log('순찰 시작')
        states = {s: classify(s, self.look(s)) for s in SLOTS}
        msg = StoreState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for s, (st, pid) in states.items():
            msg.slots.append(SlotState(slot=s, status=st, product_id=pid))
            self.record('PATROL', s, s, pid, 'OK', f'status={st}')
        self.pub_slots.publish(msg)
        tasks = plan_fixes(states)
        self.log('순찰 결과: ' + ', '.join(describe_slot(s, st, pid) for s, (st, pid) in states.items()))
        self.log(f'정리 작업 {len(tasks)}개: ' + (', '.join(describe_task(*t) for t in tasks) or '없음'))
        for kind, src, dst, p in tasks:
            if kind == 'REFILL':
                self.refill(p)
            else:
                self.move_case(src, dst, p)
                self.record(kind, src, dst, p)

    def load_refs(self):
        path = self.get_parameter('refs_file').value
        if not os.path.exists(path):
            return {}
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}


SLOT_TEXT = {0: '빈칸', 1: '정상', 2: '오배치', 3: '인식 불가'}
TASK_TEXT = {'MOVE': '이동', 'RETURN': '반납', 'REFILL': '보충'}


def describe_slot(slot, status, pid):
    return f'{slot} {SLOT_TEXT[status]}' + (f'(상품{pid})' if pid >= 0 else '')


def describe_task(kind, src, dst, pid):
    return f'{src}→{dst} 상품{pid} {TASK_TEXT[kind]}'


def main():
    spin(TaskPlanner)
