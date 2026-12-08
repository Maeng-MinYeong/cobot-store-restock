"""/robot/task 액션을 두산 드라이버 서비스로 실행 (HOME, LOOK, PICK, PLACE)"""
import threading
import time

import numpy as np
import yaml
from dsr_msgs2.srv import (ChangeOperationSpeed, CheckMotion, GetCurrentPosj, GetCurrentToolFlangePosx, GetRobotState,
                           GetToolDigitalOutput, MoveJoint, MoveLine, MoveStop, SetToolDigitalOutput)
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from store_robot_interfaces.action import RobotTask

from store_robot.grasp_path import GraspPath, ModelPoseMismatch
from store_robot.handeye_math import T_to_posx, approach_of, posx_to_T, rot_deg
from store_robot.logic import BOXES, SLOTS, MissedGrasp, case_ids, product_of
from store_robot.restock_vision import BITE_M, CLEAR_M, OBSERVE_Z_M, TIP_M, RestockCamera, handle_flange, vertical_flange
from store_robot.ros_util import CB, call, spin

LINE_MM = 3.0
GRIP_ARRIVAL_MM = 5.0
LINE_DEG = 1.5
CORRECTION_STEP_MM = 50.0
JOINT_ARRIVAL_DEG = 1.0
JOINT_RETRY_DEG = 3.0


class Canceled(Exception):
    pass


def station_grasp(places, source, marker, limit):
    place = places[source]
    nominal = posx_to_T(place['grip_x'])
    grip = handle_flange(marker, nominal, nominal[:3, 2], BITE_M)
    delta = grip[:3, 3] - nominal[:3, 3]
    if np.max(np.abs(delta)) > limit:
        raise RuntimeError(f'{source} 손잡이 위치가 집기 범위 밖: {np.round(delta * 1000, 1)} mm')
    if source in BOXES:
        # 칸 경계를 넘어 옆 칸 또는 다른 층의 손잡이를 집지 않는다.
        nearest = min(BOXES, key=lambda box: np.linalg.norm(grip[:3, 3] - np.array(places[box]['grip_x'][:3])/1000))
        if nearest != source:
            raise RuntimeError(f'{source} 대상이 {nearest} 위치에서 보임')
    approach = grip @ np.linalg.inv(nominal) @ posx_to_T(place['approach_x'])
    return T_to_posx(approach), T_to_posx(grip)


class RobotLink(Node):
    def __init__(self):
        super().__init__('robot_link')
        self.declare_parameter('poses_file', '')
        self.declare_parameter('robot_ns', '/dsr01')
        self.declare_parameter('vel_j', 55.0)
        self.declare_parameter('vel_l', 90.0)
        self.speed_percent = self.declare_parameter('operation_speed_percent', 90).value
        if not 1 <= self.speed_percent <= 100:
            raise ValueError('운전 속도 비율은 1~100%')
        self.speed_applied = False
        self.ns = self.get_parameter('robot_ns').value
        with open(self.get_parameter('poses_file').value, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        self.grasp_path = GraspPath(cfg.get('model_base_z_mm', 0.))
        self.home_j = cfg['home_j']
        self.places = cfg['places']
        for v in self.places.values():   # approach_x 가 없으면 grip_x 에서 approach_mm(기본 80) 물러난 자세
            v['approach_x'] = approach_of(v, cfg.get('approach_mm', 80))
        self.grip = cfg['gripper']
        self.camera = RestockCamera(self)
        self.max_offset = cfg.get('max_offset_m', 0.03)
        self.srv_clients = {}
        self.goal = None
        self.busy = threading.Lock()
        self.safety_sample = (True, 0.0)
        self.create_subscription(Bool, '/safety/hold', self.on_hold, 10)
        self.create_service(Trigger, '/robot/gripper_ready', self.on_gripper_ready, callback_group=CB)
        ActionServer(self, RobotTask, '/robot/task', self.execute, callback_group=CB,
                     goal_callback=self.on_goal, cancel_callback=lambda _g: CancelResponse.ACCEPT)
        self.get_logger().info(f'위치 {len(self.places)}개: {", ".join(self.places)}')
        taught = cfg.get('taught', {})
        left = [f'{p}.{f}' for p, v in self.places.items() for f in ('look_j', 'grip_x')
                if f not in taught.get(p, [])]
        if left:
            self.get_logger().warn(f'아직 티칭 안 된 항목 {len(left)}개 (임시값): {", ".join(left[:6])}'
                                   + (' ...' if len(left) > 6 else ''))

    def on_goal(self, req):
        if self.busy.acquire(blocking=False):
            return GoalResponse.ACCEPT
        self.get_logger().warn(f'실행 중이라 거절: {req.kind} {req.place}')
        return GoalResponse.REJECT

    def on_hold(self, msg):
        self.safety_sample = (msg.data, time.monotonic())

    def wait_unheld(self):
        while True:
            if self.goal is not None and self.goal.is_cancel_requested:
                raise Canceled()
            hold, stamp = self.safety_sample
            if time.monotonic() - stamp > 2.:
                raise RuntimeError('안전 상태 신호 수신 끊김')
            if not hold:
                return
            time.sleep(.05)

    def wait_correction_ready(self):
        moving_since = None
        while True:
            if self.goal is not None and self.goal.is_cancel_requested:
                raise Canceled()
            hold, stamp = self.safety_sample
            if time.monotonic() - stamp > 2.0:
                raise RuntimeError('위치 재확인 중 안전 신호 수신 끊김')
            if not hold:
                self.wait_motion()
                state = self.srv(GetRobotState, '/system/get_robot_state').robot_state
                hold, stamp = self.safety_sample
                if not hold and time.monotonic() - stamp <= 2.0:
                    if state == 1:  # STANDBY
                        return
                    if state != 2:  # MOVING이면 완료 신호를 다시 확인한다.
                        raise RuntimeError(f'위치 재확인 중 로봇 상태 {state}')
                    if moving_since is None:
                        moving_since = time.monotonic()
                    elif time.monotonic() - moving_since > 5.:
                        raise RuntimeError('위치 재확인 중 이동 완료 신호 불일치')
            else:
                moving_since = None
            time.sleep(.1)

    def srv(self, srv_type, name, **kw):
        if self.goal is not None and self.goal.is_cancel_requested:
            raise Canceled()
        if srv_type in (MoveJoint, MoveLine, SetToolDigitalOutput):
            self.wait_unheld()
        res = call(self, self.srv_clients, srv_type, self.ns + name, **kw)
        if not res.success:
            raise RuntimeError(f'{name} 실패')
        return res

    def stage(self, text):
        self.get_logger().info(text)
        self.goal.publish_feedback(RobotTask.Feedback(stage=text))

    def wait_motion(self):
        time.sleep(0.15)
        active = 0.
        while True:
            self.wait_unheld()
            start = time.monotonic()
            status = self.srv(CheckMotion, '/motion/check_motion').status
            if status == 0 and not self.safety_sample[0]:
                return
            time.sleep(.05)
            active += time.monotonic() - start
            if active > 600:
                raise RuntimeError('이동 완료 대기 시간 초과')

    def joint_angles(self):
        angles = np.array(self.srv(GetCurrentPosj, '/aux_control/get_current_posj').pos)
        if angles.shape != (6,) or not np.isfinite(angles).all():
            raise RuntimeError('관절 위치 조회 실패')
        return angles

    def flange(self):
        pos = self.srv(GetCurrentToolFlangePosx, '/aux_control/get_current_tool_flange_posx', ref=0).pos
        if not any(pos) or not np.all(np.isfinite(pos)):
            raise RuntimeError('플랜지 자세 조회 실패')
        return posx_to_T(pos)

    def movej(self, j):
        target = np.asarray(j, dtype=float)
        if target.shape != (6,) or not np.isfinite(target).all():
            raise ValueError('관절 목표값 오류')
        if np.max(np.abs(self.joint_angles() - target)) < .2 and self.srv(CheckMotion, '/motion/check_motion').status == 0:
            return
        v = float(self.get_parameter('vel_j').value)
        for attempt in (1, 2):
            self.srv(MoveJoint, '/motion/move_joint', pos=target.tolist(), vel=v, acc=v, mode=0, sync_type=1)
            self.wait_motion()
            if np.max(np.abs(self.joint_angles() - target)) <= JOINT_ARRIVAL_DEG:
                return
            # 완료 신호와 각도 피드백의 갱신 시점이 다를 수 있다.
            for _ in range(3):
                self.wait_correction_ready()
                actual = self.joint_angles()
                errors = np.abs(actual - target)
                if errors.max() <= JOINT_ARRIVAL_DEG:
                    return
            axis = int(np.argmax(errors))
            detail = f'J{axis + 1} 현재 {actual[axis]:.2f}° / 목표 {target[axis]:.2f}° · 차이 {errors[axis]:.2f}°'
            if attempt == 2 or errors[axis] > JOINT_RETRY_DEG:
                raise RuntimeError(f'관절 목표 미도달 · {detail}')
            self.stage(f'관절 위치 재확인 · {detail} · 같은 목표로 저속 보정')
            v = min(v, 10.)

    def movel(self, x, offset=(0.0, 0.0, 0.0), *, arrival_mm=LINE_MM):
        v = float(self.get_parameter('vel_l').value)
        pos = [float(a) for a in x]
        for i in range(3):
            pos[i] += offset[i] * 1000.0          # m -> mm
        target = posx_to_T(pos)
        start_mm = self.flange()[:3, 3] * 1000
        self.line_command(pos, v)
        self.wait_motion()
        actual = self.flange()
        if (np.linalg.norm(target[:3, 3] - actual[:3, 3]) * 1000 <= LINE_MM
                and rot_deg(actual[:3, :3].T @ target[:3, :3]) <= LINE_DEG):
            return

        # 드라이버의 플랜지 위치는 모니터링 캐시다. IDLE 직후에는 한 번 더 읽는다.
        goal_mm = np.array(pos[:3])
        route = goal_mm - start_mm
        route_sq = float(route @ route)
        previous = None
        attempts = 0
        while True:
            self.wait_correction_ready()
            actual = self.flange()
            current = actual[:3, 3] * 1000
            remaining = goal_mm - current
            mm = np.linalg.norm(remaining)
            deg = rot_deg(actual[:3, :3].T @ target[:3, :3])
            if mm <= arrival_mm and deg <= LINE_DEG:
                if mm > LINE_MM:
                    self.stage(f'집기 위치 재확인 · 잔여 {mm:.2f} mm, {deg:.2f}° · 잡기 진행')
                return
            detail = f'현재 {current.round(1).tolist()} → 목표 {goal_mm.round(1).tolist()} mm · 잔여 {mm:.2f} mm, {deg:.2f}°'
            along = np.clip((current - start_mm) @ route / route_sq, 0., 1.) if route_sq else 0.
            if deg > LINE_DEG or np.linalg.norm(current - (start_mm + along * route)) > LINE_MM:
                raise RuntimeError(f'직선 경로 또는 방향 이탈 · {detail}')
            if previous is None:
                max_attempts = int(np.ceil(mm / CORRECTION_STEP_MM)) + 1
            elif previous - mm < 1.0 or attempts >= max_attempts:
                raise RuntimeError(f'직선 위치 보정 후 미도달 · {detail}')
            # 베이스 절대좌표로 보내므로 피드백이 늦어도 최종 목표를 넘어 밀지 않는다.
            waypoint = current + remaining * min(1., CORRECTION_STEP_MM / mm)
            attempts += 1
            self.stage(f'직선 위치 보정 {attempts}회 · {detail}')
            self.line_command([*waypoint.tolist(), *pos[3:]], v)
            previous = mm

    def line_command(self, pos, velocity):
        self.srv(MoveLine, '/motion/move_line', pos=pos, vel=[velocity, 30.0],
                 acc=[velocity, 30.0], mode=0, ref=0, sync_type=1)

    def gripper_outputs(self, timeout=120.0):
        return tuple(self.srv(GetToolDigitalOutput, '/io/get_tool_digital_output', index=i, timeout=timeout).value
                     for i in (1, 2))

    def on_gripper_ready(self, req, res):
        try:
            outputs = self.gripper_outputs(timeout=2.0)
            res.success = outputs in ((1, 0), (0, 1))
            res.message = f'그리퍼 출력 {outputs}'
        except RuntimeError as exc:
            res.success, res.message = False, str(exc)
        return res

    def gripper(self, close):
        target = (1, 0) if close else (0, 1)
        current = self.gripper_outputs()
        if current == target:
            return
        if current not in ((0, 1), (1, 0)):
            raise RuntimeError(f'그리퍼 열림·닫힘 상태 확인 필요: {current}')
        # 같은 열기 출력을 반복하면 로봇이 SAFE_OFF에 들어간다.
        self.srv(SetToolDigitalOutput, '/io/set_tool_digital_output', index=current.index(1)+1, value=0)
        time.sleep(.2)
        self.srv(SetToolDigitalOutput, '/io/set_tool_digital_output', index=target.index(1)+1, value=1)
        time.sleep(self.grip['settle_s'])
        if self.gripper_outputs() != target:
            raise RuntimeError('그리퍼 출력 변경 미확인')

    def pick_visible(self, source, marker_id=-1):
        if source not in SLOTS:
            raise RuntimeError(f'재고 위치가 아님: {source}')
        ids = case_ids(SLOTS.index(source))
        if marker_id != -1:
            if marker_id not in ids:
                raise RuntimeError(f'{source}에서 집을 수 없는 마커 {marker_id}번')
            ids = {marker_id}
        flange = self.flange()
        mid, coarse = self.camera.handle(flange, ids, close_view=False)
        # 원거리에서는 깊이로 관측 위치만 정하고, 집기 전에 동일 ID를 가까이서 다시 측정한다.
        view_z = max(OBSERVE_Z_M, coarse[2, 3] + TIP_M + .14)
        view = vertical_flange(coarse, flange, view_z - TIP_M)
        self.stage(f'{source} 마커 {mid} 가까이 보기')
        self.movel(T_to_posx(view))
        flange = self.flange()
        _, marker = self.camera.handle(flange, {mid}, close_view=True)
        if np.linalg.norm(marker[:3, 3] - coarse[:3, 3]) > .04:
            raise RuntimeError('재측정한 손잡이 위치가 40mm 이상 달라짐')
        top = marker[2, 3]
        target = vertical_flange(marker, flange, top + CLEAR_M)
        self.stage(f'마커 {mid} 손잡이 위 접근')
        self.movel(T_to_posx(target))
        self.gripper(False)
        target[2, 3] = top + TIP_M - BITE_M
        self.movel(T_to_posx(target), arrival_mm=GRIP_ARRIVAL_MM)
        self.gripper(True)
        self.stage(f'마커 {mid} 들기')
        target[2, 3] += CLEAR_M
        self.movel(T_to_posx(target))
        target[2, 3] = view_z
        self.movel(T_to_posx(target))
        return mid

    def pick_station(self, source, marker_id):
        if source not in BOXES and source != 'DROP':
            raise RuntimeError(f'진열 칸 또는 DROP이 아님: {source}')
        if marker_id != -1 and product_of(marker_id) < 0:
            raise RuntimeError(f'상품 마커 번호 오류: {marker_id}')
        place = self.places[source]
        self.movej(place['look_j'])
        nominal = posx_to_T(place['grip_x'])
        ids = {marker_id} if marker_id != -1 else set().union(*(case_ids(i) for i in range(len(SLOTS))))
        upper = source in ('BOX3', 'BOX4')
        limit = place.get('pick_max_offset_m', place.get('max_offset_m', self.max_offset))
        for attempt in (1, 2):
            flange = self.flange()
            mid, marker = self.camera.handle(flange, ids, close_view=False, outward=-nominal[:3, 2],
                                             drop=(source == 'DROP'), unique=True)
            approach, grip = station_grasp(self.places, source, marker, limit)
            if not upper:
                retreat = approach
                break
            try:
                approach, grip, retreat = self.grasp_path.choose(source, self.joint_angles(), flange, approach, grip)
                break
            except ModelPoseMismatch as exc:
                if attempt == 2:
                    raise
                ids = {mid}
                self.stage(f'{exc} · 정지 상태에서 관절·플랜지·마커 재측정')
                self.wait_correction_ready()
        self.stage(f'{source} 마커 {mid} 비전 접근')
        self.movel(approach)
        self.gripper(False)
        self.stage(f'{source} 마커 {mid} 측정 위치에서 잡기')
        self.movel(grip, arrival_mm=GRIP_ARRIVAL_MM)
        self.gripper(True)
        if upper:
            self.stage(f'{source} 마커 {mid} 대각선으로 빼기')
        self.movel(retreat)
        if not upper:
            self.movej(place['look_j'])
        if self.camera.still_at_source(self.flange(), mid, marker[:3, 3], -nominal[:3, 2],
                                       drop=(source == 'DROP'), require_source_in_view=upper):
            raise MissedGrasp(f'{source}에 마커 {mid}번이 그대로 보임')
        return mid

    def execute(self, goal):
        self.goal = goal
        g = goal.request
        result = RobotTask.Result()
        off = (g.offset.x, g.offset.y, g.offset.z)
        try:
            self.wait_unheld()
            limit = self.places.get(g.place, {}).get('max_offset_m', self.max_offset)
            if max(abs(v) for v in off) > limit:
                raise RuntimeError(f'보정값 {off}가 허용 범위 ±{limit} m 초과')
            if self.srv(GetRobotState, '/system/get_robot_state').robot_state != 1:
                raise RuntimeError('로봇이 대기 상태가 아님')
            if not self.speed_applied:
                self.srv(ChangeOperationSpeed, '/motion/change_operation_speed', speed=self.speed_percent)
                self.speed_applied = True
            if g.kind == 'HOME':
                self.stage('대기 자세')
                self.movej(self.home_j)
            elif g.place not in self.places:
                raise RuntimeError(f'모르는 위치: {g.place}')
            elif g.kind == 'LOOK':
                self.stage(f'{g.place} 보기')
                self.movej(self.places[g.place]['look_j'])
            elif g.kind in ('PICK', 'PICK_VISIBLE'):
                if any(off):
                    raise RuntimeError('비전 집기에는 별도의 고정 offset을 적용할 수 없음')
                if g.place in SLOTS:
                    marker = self.pick_visible(g.place, g.marker_id)
                else:
                    marker = self.pick_station(g.place, g.marker_id)
                result.message = str(marker)
            elif g.kind == 'PLACE':
                p = self.places[g.place]
                approach, release = p['approach_x'], p['grip_x']
                if g.place in ('BOX3', 'BOX4'):
                    approach, release = list(approach), list(release)
                    release[2] += 10.0  # 상단 칸은 티칭한 놓기 위치보다 베이스 Z로 10 mm 위에서 연다.
                    approach[2] = release[2]
                self.stage(f'{g.place} 접근')
                self.movel(approach, off)
                self.stage(f'{g.place} 놓기')
                self.movel(release, off)
                self.gripper(False)
                self.stage(f'{g.place} 빠지기')
                self.movel(approach, off)
            else:
                raise RuntimeError(f'모르는 작업: {g.kind}')
            goal.succeed()
            result.success = True
        except MissedGrasp as exc:
            self.get_logger().warn(str(exc))
            goal.abort()
            result.message = MissedGrasp.action_message
        except Canceled:
            self.halt()
            goal.canceled()
            result.message = '취소됨'
        except Exception as exc:
            self.halt()
            goal.abort()
            result.message = str(exc)
            self.get_logger().error(result.message)
        finally:
            self.goal = None
            self.busy.release()
        return result

    def halt(self):
        try:
            call(self, self.srv_clients, MoveStop, self.ns + '/motion/move_stop', timeout=2.0, stop_mode=1)
        except RuntimeError as exc:
            self.get_logger().warn(str(exc))


def main():
    spin(RobotLink)
