"""/robot/task 액션을 두산 드라이버 서비스로 실행 (HOME, LOOK, PICK, PLACE)"""
import threading
import time

import yaml
from dsr_msgs2.srv import CheckMotion, MoveJoint, MoveLine, MoveStop, SetToolDigitalOutput
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from store_robot_interfaces.action import RobotTask

from store_robot.handeye_math import grip_path
from store_robot.ros_util import CB, call, spin


class Canceled(Exception):
    pass


class RobotLink(Node):
    def __init__(self):
        super().__init__('robot_link')
        self.declare_parameter('poses_file', '')
        self.declare_parameter('robot_ns', '/dsr01')
        self.declare_parameter('vel_j', 30.0)
        self.declare_parameter('vel_l', 80.0)
        self.ns = self.get_parameter('robot_ns').value
        with open(self.get_parameter('poses_file').value, encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        self.home_j = cfg['home_j']
        self.places = cfg['places']
        self.grip = cfg['gripper']
        # 열린 상태에서 다시 열기를 보내면 팔 전원이 꺼짐
        self.grip_closed = self.grip.get('initial', 'open') == 'closed'
        self.max_offset = cfg.get('max_offset_m', 0.03)
        self.srv_clients = {}
        self.goal = None
        self.busy = threading.Lock()
        ActionServer(self, RobotTask, '/robot/task', self.execute, callback_group=CB,
                     goal_callback=self.on_goal, cancel_callback=lambda _g: CancelResponse.ACCEPT)
        self.get_logger().info(f'위치 {len(self.places)}개: {", ".join(self.places)}')
        taught = cfg.get('taught', {})
        left = [f'{p}.{f}' for p, v in self.places.items() for f in ('look_j', 'approach_x', 'grip_x')
                if f not in taught.get(p, [])]
        if left:
            self.get_logger().warn(f'아직 티칭 안 된 항목 {len(left)}개 (임시값): {", ".join(left[:6])}'
                                   + (' ...' if len(left) > 6 else ''))

    def on_goal(self, req):
        if self.busy.acquire(blocking=False):
            return GoalResponse.ACCEPT
        self.get_logger().warn(f'실행 중이라 거절: {req.kind} {req.place}')
        return GoalResponse.REJECT

    def srv(self, srv_type, name, **kw):
        if self.goal is not None and self.goal.is_cancel_requested:
            raise Canceled()
        res = call(self, self.srv_clients, srv_type, self.ns + name, **kw)
        if not res.success:
            raise RuntimeError(f'{name} 실패')
        return res

    def stage(self, text):
        self.get_logger().info(text)
        self.goal.publish_feedback(RobotTask.Feedback(stage=text))

    def wait_motion(self):
        time.sleep(0.15)
        deadline = time.monotonic() + 600
        while self.srv(CheckMotion, '/motion/check_motion').status != 0:   # 0 = IDLE
            if time.monotonic() > deadline:
                raise RuntimeError('이동 완료 대기 시간 초과')
            time.sleep(0.05)

    def movej(self, j):
        v = float(self.get_parameter('vel_j').value)
        self.srv(MoveJoint, '/motion/move_joint', pos=[float(x) for x in j], vel=v, acc=v, sync_type=1)
        self.wait_motion()

    def movel(self, x, offset=(0.0, 0.0, 0.0)):
        v = float(self.get_parameter('vel_l').value)
        pos = [float(a) for a in x]
        for i in range(3):
            pos[i] += offset[i] * 1000.0          # m -> mm
        self.srv(MoveLine, '/motion/move_line', pos=pos, vel=[v, 30.0], acc=[v, 30.0], sync_type=1)
        self.wait_motion()

    def gripper(self, close):
        if close == self.grip_closed:
            self.get_logger().info(f'그리퍼 이미 {"닫힘" if close else "열림"} -> 명령 생략')
            return
        self.srv(SetToolDigitalOutput, '/io/set_tool_digital_output', index=1, value=0)
        self.srv(SetToolDigitalOutput, '/io/set_tool_digital_output', index=2, value=0)
        time.sleep(0.2)
        self.srv(SetToolDigitalOutput, '/io/set_tool_digital_output', index=1 if close else 2, value=1)
        time.sleep(self.grip['settle_s'])
        self.grip_closed = close

    def execute(self, goal):
        self.goal = goal
        g = goal.request
        result = RobotTask.Result()
        off = (g.offset.x, g.offset.y, g.offset.z)
        try:
            if max(abs(v) for v in off) > self.max_offset:
                raise RuntimeError(f'보정값 {off}가 허용 범위 ±{self.max_offset} m 초과')
            if g.kind == 'HOME':
                self.stage('대기 자세')
                self.movej(self.home_j)
            elif g.place not in self.places:
                raise RuntimeError(f'모르는 위치: {g.place}')
            elif g.kind == 'LOOK':
                self.stage(f'{g.place} 보기')
                self.movej(self.places[g.place]['look_j'])
            elif g.kind in ('PICK', 'PLACE'):
                p = self.places[g.place]
                pick = g.kind == 'PICK'
                if 'pre_mm' in p:
                    pre_a, pre_g, back = grip_path(p['approach_x'], p['grip_x'], p['pre_mm'])
                    path_in = [p['approach_x'], pre_a, pre_g] if pick else [back, pre_g]
                    path_out = [pre_g, back] if pick else [pre_g, pre_a, p['approach_x']]
                else:
                    path_in, path_out = [p['approach_x']], [p['approach_x']]
                self.stage(f'{g.place} 접근')
                for x in path_in:
                    self.movel(x, off)
                if pick:
                    self.gripper(False)
                self.stage(f'{g.place} {"잡기" if pick else "놓기"}')
                self.movel(p['grip_x'], off)
                self.gripper(pick)
                self.stage(f'{g.place} 빠지기')
                for x in path_out:
                    self.movel(x, off)
            else:
                raise RuntimeError(f'모르는 작업: {g.kind}')
            goal.succeed()
            result.success = True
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
