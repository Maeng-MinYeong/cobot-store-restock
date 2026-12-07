"""티칭 도구

  ros2 run store_robot teach   (help로 명령 목록)
"""
import os
import shutil
import sys
import threading
import time

import rclpy
import yaml
from dsr_msgs2.srv import CheckMotion, GetCurrentPosj, GetCurrentToolFlangePosx, MoveJoint, MoveLine
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from store_robot_interfaces.srv import TeachRef

from store_robot.handeye_math import approach_of
from store_robot.logic import CASES_PER_PRODUCT, SLOT_MARKER_BASE, SLOTS
from store_robot.ros_util import call

HELP = """
  list                          티칭 상태
  pos                           현재 관절·공구 자세
  S1 look|grip                  현재 자세 저장 (approach 는 grip 에서 자동 계산, 따로 저장도 가능)
  home                          현재 관절 자세를 대기 자세로 저장
  j <축1~6> <deg>               관절 이동  예) j 1 +5
  x <x|y|z> <mm>                공구 이동  예) x z -10
  go <위치> look|approach|grip  저장한 자세로 이동
  ref <위치> case|slot [ID]     보정 기준 기록
  q                             끝
"""

FIELDS = {'look': 'look_j', 'approach': 'approach_x', 'grip': 'grip_x'}
REQUIRED = ('look_j', 'grip_x')     # approach_x 는 없으면 grip_x 에서 계산
HEADER = """# 티칭 위치 (teach 도구가 저장. taught = 실제로 티칭한 항목, 없는 항목은 아직 임시값)
# look_j: 손목 카메라로 그 자리를 보는 관절 자세 [deg]
# grip_x: 잡기·놓기 자세 [mm, deg ZYZ], 두산 base 기준 (펜던트 TCP 설정과 같게 유지)
# approach_x: 없으면 grip_x 에서 공구축 반대로 approach_mm(기본 80) 물러난 자세로 계산 (적으면 그 값을 씀)
#   BOX*: 진열 칸에 물건을 놓는 자세
#   S*  : 재고 보기 자세에서 상품 마커와 정렬 깊이로 위에서 잡을 위치를 결정
"""
JOG_VEL_J, JOG_VEL_L, GO_VEL_J, GO_VEL_L = 10.0, 20.0, 10.0, 30.0


class Teach(Node):
    def __init__(self):
        super().__init__('teach')
        ws = os.environ.get('STORE_WS', os.path.expanduser('~/store_ws'))
        default = os.path.join(ws, 'src/store_robot/config/poses.yaml')
        self.declare_parameter('poses_file', default)
        self.declare_parameter('robot_ns', '/dsr01')
        self.path = self.get_parameter('poses_file').value
        self.ns = self.get_parameter('robot_ns').value
        self.cfg = yaml.safe_load(open(self.path, encoding='utf-8'))
        self.cfg.setdefault('taught', {})
        self.backed_up = False
        self.srv_clients = {}

    def posj(self):
        return [round(float(v), 2) for v in call(self, self.srv_clients, GetCurrentPosj,
                                                  self.ns + '/aux_control/get_current_posj', timeout=5.0).pos]

    def posx(self):
        # get_current_posx가 0을 반환해서 플랜지 좌표 사용
        res = call(self, self.srv_clients, GetCurrentToolFlangePosx, self.ns + '/aux_control/get_current_tool_flange_posx', timeout=5.0, ref=0)
        if not any(res.pos):
            raise RuntimeError('현재 좌표가 전부 0 (드라이버 응답 이상)')
        return [round(float(v), 2) for v in res.pos[:6]]

    def wait(self):
        time.sleep(0.15)
        while call(self, self.srv_clients, CheckMotion, self.ns + '/motion/check_motion', timeout=5.0).status != 0:
            time.sleep(0.05)

    def movej(self, pos, vel, relative=False):
        r = call(self, self.srv_clients, MoveJoint, self.ns + '/motion/move_joint', timeout=10.0,
                 pos=[float(v) for v in pos], vel=vel, acc=vel, mode=int(relative), sync_type=1)
        if not r.success:
            raise RuntimeError('move_joint 실패 (관절 한계?)')
        self.wait()

    def movel(self, pos, vel, relative=False):
        r = call(self, self.srv_clients, MoveLine, self.ns + '/motion/move_line', timeout=10.0,
                 pos=[float(v) for v in pos], vel=[vel, 20.0], acc=[vel, 20.0], ref=0,
                 mode=int(relative), sync_type=1)
        if not r.success:
            raise RuntimeError('move_line 실패 (도달 불가 자세?)')
        self.wait()

    def save(self):
        owner = os.stat(os.path.dirname(self.path))
        if not self.backed_up and os.path.exists(self.path):
            bak = f'{self.path}.bak-{time.strftime("%Y%m%d-%H%M%S")}'
            shutil.copy2(self.path, bak)
            os.chown(bak, owner.st_uid, owner.st_gid)
            self.backed_up = True
        body = yaml.safe_dump(self.cfg, allow_unicode=True, sort_keys=False, default_flow_style=None, width=140)
        with open(self.path + '.tmp', 'w', encoding='utf-8') as f:
            f.write(HEADER + body)
        os.chown(self.path + '.tmp', owner.st_uid, owner.st_gid)   # 컨테이너(root)에서 저장해도 호스트 사용자 소유로
        os.replace(self.path + '.tmp', self.path)

    def mark(self, place, field):
        done = self.cfg['taught'].setdefault(place, [])
        if field not in done:
            done.append(field)

    def run(self, line):
        a = line.split()
        if not a:
            return ''
        cmd = a[0]
        places = self.cfg['places']
        if cmd == 'help':
            return HELP
        if cmd == 'list':
            rows = [f"home      {'✔' if self.cfg['taught'].get('home') else '·'} {self.cfg['home_j']}"]
            for p in places:
                t = self.cfg['taught'].get(p, [])
                auto = '' if 'approach_x' in places[p] else '  (approach 자동)'
                rows.append(f'{p:5s}  ' + '  '.join(f"{'✔' if f in t else '·'} {k}" for k, f in FIELDS.items()
                                                     if f in REQUIRED or f in places[p]) + auto)
            left = sum(1 for p in places for f in REQUIRED if f not in self.cfg['taught'].get(p, []))
            return '\n'.join(rows) + f'\n남은 임시값 {left}개 / {len(places) * len(REQUIRED)}'
        if cmd == 'pos':
            return f'관절 {self.posj()}\n공구 {self.posx()}'
        if cmd == 'home':
            self.cfg['home_j'] = self.posj()
            self.cfg['taught']['home'] = ['home_j']
            self.save()
            return f"대기 자세 저장 {self.cfg['home_j']}"
        if cmd in places and len(a) == 2 and a[1] in FIELDS:
            field = FIELDS[a[1]]
            places[cmd][field] = self.posj() if field == 'look_j' else self.posx()
            self.mark(cmd, field)
            self.save()
            return f'{cmd}.{field} 저장 {places[cmd][field]}'
        if cmd == 'j' and len(a) == 3:
            axis, deg = int(a[1]), float(a[2])
            if not 1 <= axis <= 6 or abs(deg) > 20:
                return '축은 1~6, 한 번에 ±20° 이하'
            d = [0.0] * 6
            d[axis - 1] = deg
            self.movej(d, JOG_VEL_J, relative=True)
            return f'관절 {self.posj()}'
        if cmd == 'x' and len(a) == 3 and a[1] in 'xyz':
            mm = float(a[2])
            if abs(mm) > 50:
                return '한 번에 ±50 mm 이하'
            d = [0.0] * 6
            d['xyz'.index(a[1])] = mm
            self.movel(d, JOG_VEL_L, relative=True)
            return f'공구 {self.posx()}'
        if cmd == 'go' and len(a) == 3 and (a[1] == 'home' or (a[1] in places and a[2] in FIELDS)):
            field = 'home_j' if a[1] == 'home' else FIELDS[a[2]]
            if a[1] == 'home':
                target = self.cfg['home_j']
            elif field == 'approach_x':
                target = [round(v, 2) for v in approach_of(places[a[1]], self.cfg.get('approach_mm', 80))]
            else:
                target = places[a[1]][field]
            if input(f'{a[1]}.{field} {target} 로 천천히 이동합니다. 주변 확인 후 y: ').strip() != 'y':
                return '취소'
            (self.movej if field.endswith('_j') else self.movel)(target, GO_VEL_J if field.endswith('_j') else GO_VEL_L)
            return '도착'
        if cmd == 'ref' and len(a) in (3, 4) and a[1] in places and a[2] in ('case', 'slot'):
            if len(a) == 4:
                mid = int(a[3])
            elif a[2] == 'slot' and a[1] in SLOTS:
                mid = SLOT_MARKER_BASE + SLOTS.index(a[1])
            elif a[1] in SLOTS:
                mid = SLOTS.index(a[1]) * CASES_PER_PRODUCT
            elif a[1].startswith('BOX'):
                mid = (int(a[1][3:]) - 1) * CASES_PER_PRODUCT
            else:
                return '케이스 마커 ID를 적어 주세요 (0~11, 같은 종류 아무거나)  예) ref S2 case 4'
            r = call(self, self.srv_clients, TeachRef, '/planner/teach_ref', timeout=120.0,
                     place=a[1], kind=a[2], marker_id=mid)
            return ('기준 저장: ' if r.success else '실패: ') + r.message
        return '모르는 명령 (help)'


def main():
    rclpy.init(args=sys.argv)
    node = Teach()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    print(f'티칭 파일: {node.path}\n' + node.run('help') + node.run('list'), flush=True)
    try:
        for line in sys.stdin:
            if line.strip() == 'q':
                break
            try:
                print(node.run(line.strip()), flush=True)
            except (RuntimeError, ValueError) as exc:
                print(f'[오류] {exc}', flush=True)
            print('> ', end='', flush=True)
    finally:
        rclpy.shutdown()
