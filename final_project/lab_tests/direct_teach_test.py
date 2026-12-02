"""드라이버 연결 중 팔 직접 교시 버튼 시험

  docker compose run --rm store python3 /store_ws/lab_tests/direct_teach_test.py

  m      수동 모드 (팔의 직접 교시 버튼으로 끌어 보기)
  a      자동 모드 (ROS 이동 명령용)
  p      모드·상태·현재 자세 출력
  s 이름  현재 자세를 data/direct_teach_log.yaml 에 기록 (poses.yaml 은 건드리지 않음)
  t      자동 모드에서 J6 +3° 갔다 오기 (이동 명령이 되는지)
  q      끝 (항상 자동 모드로 되돌림)
"""
import os
import signal
import sys
import threading
import time

import rclpy
import yaml
from dsr_msgs2.srv import (CheckMotion, GetCurrentPosj, GetCurrentToolFlangePosx, GetRobotMode, GetRobotState,
                           MoveJoint, SetRobotMode)
from rclpy.executors import MultiThreadedExecutor

from store_robot.ros_util import call

NS = '/dsr01'
LOG = os.path.expanduser('~/.ros/direct_teach_log.yaml')
MODES = {0: '수동(MANUAL)', 1: '자동(AUTONOMOUS)', 2: '측정(MEASURE)'}
STATES = {0: '초기화', 1: '대기(STANDBY)', 2: '이동 중', 3: '서보 꺼짐(SAFE_OFF)', 4: '직접 교시 중(TEACHING)',
          5: '안전 정지(SAFE_STOP)', 6: '비상 정지'}

rclpy.init()
node = rclpy.create_node('direct_teach_test')
ex = MultiThreadedExecutor()
ex.add_node(node)
threading.Thread(target=ex.spin, daemon=True).start()
clients = {}


def srv(t, name, **kw):
    return call(node, clients, t, NS + name, timeout=10.0, **kw)


def set_mode(m):
    ok = srv(SetRobotMode, '/system/set_robot_mode', robot_mode=m).success
    print(f'모드 → {MODES[m]}: {"성공" if ok else "실패"}', flush=True)


def status():
    mode = srv(GetRobotMode, '/system/get_robot_mode').robot_mode
    state = srv(GetRobotState, '/system/get_robot_state').robot_state
    j = [round(float(v), 2) for v in srv(GetCurrentPosj, '/aux_control/get_current_posj').pos]
    x = [round(float(v), 2) for v in srv(GetCurrentToolFlangePosx, '/aux_control/get_current_tool_flange_posx', ref=0).pos]
    print(f'모드 {MODES.get(mode, mode)} / 상태 {STATES.get(state, state)}\n  관절 {j}\n  플랜지 {x}', flush=True)
    return j, x


def wait_motion():
    time.sleep(0.15)
    while srv(CheckMotion, '/motion/check_motion').status != 0:
        time.sleep(0.05)


def jog_test():
    if srv(GetRobotMode, '/system/get_robot_mode').robot_mode != 1:
        print('자동 모드가 아님 → 먼저 a', flush=True)
        return
    j0 = list(srv(GetCurrentPosj, '/aux_control/get_current_posj').pos)
    if input('J6 를 +3° 갔다 옵니다. 주변 확인 후 y: ').strip() != 'y':
        return
    for target in ([*j0[:5], j0[5] + 3], j0):
        r = srv(MoveJoint, '/motion/move_joint', pos=[float(v) for v in target], vel=10.0, acc=10.0, sync_type=1)
        if not r.success:
            print('이동 명령 거절됨', flush=True)
            return
        wait_motion()
    print('이동 명령 정상', flush=True)


def save(name):
    j, x = status()
    log = {}
    if os.path.exists(LOG):
        log = yaml.safe_load(open(LOG, encoding='utf-8')) or {}
    log[name] = {'posj': j, 'flange_posx': x, 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, 'w', encoding='utf-8') as f:
        yaml.safe_dump(log, f, allow_unicode=True, sort_keys=False)
    print(f'기록: {name} → {LOG}', flush=True)


def restore_and_exit(*_):
    try:
        set_mode(1)
    except Exception as exc:
        print(f'자동 모드 복귀 실패: {exc}  → 펜던트에서 확인', flush=True)
    rclpy.shutdown()
    sys.exit(0)


signal.signal(signal.SIGINT, restore_and_exit)
signal.signal(signal.SIGTERM, restore_and_exit)
time.sleep(1.0)
print(__doc__, flush=True)
try:
    status()
except Exception as exc:
    print(f'드라이버 응답 없음: {exc}  → docker compose up driver 먼저', flush=True)
    rclpy.shutdown()
    sys.exit(1)

while True:
    try:
        a = input('> ').split()
    except EOFError:
        break
    if not a:
        continue
    try:
        if a[0] == 'q':
            break
        elif a[0] == 'm':
            set_mode(0)
        elif a[0] == 'a':
            set_mode(1)
        elif a[0] == 'p':
            status()
        elif a[0] == 's' and len(a) == 2:
            save(a[1])
        elif a[0] == 't':
            jog_test()
        else:
            print('m / a / p / s 이름 / t / q', flush=True)
    except Exception as exc:
        print(f'오류: {exc}', flush=True)
restore_and_exit()
