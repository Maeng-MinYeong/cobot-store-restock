"""실제 로봇 잡기 시험

  python3 grab_test.py onetake 0
  python3 grab_test.py plan|pre|open|close|auto|putback|movej|push|liftto ...
"""
import json
import os
import sys
import threading
import time

import numpy as np
import rclpy
from dsr_msgs2.srv import CheckMotion, GetCurrentToolFlangePosx, MoveLine, SetToolDigitalOutput
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from store_robot_interfaces.msg import MarkerArray
from tf2_ros import Buffer, TransformListener

from store_robot.handeye_math import T_to_posx, posx_to_T
from store_robot.offset import make_T
from store_robot.ros_util import call

S = os.path.expanduser('~/.ros/grab_test/')
os.makedirs(S, exist_ok=True)
TCP_MM = 138.0      # 플랜지 -> 그리퍼 끝
CLEAR_MM = 50.0
VEL = 40.0
NS = '/dsr01'

rclpy.init()
node = rclpy.create_node('grab_test')
tfb = Buffer()
TransformListener(tfb, node)
ex = MultiThreadedExecutor()
ex.add_node(node)
threading.Thread(target=ex.spin, daemon=True).start()
clients = {}
latest = {}
node.create_subscription(MarkerArray, '/vision/markers', lambda m: latest.__setitem__('m', m), 10)
node.create_subscription(Image, '/camera/camera/depth/image_rect_raw', lambda m: latest.__setitem__('d', m), 2)
node.create_subscription(CameraInfo, '/camera/camera/depth/camera_info', lambda m: latest.__setitem__('dk', m), 2)
time.sleep(1.5)


def lookup(a, b):
    tf = tfb.lookup_transform(a, b, Time())
    t, q = tf.transform.translation, tf.transform.rotation
    return make_T([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def flange_posx_T():
    px = call(node, clients, GetCurrentToolFlangePosx, NS + '/aux_control/get_current_tool_flange_posx', ref=0).pos
    assert any(px), '좌표 0'
    return posx_to_T(list(px[:6]))


def to_ctrl():
    return flange_posx_T() @ np.linalg.inv(lookup('base_link', 'link_6'))


def movel_T(T):
    px = T_to_posx(T)
    print('이동 ->', np.round(px, 1).tolist(), flush=True)
    r = call(node, clients, MoveLine, NS + '/motion/move_line', pos=px, vel=[VEL, 20.0], acc=[VEL, 20.0], sync_type=1)
    if not r.success:
        raise SystemExit('move_line 실패')
    time.sleep(0.15)
    while call(node, clients, CheckMotion, NS + '/motion/check_motion').status != 0:
        time.sleep(0.05)


GRIP_STATE = S + 'grip_state.txt'


def gripper(close):
    want = 'closed' if close else 'open'
    try:
        now = open(GRIP_STATE).read().strip()
    except OSError:
        now = ''
    if now == want:
        print(f'그리퍼 이미 {want} -> 명령 생략', flush=True)
        return
    for i in (1, 2):
        call(node, clients, SetToolDigitalOutput, NS + '/io/set_tool_digital_output', index=i, value=0)
    time.sleep(0.2)
    call(node, clients, SetToolDigitalOutput, NS + '/io/set_tool_digital_output', index=1 if close else 2, value=1)
    time.sleep(1.0)
    open(GRIP_STATE, 'w').write(want)


def plan(mid):
    C = to_ctrl()
    samples = []
    for _ in range(15):
        m = latest.get('m')
        k = next((k for k in m.markers if k.id == mid), None) if m else None
        if k is not None:
            T_bo = lookup('base_link', m.header.frame_id)
            p, o = k.pose.position, k.pose.orientation
            samples.append(C @ T_bo @ make_T([p.x, p.y, p.z], [o.x, o.y, o.z, o.w]))
        time.sleep(0.07)
    if len(samples) < 5:
        raise SystemExit(f'마커 {mid} 인식 부족 ({len(samples)})')
    pos = np.median([s[:3, 3] for s in samples], axis=0)
    M = samples[len(samples) // 2].copy()
    M[:3, 3] = pos
    z_at = depth_probe(C)
    top = z_at(pos)
    ring = [z_at(pos + 0.06 * (c * M[:3, 0] + s * M[:3, 1])) for c, s in
            ((1, 0), (-1, 0), (0, 1), (0, -1), (.7, .7), (-.7, .7), (.7, -.7), (-.7, -.7))]
    ring = [r for r in ring if r is not None]
    return finish_plan(mid, M, pos, top, ring)


def depth_probe(C):
    time.sleep(0.3)
    d, dk = latest['d'], latest['dk']
    depth = np.frombuffer(d.data, np.uint16).reshape(d.height, d.width) * 1e-3
    K = np.array(dk.k).reshape(3, 3)
    T_db = np.linalg.inv(C @ lookup('base_link', d.header.frame_id))

    def z_at(pt_ctrl):
        q = T_db @ np.array([*pt_ctrl, 1.0])
        u, v = (K @ (q[:3] / q[2]))[:2].astype(int)
        win = depth[max(v - 3, 0):v + 4, max(u - 3, 0):u + 4]
        win = win[win > 0]
        if not len(win):
            return None
        q2 = q[:3] / q[2] * np.median(win)
        return (np.linalg.inv(T_db) @ np.array([*q2, 1.0]))[2]
    return z_at


def finish_plan(mid, M, pos, top, ring):
    out = {'id': mid, 'M': M.tolist(), 'pos_mm': (pos * 1000).round(1).tolist(),
           'normal': M[:3, 2].round(3).tolist(),
           'depth_top_mm': None if top is None else round(top * 1000, 1),
           'depth_ring_mm': [round(r * 1000, 1) for r in ring]}
    json.dump(out, open(S + 'plan.json', 'w'), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != 'M'}, ensure_ascii=False))
    if ring and top is not None:
        print(f'블록 높이(마커면 - 둘레 중앙값) ≈ {(top - np.median(ring)) * 1000:.0f} mm, 마커 높이(제어기 Z) {pos[2] * 1000:.0f} mm')
    return M, top


def target_flange(M, tip_above_mm):
    n = np.array([0.0, 0.0, 1.0])          # 수직 접근
    cur = flange_posx_T()
    cands = []
    for i in (0, 1):
        c = M[:3, i] - (M[:3, i] @ n) * n
        cands += [s * c / np.linalg.norm(c) for s in (1, -1)]
    x = max(cands, key=lambda c: float(c @ cur[:3, 0]))
    z = -n
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = M[:3, 3] + n * (TCP_MM + tip_above_mm) / 1000
    return T


def state_ok():
    from dsr_msgs2.srv import GetRobotState
    st = call(node, clients, GetRobotState, NS + '/system/get_robot_state').robot_state
    if st != 1:
        raise SystemExit(f'로봇 상태 {st} (STANDBY 아님) -> 중단')


def tool_at(M, tip_z):
    T = target_flange(M, 0)
    T[2, 3] = tip_z + TCP_MM / 1000
    return T


def auto(mid, look_z_mm=560.0, bite_mm=25.0, lift_mm=50.0, place=True):
    step = lambda t: print(f'== {t}', flush=True)
    state_ok()
    step('위로 (보기 자세)')
    cur = flange_posx_T()
    cur[2, 3] = look_z_mm / 1000
    movel_T(cur)
    look = cur.copy()
    time.sleep(1.0)
    step('마커 보기')
    M, top = plan(mid)
    if top is None or abs(top - M[2, 3]) > 0.04:
        raise SystemExit(f'깊이 높이 {top} 와 마커 높이 {M[2, 3]:.3f} 차이가 큼 -> 중단')
    step('블록 위 5 cm, 그리퍼 열기')
    movel_T(tool_at(M, top + CLEAR_MM / 1000))
    gripper(False)
    state_ok()
    time.sleep(0.5)
    z_at = depth_probe(to_ctrl())
    xy = M[:3, 3].copy()
    near = [z for z in (z_at(np.array([xy[0], xy[1], top])) for _ in range(5)) if z is not None]
    if near:
        top_near = float(np.median(near))
        print(f'가까이서 다시 잰 윗면 {top_near * 1000:.1f} mm (멀리서 {top * 1000:.1f})', flush=True)
        if abs(top_near - top) > 0.04:
            raise SystemExit('다시 잰 높이 차이 40 mm 초과 -> 중단')
        top = top_near
    else:
        print('가까이서 깊이 못 읽음 -> 멀리서 잰 값 사용', flush=True)
    step(f'{bite_mm:.0f} mm 물리게 내려가 잡기')
    movel_T(tool_at(M, top - bite_mm / 1000))
    gripper(True)
    state_ok()
    step(f'{lift_mm:.0f} mm 들기')
    movel_T(tool_at(M, top - bite_mm / 1000 + lift_mm / 1000))
    time.sleep(1.0)
    state_ok()
    if not place:
        print('들고 멈춤', flush=True)
        return M, top, tool_at(M, top - bite_mm / 1000), look
    step('제자리에 놓기')
    movel_T(tool_at(M, top - bite_mm / 1000))
    gripper(False)
    state_ok()
    step('빠지기, 보기 자세로')
    movel_T(tool_at(M, top + CLEAR_MM / 1000))
    movel_T(look)
    state_ok()
    print('완료', flush=True)


def tilt_target():
    from dsr_msgs2.srv import GetCurrentPosj, GetCurrentSolutionSpace, Ikin
    cur = flange_posx_T()
    tip = cur[:3, 3] + cur[:3, 2] * TCP_MM / 1000
    f = np.array([tip[0], tip[1], 0.0])
    f /= np.linalg.norm(f)
    z = cur[:3, 2]
    ax = np.cross(z, f)
    ang = np.arccos(np.clip(z @ f, -1, 1))
    ax /= np.linalg.norm(ax)
    Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    Rr = np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx
    T = np.eye(4)
    T[:3, :3] = Rr @ cur[:3, :3]
    T[:3, 3] = tip - f * TCP_MM / 1000
    sol = call(node, clients, GetCurrentSolutionSpace, NS + '/aux_control/get_current_solution_space').sol_space
    r = call(node, clients, Ikin, NS + '/motion/ikin', pos=T_to_posx(T), sol_space=sol, ref=0)
    if not r.success:
        raise SystemExit('IK 실패 (도달 불가)')
    j0 = np.array(call(node, clients, GetCurrentPosj, NS + '/aux_control/get_current_posj').pos)
    j1 = np.array(r.conv_posj)
    print(f'회전 {np.degrees(ang):.0f}°, 그리퍼 끝 {np.round(tip * 1000, 1).tolist()} 고정, 앞 방향 {np.round(f, 2).tolist()}')
    print('목표 플랜지', np.round(T_to_posx(T), 1).tolist())
    print('관절 지금', np.round(j0, 1).tolist())
    print('관절 목표', np.round(j1, 1).tolist(), ' 변화', np.round(j1 - j0, 1).tolist())
    return j1


def posj_now():
    from dsr_msgs2.srv import GetCurrentPosj
    return np.array(call(node, clients, GetCurrentPosj, NS + '/aux_control/get_current_posj').pos)


def movej_abs(j, vel=15.0):
    from dsr_msgs2.srv import MoveJoint
    state_ok()
    print('관절 이동 ->', np.round(j, 1).tolist(), flush=True)
    r = call(node, clients, MoveJoint, NS + '/motion/move_joint', pos=[float(v) for v in j], vel=vel, acc=vel, sync_type=1)
    if not r.success:
        raise SystemExit('move_joint 실패')
    time.sleep(0.15)
    while call(node, clients, CheckMotion, NS + '/motion/check_motion').status != 0:
        time.sleep(0.05)
    state_ok()
    if np.abs(posj_now() - np.asarray(j)).max() > 1.0:
        raise SystemExit('목표 관절에 도착하지 않음 (컨트롤러가 거절했을 수 있음) -> 중단')


def wrist_tilt(deg):
    j = posj_now()
    j[4] += deg
    if abs(j[4]) > 135:
        raise SystemExit(f'J5 {j[4]:.1f} 한계 초과')
    movej_abs(j)


def push_mm(mm):
    from dsr_msgs2.srv import Ikin
    cur = flange_posx_T()
    tgt = cur.copy()
    tgt[:3, 3] += cur[:3, 2] * mm / 1000
    j0 = posj_now()
    best = None
    for sol in range(8):
        r = call(node, clients, Ikin, NS + '/motion/ikin', pos=T_to_posx(tgt), sol_space=sol, ref=0)
        if not r.success:
            continue
        j = np.array(r.conv_posj)
        alts = [j]
        for s4 in (180, -180):
            for s6 in (180, -180):
                a = j.copy()
                a[3] += s4
                a[4] = -a[4]
                a[5] += s6
                alts.append(a)
        for a in alts:
            if abs(a[3]) > 360 or abs(a[4]) > 135 or abs(a[5]) > 360:
                continue
            d = np.abs(a - j0).max()
            if best is None or d < best[0]:
                best = (d, a)
    if best is None or best[0] > 15:
        raise SystemExit(f'밀기 IK 이상 (관절 변화 {None if best is None else round(best[0], 1)}°) -> 중단')
    movej_abs(best[1], vel=10.0)


def onetake(mid):
    step = lambda t: print(f'== {t}', flush=True)
    M, top, grip_T, look = auto(mid, place=False)
    step('더 올리기')
    cur = flange_posx_T()
    cur[2, 3] = 0.440
    movel_T(cur)
    j_up = posj_now()
    step('고개 들기 (앞으로 90°)')
    wrist_tilt(-90)
    step('앞으로 5 cm 밀기')
    push_mm(50)
    step('5 cm 빼기')
    push_mm(-50)
    step('고개 내리기')
    movej_abs(j_up)
    step('제자리에 놓기')
    movel_T(grip_T)
    gripper(False)
    state_ok()
    step('빠지기, 보기 자세로')
    movel_T(tool_at(M, top + CLEAR_MM / 1000))
    movel_T(look)
    print('완료', flush=True)


cmd = sys.argv[1]
if cmd == 'plan':
    plan(int(sys.argv[2]) if len(sys.argv) > 2 else 0)
elif cmd == 'pre':
    M = np.array(json.load(open(S + 'plan.json'))['M'])
    T = target_flange(M, CLEAR_MM)
    cur = flange_posx_T()
    print(f'현재에서 {np.linalg.norm(T[:3, 3] - cur[:3, 3]) * 1000:.0f} mm, 회전 '
          f'{np.degrees(np.arccos(np.clip((np.trace(cur[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))):.0f}°')
    movel_T(T)
elif cmd == 'down':
    cur = flange_posx_T()
    cur[:3, 3] += cur[:3, 2] * float(sys.argv[2]) / 1000
    movel_T(cur)
elif cmd == 'lift':
    cur = flange_posx_T()
    cur[2, 3] += float(sys.argv[2]) / 1000
    movel_T(cur)
elif cmd == 'liftto':
    cur = flange_posx_T()
    cur[2, 3] = float(sys.argv[2]) / 1000
    movel_T(cur)
elif cmd in ('tiltplan', 'tilt'):
    j = tilt_target()
    if cmd == 'tilt':
        from dsr_msgs2.srv import MoveJoint
        state_ok()
        call(node, clients, MoveJoint, NS + '/motion/move_joint', pos=[float(v) for v in j], vel=15.0, acc=15.0, sync_type=1)
        time.sleep(0.15)
        while call(node, clients, CheckMotion, NS + '/motion/check_motion').status != 0:
            time.sleep(0.05)
        state_ok()
        print('회전 끝')
elif cmd == 'movej':
    from dsr_msgs2.srv import MoveJoint
    j = [float(v) for v in sys.argv[2:8]]
    state_ok()
    print('관절 이동 ->', j, flush=True)
    call(node, clients, MoveJoint, NS + '/motion/move_joint', pos=j, vel=15.0, acc=15.0, sync_type=1)
    time.sleep(0.15)
    while call(node, clients, CheckMotion, NS + '/motion/check_motion').status != 0:
        time.sleep(0.05)
    state_ok()
    print('도착', flush=True)
elif cmd in ('pushplan', 'push'):
    from dsr_msgs2.srv import GetCurrentPosj, GetCurrentSolutionSpace, Ikin, MoveJoint
    cur = flange_posx_T()
    tgt = cur.copy()
    tgt[:3, 3] += cur[:3, 2] * float(sys.argv[2]) / 1000
    j0 = np.array(call(node, clients, GetCurrentPosj, NS + '/aux_control/get_current_posj').pos)
    best = None
    for sol in range(8):
        r = call(node, clients, Ikin, NS + '/motion/ikin', pos=T_to_posx(tgt), sol_space=sol, ref=0)
        if not r.success:
            continue
        j = np.array(r.conv_posj)
        for cand in (j, j + [0, 0, 0, 180, 0, 180] * np.array([1, 1, 1, 1, -1, 1]) * 0 + np.array([0, 0, 0, 0, 0, 0])):
            pass
        alts = [j]
        for s4 in (180, -180):
            for s6 in (180, -180):
                a = j.copy(); a[3] += s4; a[4] = -a[4]; a[5] += s6
                alts.append(a)
        for a in alts:
            if abs(a[3]) > 360 or abs(a[4]) > 135 or abs(a[5]) > 360:
                continue
            d = np.abs(a - j0).max()
            if best is None or d < best[0]:
                best = (d, a)
    if best is None:
        raise SystemExit('IK 해 없음')
    d, j = best
    print('목표 플랜지', np.round(T_to_posx(tgt), 1).tolist())
    print('관절 지금', np.round(j0, 1).tolist())
    print('관절 목표', np.round(j, 1).tolist(), f' 최대 변화 {d:.1f}°')
    if cmd == 'push':
        if d > 15:
            raise SystemExit('관절 변화가 15° 넘음 -> 중단')
        state_ok()
        call(node, clients, MoveJoint, NS + '/motion/move_joint', pos=[float(v) for v in j], vel=10.0, acc=10.0, sync_type=1)
        time.sleep(0.15)
        while call(node, clients, CheckMotion, NS + '/motion/check_motion').status != 0:
            time.sleep(0.05)
        state_ok()
        print('밀기 끝', np.round(T_to_posx(flange_posx_T()), 1).tolist())
elif cmd == 'onetake':
    onetake(int(sys.argv[2]) if len(sys.argv) > 2 else 0)
elif cmd == 'putback':
    push_mm(-50)
    wrist_tilt(90)
    cur = flange_posx_T()
    cur[2, 3] = float(sys.argv[2]) / 1000
    movel_T(cur)
    gripper(False)
    state_ok()
    cur[2, 3] += 0.075
    movel_T(cur)
    print('놓고 빠짐', flush=True)
elif cmd == 'auto':
    auto(int(sys.argv[2]) if len(sys.argv) > 2 else 0, place='noplace' not in sys.argv)
elif cmd in ('open', 'close'):
    gripper(cmd == 'close')
    print(cmd, 'ok')
rclpy.shutdown()
