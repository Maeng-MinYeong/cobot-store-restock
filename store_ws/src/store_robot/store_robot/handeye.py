"""손-눈 보정 노드 (ChArUco 보드)

  ros2 run store_robot handeye                           # 수동
  ros2 run store_robot handeye --ros-args -p mode:=auto  # 자동

결과는 ~/.ros/handeye_camera.yaml, 확인 후 config/camera.yaml로 복사
"""
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from dsr_msgs2.srv import CheckMotion, GetCurrentTcp, GetCurrentToolFlangePosx, MoveLine
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from store_robot.handeye_math import METHODS, T_to_posx, compare, posx_to_T, residuals, solve
from store_robot.offset import make_T
from store_robot.ros_util import CB, call

# (기울기, 방향, 비틀기) deg
AUTO_VIEWS = [(0, 0, 0), (0, 0, 25), (0, 0, -25)] + [(t, a, r) for t, rs in ((15, (0, 20)), (25, (-20, 0)))
                                                     for a in (0, 90, 180, 270) for r in rs]
OPTICAL_IN_CAMERA_LINK = [-0.5, 0.5, -0.5, 0.5]


class HandEye(Node):
    def __init__(self):
        super().__init__('handeye')
        for name, value in (('mode', 'manual'), ('image_topic', '/camera/camera/color/image_raw'),
                            ('info_topic', '/camera/camera/color/camera_info'), ('base_frame', 'base_link'),
                            ('flange_frame', 'link_6'), ('camera_link', 'camera_link'), ('robot_ns', '/dsr01'),
                            ('cols', 5), ('rows', 7), ('square_m', 0.030), ('marker_m', 0.022),
                            ('min_corners', 12), ('out_file', os.path.expanduser('~/.ros/handeye_camera.yaml'))):
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value
        self.board = cv2.aruco.CharucoBoard((p('cols'), p('rows')), p('square_m'), p('marker_m'),
                                            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100))
        self.detector = cv2.aruco.CharucoDetector(self.board)
        self.bridge = CvBridge()
        self.K = self.D = None
        self.latest = None
        self.lock = threading.Lock()
        self.T_bg, self.T_ct = [], []
        self.srv_clients = {}
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, p('info_topic'), self.on_info, 10)
        self.create_subscription(Image, p('image_topic'), self.on_image, 2, callback_group=CB)

    def on_info(self, msg):
        if msg.k[0] > 0:
            self.K, self.D = np.array(msg.k, float).reshape(3, 3), np.array(msg.d, float)

    def on_image(self, msg):
        with self.lock:
            self.latest = (time.monotonic(), msg)

    def capture(self):
        with self.lock:
            latest = self.latest
        if latest is None or time.monotonic() - latest[0] > 0.5 or self.K is None:
            return '영상 또는 camera_info 없음'
        msg = latest[1]
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        cc, cid, _, _ = self.detector.detectBoard(img)
        n = 0 if cid is None else len(cid)
        if n < self.get_parameter('min_corners').value:
            return f'보드 코너 {n}개 (최소 {self.get_parameter("min_corners").value}): 보드가 다 보이게'
        obj, imgp = self.board.matchImagePoints(cc, cid)
        ok, rvec, tvec = cv2.solvePnP(obj, imgp, self.K, self.D)
        if not ok:
            return '보드 자세 계산 실패'
        err = float(np.sqrt(np.mean((cv2.projectPoints(obj, rvec, tvec, self.K, self.D)[0] - imgp) ** 2)) * np.sqrt(2))
        ct = np.eye(4)
        ct[:3, :3], ct[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.flatten()
        tf = self.tf.lookup_transform(self.get_parameter('base_frame').value, self.get_parameter('flange_frame').value, Time())
        t, q = tf.transform.translation, tf.transform.rotation
        self.T_bg.append(make_T([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]))
        self.T_ct.append(ct)
        self.optical_frame = msg.header.frame_id
        return f'{len(self.T_bg)}번째 저장: 코너 {n}개, 재투영 오차 {err:.2f}px, 보드 거리 {np.linalg.norm(tvec) * 100:.1f}cm'

    def compute(self):
        if len(self.T_bg) < 8:
            return f'자세가 {len(self.T_bg)}개뿐 (최소 8, 권장 15)'
        X = solve(self.T_bg, self.T_ct, 'PARK')
        lines = [f'자세 {len(self.T_bg)}개, 결과(PARK) 카메라 광학 좌표계 위치 (link_6 기준) {np.round(X[:3, 3] * 1000, 1)} mm']
        for m in METHODS:
            if m != 'PARK':
                dt, dr = compare(X, solve(self.T_bg, self.T_ct, m))
                lines.append(f'  {m:10s} 와의 차이: {dt:5.1f} mm, {dr:4.2f}°')
        dt, dr = residuals(self.T_bg, self.T_ct, X)
        lines.append(f'  잔차 (보드 위치 일관성): 최대 {dt:.1f} mm, {dr:.2f}°  -> 5 mm / 1° 넘으면 자세를 더 다양하게 다시')
        try:
            tf = self.tf.lookup_transform(self.get_parameter('camera_link').value, self.optical_frame, Time())
            q = tf.transform.rotation
            T_cl_opt = make_T([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z],
                              [q.x, q.y, q.z, q.w])
        except Exception:
            T_cl_opt = make_T([0, 0, 0], OPTICAL_IN_CAMERA_LINK)
        T_l6_cl = X @ np.linalg.inv(T_cl_opt)
        out = {'parent': self.get_parameter('flange_frame').value, 'child': self.get_parameter('camera_link').value,
               'xyz_m': [round(float(v), 5) for v in T_l6_cl[:3, 3]],
               'quat_xyzw': [round(float(v), 6) for v in rot_to_quat(T_l6_cl[:3, :3])]}
        path = self.get_parameter('out_file').value
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'# 손-눈 보정 결과 ({time.strftime("%Y-%m-%d %H:%M")}, 자세 {len(self.T_bg)}개, '
                    f'잔차 {dt:.1f} mm / {dr:.2f}°)\n')
            yaml.safe_dump(out, f, allow_unicode=True, sort_keys=False)
        lines.append(f'저장: {path}\n  link_6 -> camera_link {out["xyz_m"]} m, quat {out["quat_xyzw"]}')
        lines.append(f'  확인 후: cp {path} $STORE_WS/src/store_robot/config/camera.yaml && colcon build --packages-select store_robot')
        return '\n'.join(lines)

    def flange_tf(self):
        tf = self.tf.lookup_transform(self.get_parameter('base_frame').value, self.get_parameter('flange_frame').value, Time())
        t, q = tf.transform.translation, tf.transform.rotation
        return make_T([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])

    def run_auto(self):
        ns = self.get_parameter('robot_ns').value
        tcp = call(self, self.srv_clients, GetCurrentTcp, ns + '/tcp/get_current_tcp').info
        if tcp:
            raise RuntimeError(f'펜던트 TCP "{tcp}" 설정됨: 보정 중엔 TCP를 해제하거나 수동 모드를 쓰세요')
        print(self.capture(), flush=True)
        if not self.T_ct:
            raise RuntimeError('시작 자세에서 보드가 안 보임')
        X0 = self.estimate()
        T_b_opt = self.flange_tf() @ X0
        center = (T_b_opt @ self.T_ct[0] @ np.array([*board_center(self), 1.0]))[:3]
        print(f'보드 중심 (base) {np.round(center * 1000, 1)} mm. {len(AUTO_VIEWS)}개 자세를 돕니다. 비상정지 버튼을 손에 쥐세요.', flush=True)
        start = self.posx_matrix()
        for k, (tilt, az, roll) in enumerate(AUTO_VIEWS):
            z = T_b_opt[:3, 2]
            axis = np.cross(z, [np.cos(np.radians(az)), np.sin(np.radians(az)), 0.0])
            M = np.eye(4)
            if np.linalg.norm(axis) > 1e-6 and tilt:
                M[:3, :3] = cv2.Rodrigues(axis / np.linalg.norm(axis) * np.radians(tilt))[0]
            M[:3, 3] = center - M[:3, :3] @ center
            Rr = np.eye(4)
            Rr[:3, :3] = cv2.Rodrigues(np.array([0, 0, np.radians(roll)]))[0]
            target_opt = M @ T_b_opt @ Rr
            target_flange = target_opt @ np.linalg.inv(X0)
            try:
                self.move_flange(target_flange)
                time.sleep(1.0)
                msg = self.capture() if k else '시작 자세 (이미 저장)'
            except RuntimeError as exc:
                msg = f'건너뜀: {exc}'
            print(f'[{k + 1}/{len(AUTO_VIEWS)}] 기울기 {tilt}° 방향 {az}° 비틀기 {roll}° -> {msg}', flush=True)
        self.move_posx(start)

    def estimate(self):
        try:
            tf = self.tf.lookup_transform(self.get_parameter('flange_frame').value, self.optical_frame, Time())
            t, q = tf.transform.translation, tf.transform.rotation
            return make_T([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        except Exception:
            from ament_index_python.packages import get_package_share_directory
            cam = yaml.safe_load(open(os.path.join(get_package_share_directory('store_robot'), 'config', 'camera.yaml')))
            return make_T(cam['xyz_m'], cam['quat_xyzw']) @ make_T([0, 0, 0], OPTICAL_IN_CAMERA_LINK)

    def posx_matrix(self):
        ns = self.get_parameter('robot_ns').value
        # get_current_posx가 0을 반환해서 플랜지 좌표 사용
        px = call(self, self.srv_clients, GetCurrentToolFlangePosx, ns + '/aux_control/get_current_tool_flange_posx', ref=0).pos
        if not any(px):
            raise RuntimeError('현재 좌표가 전부 0 (드라이버 응답 이상)')
        return posx_to_T(list(px[:6]))

    def move_posx(self, T):
        ns = self.get_parameter('robot_ns').value
        res = call(self, self.srv_clients, MoveLine, ns + '/motion/move_line', pos=T_to_posx(T),
                   vel=[40.0, 20.0], acc=[40.0, 20.0], sync_type=1)
        if not res.success:
            raise RuntimeError('move_line 실패 (도달 불가 자세)')
        time.sleep(0.15)
        while call(self, self.srv_clients, CheckMotion, ns + '/motion/check_motion').status != 0:
            time.sleep(0.05)

    def move_flange(self, T_target):
        B = self.posx_matrix() @ np.linalg.inv(self.flange_tf())
        self.move_posx(B @ T_target)


def board_center(node):
    p = lambda n: node.get_parameter(n).value
    return p('cols') * p('square_m') / 2, p('rows') * p('square_m') / 2, 0.0


def rot_to_quat(R):
    w = np.sqrt(max(0.0, 1 + np.trace(R))) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def main():
    rclpy.init(args=sys.argv)
    node = HandEye()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)
    try:
        if node.get_parameter('mode').value == 'auto':
            node.run_auto()
            print(node.compute(), flush=True)
        else:
            print('Enter = 지금 자세 저장, u = 마지막 취소, c = 계산·저장, q = 종료', flush=True)
            for line in sys.stdin:
                cmd = line.strip()
                if cmd == 'q':
                    break
                if cmd == 'u' and node.T_bg:
                    node.T_bg.pop()
                    node.T_ct.pop()
                    print(f'취소, 남은 자세 {len(node.T_bg)}개', flush=True)
                elif cmd == 'c':
                    print(node.compute(), flush=True)
                else:
                    print(node.capture(), flush=True)
    finally:
        rclpy.shutdown()
