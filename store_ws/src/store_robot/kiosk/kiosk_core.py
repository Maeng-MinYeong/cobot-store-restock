"""키오스크 공통 부분: 서버 연결, 사람 감지, 마커 스캔"""
import select
import socket
import threading
import time

import cv2

from kiosk_logic import CASES_PER_PRODUCT, PresenceFilter, ScanGate

PORT = 21000
CASE_IDS = range(4 * CASES_PER_PRODUCT)     # 케이스 마커 0~11
SCAN_BOX = (0.3, 0.25, 0.7, 0.75)       # 스캔 영역 (화면 비율)


class Link:
    """서버 연결. 서버(로봇 쪽)로는 결제만 보낸다. 고객 인식 결과는 보내지 않는다."""

    def __init__(self, host):
        self.host = host
        self.sock = None
        self.reader = None
        self.lock = threading.Lock()
        self.connected = False
        threading.Thread(target=self.keep_connected, daemon=True).start()

    def connect(self):
        try:
            s = socket.create_connection((self.host, PORT), timeout=3)
            s.settimeout(5)
            self.sock, self.reader, self.connected = s, s.makefile('r', encoding='utf-8'), True
        except OSError:
            self.sock, self.connected = None, False

    def drop(self):
        if self.sock is not None:
            self.sock.close()
        self.sock, self.connected = None, False

    def send(self, line, reply=False):
        """끊긴 연결이면 한 번 다시 접속해 보낸다 (결제는 같은 주문번호라 서버가 두 번 반영하지 않음)"""
        with self.lock:
            for _ in range(2):
                if self.sock is None:
                    self.connect()
                if self.sock is None:
                    raise ConnectionError('사장용 PC에 연결되지 않음')
                try:
                    self.sock.sendall((line + '\n').encode())
                    if not reply:
                        return None
                    answer = self.reader.readline().strip()
                    if answer:
                        return answer
                except OSError:
                    pass
                self.drop()
            raise ConnectionError('연결 끊김')

    def keep_connected(self):
        """연결 상태만 확인한다 (데이터는 보내지 않음). 서버는 결제 응답 말고는 보내지 않으므로,
        읽을 것이 생겼다면 서버가 연결을 닫은 것이다."""
        while True:
            with self.lock:
                if self.sock is not None and select.select([self.sock], [], [], 0)[0]:
                    self.drop()
                if self.sock is None:
                    self.connect()
            time.sleep(2.0)

    def pay(self, order, cart):
        return {pid: self.send(f'SALE,{order}-{pid},{pid},{qty}', reply=True) for pid, qty in sorted(cart.items())}


class Presence:
    def __init__(self, model):
        from mediapipe import Image, ImageFormat
        from mediapipe.tasks.python import BaseOptions, vision
        self.Image, self.fmt = Image, ImageFormat.SRGB
        self.lm = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=model), running_mode=vision.RunningMode.VIDEO,
            num_poses=2, min_pose_detection_confidence=0.5))
        self.t_ms = 0

    def detect(self, bgr):
        self.t_ms += 33
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return self.lm.detect_for_video(self.Image(image_format=self.fmt, data=rgb), self.t_ms).pose_landmarks


class Scanner:

    def __init__(self, pose_model):
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                                cv2.aruco.DetectorParameters())
        self.presence = Presence(pose_model)
        self.gate, self.pfilter = ScanGate(0.5, 1.0), PresenceFilter(1.5)
        self.frame_no, self.poses = 0, []
        self.detect_people = False          # 화면의 "고객 인식" 버튼으로 켜고 끔

    def process(self, frame, now):
        h, w = frame.shape[:2]
        x0, y0, x1, y1 = (int(v * s) for v, s in zip(SCAN_BOX, (w, h, w, h)))
        corners, ids, _ = self.detector.detectMarkers(frame)
        seen = set()
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                cx, cy = c.reshape(4, 2).mean(axis=0)
                if int(i) in CASE_IDS and x0 <= cx <= x1 and y0 <= cy <= y1:
                    seen.add(int(i))
                    cv2.polylines(frame, [c.astype(int)], True, (0, 220, 0), 3)
        added = self.gate.update(now, seen)
        if not self.detect_people:
            self.poses = []
        elif self.frame_no % 3 == 0:
            self.poses = self.presence.detect(frame)
        self.frame_no += 1
        person = self.pfilter.update(now, bool(self.poses)) if self.detect_people else False
        for pose in self.poses:             # 인식한 사람의 관절을 화면에 표시
            for lm in pose:
                cv2.circle(frame, (int(lm.x * w), int(lm.y * h)), 4, (0, 165, 255), -1)
        color = (0, 220, 0) if seen else (255, 255, 255)
        cv2.rectangle(frame, (x0, y0), (x1, y1), color, 3)
        return frame, added, person
