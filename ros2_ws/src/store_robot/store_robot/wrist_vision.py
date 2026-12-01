"""손목 카메라 ArUco 인식"""
import threading
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from store_robot_interfaces.msg import Marker, MarkerArray
from store_robot_interfaces.srv import Look

from store_robot.logic import CASES_PER_PRODUCT, SLOT_MARKER_BASE, SLOTS
from store_robot.ros_util import CB, spin

VALID_IDS = set(range(len(SLOTS) * CASES_PER_PRODUCT)) | {SLOT_MARKER_BASE + i for i in range(len(SLOTS))}


def rvec_to_quat(rvec):
    r, _ = cv2.Rodrigues(rvec)
    w = np.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    return x, y, z, w


class WristVision(Node):
    def __init__(self):
        super().__init__('wrist_vision')
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('marker_size_m', 0.030)
        self.bridge = CvBridge()
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                                cv2.aruco.DetectorParameters())
        self.K = self.D = None
        self.latest = None
        self.lock = threading.Lock()
        self.pub = self.create_publisher(MarkerArray, '/vision/markers', 10)
        self.pub_dbg = self.create_publisher(Image, '/vision/debug_image', 2)
        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value, self.on_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, 2, callback_group=CB)
        self.create_service(Look, '/vision/look', self.on_look, callback_group=CB)

    def on_info(self, msg):
        if msg.k[0] == 0:
            return
        self.K = np.array(msg.k, float).reshape(3, 3)
        self.D = np.array(msg.d, float)

    def on_image(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        corners, ids, _ = self.detector.detectMarkers(img)
        out = MarkerArray(header=msg.header)
        s = self.get_parameter('marker_size_m').value
        obj = np.array([[-s / 2, s / 2, 0], [s / 2, s / 2, 0], [s / 2, -s / 2, 0], [-s / 2, -s / 2, 0]], np.float32)
        if ids is not None:
            keep = [k for k, i in enumerate(ids.flatten()) if int(i) in VALID_IDS]
            corners, ids = [corners[k] for k in keep], ids[keep]
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
            for c, i in zip(corners, ids.flatten()):
                m = Marker(id=int(i), size_m=float(s))
                if self.K is not None:
                    ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2), self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    if ok:
                        cv2.drawFrameAxes(img, self.K, self.D, rvec, tvec, s / 2)
                        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in tvec.flatten())
                        q = rvec_to_quat(rvec)
                        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
                out.markers.append(m)
        with self.lock:
            self.latest = (time.monotonic(), out)
        self.pub.publish(out)
        self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8', header=msg.header))

    def on_look(self, req, res):
        max_age = req.max_age_s or 0.5
        for _ in range(max(1, req.retries)):
            with self.lock:
                latest = self.latest
            if latest and time.monotonic() - latest[0] <= max_age:
                res.success, res.markers = True, latest[1]
                return res
            time.sleep(0.2)
        res.success = False
        return res


def main():
    spin(WristVision)
