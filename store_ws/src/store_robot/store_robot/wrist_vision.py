"""손목 카메라 ArUco 인식"""
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from store_robot_interfaces.msg import HomeLayout, Marker, MarkerArray
from store_robot_interfaces.srv import Look

from store_robot.home_roi import HomeRois, HomeWindow, contains, draw_boxes, draw_drop, in_boxes
from store_robot.logic import BOXES, CASES_PER_PRODUCT, SLOT_MARKER_BASE, SLOTS, product_of
from store_robot.ros_util import CB, spin

VALID_IDS = set(range(len(SLOTS) * CASES_PER_PRODUCT)) | {SLOT_MARKER_BASE + i for i in range(len(SLOTS))}


def current_pose_frame(joint_stamp, frame_stamp, now):
    return (joint_stamp is not None and abs(frame_stamp - joint_stamp) <= 350_000_000
            and 0 <= now - frame_stamp <= 500_000_000)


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
        cfg = Path(get_package_share_directory('store_robot')) / 'config'
        self.rois = HomeRois.load(self.declare_parameter('rois_file', str(cfg / 'home_rois.yaml')).value)
        poses_file = self.declare_parameter('poses_file', str(cfg / 'poses.yaml')).value
        with open(poses_file, encoding='utf-8') as f:
            poses = yaml.safe_load(f)
        self.home_j = np.radians(poses['home_j'])
        self.drop_j = np.radians(poses['places']['DROP']['look_j'])
        self.supply_j = {place: np.radians(poses['places'][place]['look_j']) for place in SLOTS}
        self.supply_place = None
        self.supply_stamp = None
        self.supply_ids = None
        self.supply_samples = 0
        self.sample_stamp = 0
        self.supply_pub = {p: self.create_publisher(MarkerArray, f'/inventory/observed/{p}', 5) for p in SLOTS}
        self.window = HomeWindow()
        self.home_stamp = None
        self.drop_stamp = None
        self.home_pub = self.create_publisher(HomeLayout, '/vision/home_layout', 2)
        joint_topic = self.declare_parameter('joint_topic', '/dsr01/joint_states').value
        self.create_subscription(JointState, joint_topic, self.on_joints, qos_profile_sensor_data)
        self.K = self.D = None
        self.latest = None
        self.latest_drop = None
        self.lock = threading.Lock()
        self.pub = self.create_publisher(MarkerArray, '/vision/markers', 10)
        self.drop_pub = self.create_publisher(MarkerArray, '/vision/drop_markers', 2)
        self.pub_dbg = self.create_publisher(Image, '/vision/debug_image', 2)
        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value, self.on_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, 2)
        self.create_service(Look, '/vision/look', self.on_look, callback_group=CB)
        self.create_service(Look, '/vision/look_drop', self.on_look_drop, callback_group=CB)

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        names = [f'joint_{i}' for i in range(1, 7)]
        angles = [positions.get(name, float('nan')) for name in names]
        place = next((p for p, j in self.supply_j.items() if np.all(np.abs(angles - j) < np.radians(.5))), None)
        if place != self.supply_place:
            self.supply_samples = 0
            self.sample_stamp = 0
        self.supply_place = place
        self.supply_stamp = Time.from_msg(msg.header.stamp).nanoseconds if place else None
        if np.all(np.abs(angles - self.home_j) < np.radians(.5)):
            self.home_stamp = Time.from_msg(msg.header.stamp).nanoseconds
        else:
            self.home_stamp = None
            self.window.samples.clear()
        if np.all(np.abs(angles - self.drop_j) < np.radians(.5)):
            self.drop_stamp = Time.from_msg(msg.header.stamp).nanoseconds
        else:
            self.drop_stamp = None
            with self.lock:
                self.latest_drop = None

    def home_overlay(self, image, header, centers):
        stamp = Time.from_msg(header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        if not current_pose_frame(self.home_stamp, stamp, now):
            self.window.samples.clear()
            return
        try:
            rects = self.rois.pixels(image.shape[1], image.shape[0])
        except ValueError as exc:
            self.window.samples.clear()
            self.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return
        seen = in_boxes(rects, centers)
        layout = self.window.add(stamp, seen)
        draw_boxes(image, rects, seen, layout, centers)
        if len(self.window.samples) == 3:
            first = Time(nanoseconds=self.window.samples[0][0]).to_msg()
            self.home_pub.publish(HomeLayout(header=header, first_stamp=first,
                                             marker_ids=[layout[box] for box in BOXES]))

    def drop_overlay(self, image, header, products):
        stamp = Time.from_msg(header.stamp).nanoseconds
        if not current_pose_frame(self.drop_stamp, stamp, self.get_clock().now().nanoseconds):
            return None
        try:
            rect = self.rois.drop_pixels(image.shape[1], image.shape[0])
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.)
            return None
        inside = [marker for marker, center in products if contains(rect, center)]
        ids = [marker.id for marker in inside]
        draw_drop(image, rect, ids)
        if len(set(ids)) != len(ids):
            return None
        return MarkerArray(header=header, markers=inside)

    def observe_supply(self, frame):
        place = self.supply_place
        stamp = Time.from_msg(frame.header.stamp).nanoseconds
        if not place or not current_pose_frame(self.supply_stamp, stamp, self.get_clock().now().nanoseconds):
            self.supply_samples = 0
            return
        if stamp <= self.sample_stamp:
            return
        if stamp - self.sample_stamp > 500_000_000:
            self.supply_samples = 0
        if stamp - self.sample_stamp < 90_000_000:
            return
        self.sample_stamp = stamp
        markers = [m for m in frame.markers if product_of(m.id) == SLOTS.index(place)]
        ids = sorted(m.id for m in markers)
        if len(ids) != len(set(ids)):
            self.supply_samples = 0
            return
        self.supply_samples = self.supply_samples + 1 if ids == self.supply_ids else 1
        self.supply_ids = ids
        if self.supply_samples >= 3:
            self.supply_pub[place].publish(MarkerArray(header=frame.header, markers=markers))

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
        products = []
        if ids is not None:
            keep = [k for k, i in enumerate(ids.flatten()) if int(i) in VALID_IDS]
            corners, ids = [corners[k] for k in keep], ids[keep]
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
            for c, i in zip(corners, ids.flatten()):
                m = Marker(id=int(i), size_m=float(s))
                if product_of(m.id) >= 0:
                    products.append((m, c.reshape(4, 2).mean(axis=0)))
                if self.K is not None:
                    ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2), self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    if ok:
                        cv2.drawFrameAxes(img, self.K, self.D, rvec, tvec, s / 2)
                        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in tvec.flatten())
                        q = rvec_to_quat(rvec)
                        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
                out.markers.append(m)
        drop = self.drop_overlay(img, msg.header, products)
        with self.lock:
            received = time.monotonic()
            self.latest = (received, out)
            self.latest_drop = (received, drop) if drop is not None else None
        self.pub.publish(out)
        if self.K is not None:
            self.observe_supply(out)
        if drop is not None:
            self.drop_pub.publish(drop)
        self.home_overlay(img, msg.header, [(m.id, center) for m, center in products])
        self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8', header=msg.header))

    def on_look(self, req, res):
        return self.read_look(req, res, drop=False)

    def on_look_drop(self, req, res):
        return self.read_look(req, res, drop=True)

    def read_look(self, req, res, drop):
        max_age = req.max_age_s or 0.5
        for _ in range(max(1, req.retries)):
            with self.lock:
                latest = self.latest_drop if drop else self.latest
            if latest and time.monotonic() - latest[0] <= max_age:
                res.success, res.markers = True, latest[1]
                return res
            time.sleep(0.2)
        res.success = False
        return res


def main():
    spin(WristVision)
