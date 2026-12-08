"""Top View 원본 RGB 영상의 손 영역을 책상 ROI와 비교한다."""
import os
import time
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from store_robot_interfaces.msg import HandObservation

from store_robot.ros_util import spin


class TableRegion:
    def __init__(self, config):
        self.width, self.height = config['image_size']
        points = np.asarray(config['table_roi'], dtype=np.int32)
        self.mask = np.zeros((self.height, self.width), np.uint8)
        cv2.fillPoly(self.mask, [points], 1)

    def overlaps_hand(self, hands):
        if not hands:
            return False
        mask = np.zeros_like(self.mask)
        for hand in hands:
            points = np.asarray([(p.x, p.y) for p in hand]) * (self.width - 1, self.height - 1)
            if points.shape != (21, 2) or not np.all(np.isfinite(points)):
                raise ValueError('손 랜드마크 좌표 오류')
            hull = cv2.convexHull(np.rint(points).astype(np.int32))
            cv2.fillConvexPoly(mask, hull, 1)
        return bool(np.any(mask & self.mask))


class TableHands(Node):
    def __init__(self):
        super().__init__('table_hands')
        cfg = Path(get_package_share_directory('store_robot')) / 'config/store.yaml'
        with cfg.open(encoding='utf-8') as f:
            self.roi = TableRegion(yaml.safe_load(f)['cameras']['top_view'])
        self.path = self.declare_parameter('model_path', os.getenv(
            'HAND_LANDMARKER_MODEL', '/opt/mediapipe/hand_landmarker.task')).value
        self.bridge = CvBridge()
        self.camera = None
        self.model = None
        self.retry_after = 0.
        self.pub = self.create_publisher(HandObservation, '/vision/table_hand', 1)
        self.create_subscription(Bool, '/safety/hand_enabled', self.on_enabled,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_enabled(self, msg):
        if msg.data and self.camera is None:
            self.retry_after = 0.
            self.camera = self.create_subscription(Image, '/camera/top_view/color/image_raw', self.on_image,
                                                   QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        elif not msg.data and self.camera is not None:
            self.destroy_subscription(self.camera)
            self.camera = None
            if self.model is not None:
                self.model.close()
                self.model = None

    def on_image(self, msg):
        if self.camera is None or time.monotonic() < self.retry_after:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if not 0 <= self.get_clock().now().nanoseconds - stamp <= 500_000_000:
            return
        try:
            if (msg.header.frame_id != 'top_view_color_optical_frame' or
                    msg.width * self.roi.height != msg.height * self.roi.width):
                raise ValueError('Top View 좌표계 또는 영상 비율 확인 필요')
            import mediapipe as mp
            if self.model is None:
                from mediapipe.tasks.python import BaseOptions, vision
                self.model = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
                    base_options=BaseOptions(model_asset_path=self.path), num_hands=4,
                    running_mode=vision.RunningMode.VIDEO))
            rgb = np.ascontiguousarray(self.bridge.imgmsg_to_cv2(msg, 'rgb8'))
            result = self.model.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb),
                                                 time.monotonic_ns() // 1_000_000)
            present = self.roi.overlaps_hand(result.hand_landmarks)
            self.pub.publish(HandObservation(header=msg.header, in_roi=present))
        except Exception as exc:
            # 실패한 프레임은 '손 없음'으로 발행하지 않는다. 안전 노드의 영상 감시가 정지를 유지한다.
            self.get_logger().error(f'Top View 손 감지 실패: {exc}', throttle_duration_sec=2.)
            self.retry_after = time.monotonic() + 1.


def main():
    spin(TableHands)
