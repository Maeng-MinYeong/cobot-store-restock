"""정지한 손목 카메라의 상품 마커와 정렬 깊이로 손잡이 집기 자세를 계산한다."""
import threading
import time

import message_filters
import numpy as np
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from store_robot_interfaces.msg import MarkerArray
from tf2_ros import Buffer, TransformListener

from store_robot.offset import make_T

TIP_M = 0.138
BITE_M = 0.025
CLEAR_M = 0.050
OBSERVE_Z_M = 0.440


def project(K, point):
    uvw = K @ point
    return uvw[:2] / uvw[2]


def handle_flange(marker, reference, inward, bite):
    """공구 Z는 진입 방향, X는 사각 손잡이의 두 변 중 기준 손목과 가까운 방향."""
    axes = marker[:3, :2].T.copy()
    axes -= np.outer(axes @ inward, inward)
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    x = max(np.vstack((axes, -axes)), key=lambda axis: axis @ reference[:3, 0])
    target = np.eye(4)
    target[:3, :3] = np.column_stack((x, np.cross(inward, x), inward))
    target[:3, 3] = marker[:3, 3] + inward * (bite - TIP_M)
    return target


def vertical_flange(marker, flange, tip_z):
    return handle_flange(marker, flange, np.array([0., 0., -1.]), marker[2, 3] - tip_z)


class RestockCamera:
    def __init__(self, node):
        self.node = node
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.bridge = CvBridge()
        self.condition = threading.Condition()
        self.latest = None
        self.latest_drop = None
        self.info = None
        self.markers = message_filters.Subscriber(node, MarkerArray, '/vision/markers', qos_profile=qos_profile_sensor_data)
        self.depth = message_filters.Subscriber(node, Image, '/camera/camera/aligned_depth_to_color/image_raw',
                                               qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.markers, self.depth], 8, .055)
        self.sync.registerCallback(self.on_frame)
        self.drop_markers = message_filters.Subscriber(node, MarkerArray, '/vision/drop_markers',
                                                      qos_profile=qos_profile_sensor_data)
        self.drop_sync = message_filters.ApproximateTimeSynchronizer([self.drop_markers, self.depth], 8, .055)
        self.drop_sync.registerCallback(self.on_drop_frame)
        node.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.on_info, qos_profile_sensor_data)

    def on_info(self, info):
        self.info = info

    def on_frame(self, markers, depth):
        with self.condition:
            self.latest = markers, depth
            self.condition.notify_all()

    def on_drop_frame(self, markers, depth):
        with self.condition:
            self.latest_drop = markers, depth
            self.condition.notify_all()

    def frames(self, flange, count=3, drop=False):
        """정지 후 촬영한 서로 다른 RGB-D 프레임만 사용한다."""
        after = self.node.get_clock().now().nanoseconds
        deadline = time.monotonic() + 3.
        for _ in range(count):
            with self.condition:
                def fresh():
                    pair = self.latest_drop if drop else self.latest
                    if not pair or not self.info:
                        return False
                    return min(Time.from_msg(m.header.stamp).nanoseconds for m in pair) > after
                if not self.condition.wait_for(fresh, max(0., deadline - time.monotonic())):
                    raise RuntimeError('새 마커·깊이 영상을 동시에 받지 못함')
                markers, depth = self.latest_drop if drop else self.latest
                after = max(Time.from_msg(m.header.stamp).nanoseconds for m in (markers, depth))
                info = self.info
            if (not markers.header.frame_id or markers.header.frame_id != info.header.frame_id
                    or depth.header.frame_id != info.header.frame_id or depth.encoding not in ('16UC1', 'mono16')
                    or (depth.width, depth.height) != (info.width, info.height) or info.k[0] <= 0 or info.k[4] <= 0):
                raise RuntimeError('컬러·깊이 영상 좌표계/해상도/보정 정보가 일치하지 않음')
            tf = self.tf.lookup_transform('link_6', info.header.frame_id, Time()).transform
            t, q = tf.translation, tf.rotation
            camera = flange @ make_T([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
            yield camera, np.array(info.k).reshape(3, 3), self.bridge.imgmsg_to_cv2(depth), markers.markers

    def still_at_source(self, flange, mid, original_xyz, outward, drop=False, require_source_in_view=False):
        """후퇴한 위치에서 같은 손잡이가 원래 위치 4 cm 이내에 세 프레임 연속 보이는가."""
        consecutive = 0
        views = 0
        for camera, K, depth, markers in self.frames(flange, count=5, drop=drop):
            if require_source_in_view:
                original = camera[:3, :3].T @ (original_xyz - camera[:3, 3])
                if original[2] <= 0:
                    consecutive = 0
                    continue
                u, v = project(K, original)
                if not (3 <= u < depth.shape[1] - 3 and 3 <= v < depth.shape[0] - 3):
                    consecutive = 0
                    continue
                views += 1
            target = [m for m in markers if m.id == mid]
            if len(target) > 1 or (drop and len(markers) > 1):
                raise RuntimeError('집기 확인 영상에서 대상 마커를 구분할 수 없음')
            surface = measured_surface(camera, K, depth, target[0], .090, outward) if target else None
            if surface is not None and np.linalg.norm(surface[:3, 3] - original_xyz) <= .040:
                consecutive += 1
                if consecutive == 3:
                    return True
            else:
                consecutive = 0
        if require_source_in_view and views < 3:
            raise RuntimeError(f'직선 후퇴 후 {mid}번 출발 위치가 카메라 시야에서 확인되지 않음')
        return False

    def handle(self, flange, ids, *, close_view, outward=(0., 0., 1.), drop=False, unique=False):
        """서로 다른 세 프레임 이상에서 깊이가 확인된 같은 마커 한 개를 선택한다."""
        samples = {mid: [] for mid in sorted(ids)}
        tolerance = .040 if close_view else .090
        for camera, K, depth, markers in self.frames(flange, count=5, drop=drop):
            if drop and len(markers) > 1:
                raise RuntimeError('DROP ROI 안의 상품 마커가 여러 개임')
            seen = set()
            for marker in markers:
                if marker.id in samples:
                    if marker.id in seen:
                        raise RuntimeError(f'같은 프레임에 마커 {marker.id}번이 두 개 보임')
                    seen.add(marker.id)
                    surface = measured_surface(camera, K, depth, marker, tolerance, outward)
                    if surface is not None:
                        samples[marker.id].append(surface)
        matches = []
        for mid, poses in samples.items():
            if len(poses) < 3:
                continue
            points = np.array([pose[:3, 3] for pose in poses])
            if np.max(np.ptp(points, axis=0)) <= .015:
                target = poses[len(poses) // 2].copy()
                target[:3, 3] = np.median(points, axis=0)
                matches.append((mid, target))
        if not matches:
            raise RuntimeError(f'상품 마커 {sorted(ids)} 또는 손잡이 깊이 확인 실패')
        if unique and len(matches) != 1:
            raise RuntimeError('집을 상품이 여러 개 보임 · marker_id 지정 필요')
        return matches[0]


def measured_surface(camera, K, depth, marker, tolerance, outward=(0., 0., 1.)):
    p, q = marker.pose.position, marker.pose.orientation
    xyz, quat = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
    if not np.all(np.isfinite(xyz + quat)) or p.z <= 0 or np.linalg.norm(quat) < .9:
        return None
    optical = make_T(xyz, quat)
    u, v = np.rint(project(K, optical[:3, 3])).astype(int)
    if not (3 <= u < depth.shape[1] - 3 and 3 <= v < depth.shape[0] - 3):
        return None
    patch = depth[v-3:v+4, u-3:u+4]
    valid = patch[patch > 0]
    if len(valid) * 2 < patch.size:
        return None
    marker_pose = camera @ optical
    optical[:3, 3] *= np.median(valid) * .001 / p.z
    surface = camera @ optical
    if surface[:3, 2] @ outward < .80 or abs((surface[:3, 3] - marker_pose[:3, 3]) @ outward) > tolerance:
        return None
    return surface
