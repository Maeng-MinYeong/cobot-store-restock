"""비전 보정값 계산 (기준 대비 마커 위치 차이)"""
import numpy as np


def quat_to_mat(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def make_T(xyz, quat_xyzw):
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(*quat_xyzw)
    T[:3, 3] = xyz
    return T


def marker_in_base(T_base_cam, marker_xyz, marker_quat):
    T = T_base_cam @ make_T(marker_xyz, marker_quat)
    return T[:3, 3], T[:3, :3]


def yaw_deg(R):
    return float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))


def robust_mean(samples):
    xyz = np.median(np.array([s[0] for s in samples]), axis=0)
    yaw = float(np.median([s[1] for s in samples]))
    return xyz, yaw


def compute_offset(ref_xyz, ref_yaw, now_xyz, now_yaw, max_m=0.03, max_yaw=10.0):
    d = np.asarray(now_xyz, float) - np.asarray(ref_xyz, float)
    dyaw = (now_yaw - ref_yaw + 180.0) % 360.0 - 180.0
    if np.max(np.abs(d)) > max_m:
        raise ValueError(f'위치 차이 {np.round(d * 1000, 1)} mm가 ±{max_m * 1000:.0f} mm 초과')
    if abs(dyaw) > max_yaw:
        raise ValueError(f'회전 차이 {dyaw:.1f}°가 ±{max_yaw:.0f}° 초과')
    return tuple(float(v) for v in d)


def nearest(points, ref_xyz):
    """기준 위치에 가장 가까운 점의 번호 (박스 안 여러 케이스 중 고르기)"""
    d = np.linalg.norm(np.asarray(points, float) - np.asarray(ref_xyz, float), axis=1)
    return int(np.argmin(d))
