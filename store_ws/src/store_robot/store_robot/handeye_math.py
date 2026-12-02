"""손-눈 보정 계산 (eye-in-hand)"""
import cv2
import numpy as np

METHODS = {'PARK': cv2.CALIB_HAND_EYE_PARK, 'TSAI': cv2.CALIB_HAND_EYE_TSAI,
           'HORAUD': cv2.CALIB_HAND_EYE_HORAUD, 'DANIILIDIS': cv2.CALIB_HAND_EYE_DANIILIDIS}


def solve(T_bg, T_ct, method='PARK'):
    R, t = cv2.calibrateHandEye([T[:3, :3] for T in T_bg], [T[:3, 3] for T in T_bg],
                                [T[:3, :3] for T in T_ct], [T[:3, 3] for T in T_ct], method=METHODS[method])
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = R, t.flatten()
    return X


def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def residuals(T_bg, T_ct, X):
    """보드 위치 일관성 (mm, deg)"""
    boards = [a @ X @ b for a, b in zip(T_bg, T_ct)]
    mean_t = np.mean([B[:3, 3] for B in boards], axis=0)
    ref = boards[0][:3, :3]
    dt = max(np.linalg.norm(B[:3, 3] - mean_t) for B in boards) * 1000
    dr = max(rot_deg(ref.T @ B[:3, :3]) for B in boards)
    return dt, dr


def compare(X, Y):
    return float(np.linalg.norm(X[:3, 3] - Y[:3, 3]) * 1000), rot_deg(X[:3, :3].T @ Y[:3, :3])


def _rz(a):
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


def _ry(a):
    return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])


def posx_to_T(px):
    T = np.eye(4)
    a, b, c = np.radians(px[3:6])
    T[:3, :3] = _rz(a) @ _ry(b) @ _rz(c)
    T[:3, 3] = np.array(px[:3]) / 1000
    return T


def approach_from_grip(grip_x, mm):
    """grip 자세에서 공구축(z) 반대로 mm 물러난 접근 자세 (진열대는 뒤로, 박스는 위로)"""
    T = posx_to_T(grip_x)
    T[:3, 3] -= T[:3, 2] * mm / 1000
    return T_to_posx(T)


def approach_of(place, default_mm):
    """티칭한 approach_x 가 있으면 그것, 없으면 grip_x 에서 계산"""
    if 'approach_x' in place:
        return place['approach_x']
    return approach_from_grip(place['grip_x'], place.get('approach_mm', default_mm))


def T_to_posx(T):
    R = T[:3, :3]
    b = np.arctan2(np.hypot(R[0, 2], R[1, 2]), R[2, 2])
    if abs(np.sin(b)) < 1e-9:                     # B=0 또는 180°
        a = 0.0
        c = np.arctan2(R[1, 0], R[0, 0]) if R[2, 2] > 0 else np.arctan2(R[0, 1], R[1, 1])
    else:
        a, c = np.arctan2(R[1, 2], R[0, 2]), np.arctan2(R[2, 1], -R[2, 0])
    return [float(v) for v in (*(T[:3, 3] * 1000), *np.degrees([a, b, c]))]
