import numpy as np
import pytest

from store_robot.offset import compute_offset, make_T, marker_in_base, robust_mean, yaw_deg


def test_marker_roundtrip_and_offset():
    # 카메라가 아래를 봄
    T_base_cam = make_T([0.4, 0.0, 0.5], [1.0, 0.0, 0.0, 0.0])          # x축 180° 회전
    marker_base = np.array([0.45, 0.02, 0.10])
    T_cam_base = np.linalg.inv(T_base_cam)
    m_cam = (T_cam_base @ np.r_[marker_base, 1])[:3]
    xyz, R = marker_in_base(T_base_cam, m_cam, [1.0, 0.0, 0.0, 0.0])  # 마커 면이 카메라를 봄
    assert np.allclose(xyz, marker_base)
    assert abs(yaw_deg(R)) < 1e-6
    off = compute_offset(marker_base, 0.0, marker_base + [0.012, -0.005, 0.0], 0.0)
    assert np.allclose(off, [0.012, -0.005, 0.0])


def test_limits_and_median():
    with pytest.raises(ValueError):
        compute_offset([0, 0, 0], 0, [0.04, 0, 0], 0)          # 40 mm > 30 mm
    with pytest.raises(ValueError):
        compute_offset([0, 0, 0], 179, [0, 0, 0], -165)         # -16° (각도 넘김 처리)
    assert compute_offset([0, 0, 0], 179, [0, 0, 0], -175) == (0.0, 0.0, 0.0)  # 6°는 허용
    xyz, yaw = robust_mean([([0, 0, 0], 1), ([0.001, 0, 0], 2), ([0.5, 0, 0], 90)])  # 한 프레임 튐
    assert np.allclose(xyz, [0.001, 0, 0]) and yaw == 2


def test_box_2x2_pick_nearest():
    from store_robot.offset import compute_offset, nearest
    ref = [0.30, -0.30, 0.12]                                # 기준 자리(첫 칸)의 마커
    cases = [[0.43, -0.10, 0.12], [0.30, -0.10, 0.12], [0.43, -0.30, 0.12]]   # 기준 자리는 비었고 나머지 3개
    k = nearest(cases, ref)
    assert k == 2                                            # 가장 가까운 것 (130 mm 옆)
    off = compute_offset(ref, 0.0, cases[k], 0.0, max_m=0.25)
    assert np.allclose(off, [0.13, 0.0, 0.0])
    far = compute_offset(ref, 0.0, [0.43, -0.10, 0.12], 0.0, max_m=0.25)   # 대각선 (130, 200 mm)도 허용
    assert np.allclose(far, [0.13, 0.20, 0.0])
    with pytest.raises(ValueError):
        compute_offset(ref, 0.0, cases[k], 0.0, max_m=0.03)  # 진열대 칸 기준(30 mm)이면 거절
