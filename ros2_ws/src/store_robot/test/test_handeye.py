import cv2
import numpy as np

from store_robot.handeye_math import METHODS, T_to_posx, compare, posx_to_T, residuals, solve


def T(rvec, t):
    M = np.eye(4)
    M[:3, :3] = cv2.Rodrigues(np.array(rvec, float))[0]
    M[:3, 3] = t
    return M


def test_recovers_true_extrinsic():
    rng = np.random.default_rng(0)
    X_true = T([0.03, -0.02, 1.6], [0.017, 0.039, 0.11])          # 카메라 (플랜지 기준)
    board = T([np.pi, 0, 0.2], [0.45, 0.0, 0.0])                 # 테이블 위 보드 (base 기준)
    T_bg, T_ct = [], []
    for _ in range(15):
        g = T([np.pi + rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-0.4, 0.4)],
              [0.45 + rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), 0.40 + rng.uniform(-0.05, 0.05)])
        ct = np.linalg.inv(g @ X_true) @ board
        ct[:3, 3] += rng.normal(0, 0.0005, 3)                    # 보드 검출 잡음 0.5 mm
        T_bg.append(g)
        T_ct.append(ct)
    for m in METHODS:
        X = solve(T_bg, T_ct, m)
        dt, dr = compare(X, X_true)
        assert dt < 3.0 and dr < 0.5, (m, dt, dr)
    dt, dr = residuals(T_bg, T_ct, solve(T_bg, T_ct))
    assert dt < 3.0 and dr < 0.5


def test_posx_zyz_roundtrip():
    rng = np.random.default_rng(1)
    cases = [[100, -50, 300, *rng.uniform([-180, 0, -180], [180, 180, 180])] for _ in range(500)]
    cases += [[0, 0, 0, a, b, c] for a in (0, 30, -120) for b in (0, 180) for c in (0, 50, -170)]  # 공구 똑바로 위·아래
    for px in cases:
        T = posx_to_T(px)
        assert np.abs(T - posx_to_T(T_to_posx(T))).max() < 1e-9, px


def test_grip_path_rotate_in_front():
    from store_robot.handeye_math import grip_path, posx_to_T
    app, grip = [550, 0, 300, 0, 90, 0], [650, 0, 300, 0, 90, 90]
    pre_a, pre_g, back = grip_path(app, grip, 50)
    assert np.allclose(pre_a[:3], [600, 0, 300]) and np.allclose(pre_g[:3], [600, 0, 300])
    assert np.allclose(posx_to_T(pre_a)[:3, :3], posx_to_T(app)[:3, :3])      # 돌리기 전
    assert np.allclose(posx_to_T(pre_g)[:3, :3], posx_to_T(grip)[:3, :3])     # 돌린 뒤
    assert np.allclose(back[:3], app[:3]) and np.allclose(posx_to_T(back)[:3, :3], posx_to_T(grip)[:3, :3])
