"""RealSense 브래킷을 SCHUNK EGP 그리퍼에 다는 어댑터 STL 생성

  python3 camera_mount.py
"""
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
BRACKET_STL = HERE / 'realsense_braket.stl'

# SCHUNK 카탈로그 치수 (EGP 64 일부는 추정)
GRIPPERS = {
    'egp40': dict(x=40, y=26, body_h=81.1, plug_z=28, side_m4_z=73.1, side_m4_pitch=32),
    'egp64': dict(x=64, y=35, body_h=105, plug_z=36, side_m4_z=None, side_m4_pitch=None),
}

# 브래킷 실측 (원본 STL 좌표): 바닥판 두께 5, 바닥 M5 구멍 x=-14.8/25.2, y=-1.6,
# 카메라 M3 구멍 중심 x=5.1, 바닥판 y 범위 -29.6..10.4, 카메라 앞면 y=-37.
BR_HOLE_X = (-14.79, 25.21)
BR_HOLE_Y = -1.6
BR_CENTER_X = 5.2
BR_Y_MIN, BR_Y_MAX = -29.6, 10.4
CAM = dict(w=90, d=25, h=25)          # D435 몸체

PLATE_T = 8.0          # 앞판(카메라판) 두께
M4_CLEAR, M4_HEAD, M4_HEAD_DEPTH = 4.5, 7.6, 4.2
# 나사 M3x10, M3x16, 너트 두께 2.4
M3_CLEAR, M3_NUT_AF, M3_NUT_DEPTH, M3_NUT_H = 3.4, 5.5, 3.0, 2.4   # 너트 맞변 + 공차
BR_HEAD_FLOOR = 2.75   # 원본 브래킷 바닥판에서 나사 머리가 앉는 면 높이 (Ø10 자리 바닥)
MARGIN = 3.0
CLAMP_SCREW = 16
EAR_T, EAR_W, WALL, CLEAR, GAP, BACK_T = 6.0, 8.0, 4.0, 0.4, 1.0, 5.0


def box(x0, x1, y0, y1, z0, z1):
    b = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    b.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return b


def hole_y(x, z, y0, y1, d, sides=48):
    c = trimesh.creation.cylinder(radius=d / 2, height=y1 - y0, sections=sides)
    c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    c.apply_translation([x, (y0 + y1) / 2, z])
    return c


def hex_y(x, z, y0, y1, af):
    return hole_y(x, z, y0, y1, af / np.cos(np.pi / 6), sides=6)


def bracket_pose(face_y, z0):
    t = np.eye(4)
    t[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]   # x->X, y->-Z, z->Y
    t[:3, 3] = [-BR_CENTER_X, face_y, z0]
    return t


def plate_z_range(z0):
    return z0 - BR_Y_MAX - MARGIN, z0 - BR_Y_MIN + MARGIN


def front_plate(g, z0, width, extra_holes, z_bottom=None):
    y_in, y_out = g['y'] / 2, g['y'] / 2 + PLATE_T
    za, zb = plate_z_range(z0)
    zb = max(zb, z_bottom or zb)
    plate = box(-width / 2, width / 2, y_in, y_out, za, zb)
    cut = []
    for bx in BR_HOLE_X:                      # 브래킷 M3x10: 관통 + 안쪽 면 너트 홈
        x = bx - BR_CENTER_X
        z = z0 - BR_HOLE_Y
        cut += [hole_y(x, z, y_in - 1, y_out + 1, M3_CLEAR), hex_y(x, z, y_in - 1, y_in + M3_NUT_DEPTH, M3_NUT_AF)]
    cut += extra_holes(y_in, y_out)
    return plate.difference(trimesh.util.concatenate(cut), engine='manifold')


def plate_a(g, z0):
    width = 2 * (max(abs(x - BR_CENTER_X) for x in BR_HOLE_X) + 8)

    def holes(y_in, y_out):
        out = []
        for s in (-1, 1):
            x, z = s * g['side_m4_pitch'] / 2, g['side_m4_z']
            out += [hole_y(x, z, y_in - 1, y_out + 1, M4_CLEAR),
                    hole_y(x, z, y_out - M4_HEAD_DEPTH, y_out + 1, M4_HEAD),
                    hole_y(x, z, y_in - 1, y_in + 2.7, 6.3)]   # 센터링 슬리브 Ø6
        return out
    z_bottom = g['side_m4_z'] + 5
    assert z_bottom < g['body_h']
    return front_plate(g, z0, width, holes, z_bottom)


def clamp_rows(z0):
    za, zb = plate_z_range(z0)
    return (za + 6, zb - 6)


def clamp_half(g, z0, front):
    za, zb = plate_z_range(z0)
    xw0 = g['x'] / 2 + CLEAR                 # 옆벽 안쪽 (몸체 옆면과 틈)
    plate_half = max(abs(x - BR_CENTER_X) for x in BR_HOLE_X) + 8   # 브래킷 나사 둘레에 필요한 앞판 반폭
    xw1 = max(xw0 + WALL, plate_half)
    bolt_x = xw1 + EAR_W / 2
    sgn = 1 if front else -1
    y_face = g['y'] / 2
    t = PLATE_T if front else BACK_T
    y_gap = GAP / 2
    parts = []
    width = 2 * xw1
    lo, hi = sorted((sgn * y_face, sgn * (y_face + t)))
    parts.append(box(-width / 2, width / 2, lo, hi, za, zb))
    for sx in (-1, 1):
        a, b = sorted((sx * xw0, sx * xw1))
        lo, hi = sorted((sgn * y_gap, sgn * (y_face + t)))
        parts.append(box(a, b, lo, hi, za, zb))                       # 옆벽
        a, b = sorted((sx * xw1, sx * (xw1 + EAR_W)))
        lo, hi = sorted((sgn * y_gap, sgn * (y_gap + EAR_T)))
        parts.append(box(a, b, lo, hi, za, zb))                       # 귀
    body = trimesh.boolean.union(parts, engine='manifold')
    cut = []
    for sx in (-1, 1):
        for z in clamp_rows(z0):
            lo, hi = sorted((sgn * (y_gap - 1), sgn * (y_gap + EAR_T + 1)))
            cut.append(hole_y(sx * bolt_x, z, lo, hi, M3_CLEAR))
            if front:   # 너트 홈: 앞쪽 귀의 바깥(+Y) 면에서
                cut.append(hex_y(sx * bolt_x, z, y_gap + EAR_T - M3_NUT_DEPTH, y_gap + EAR_T + 1, M3_NUT_AF))
    if front:
        for bx in BR_HOLE_X:                  # 브래킷 M3x10: 관통 + 안쪽 면 너트 홈
            x, z = bx - BR_CENTER_X, z0 - BR_HOLE_Y
            cut += [hole_y(x, z, y_face - 1, y_face + PLATE_T + 1, M3_CLEAR),
                    hex_y(x, z, y_face - 1, y_face + M3_NUT_DEPTH, M3_NUT_AF)]
    return body.difference(trimesh.util.concatenate(cut), engine='manifold')


def bracket_m3(bracket):
    fill = []
    for bx in BR_HOLE_X:
        c = trimesh.creation.cylinder(radius=3.2, height=BR_HEAD_FLOOR, sections=48)
        c.apply_translation([bx, BR_HOLE_Y, BR_HEAD_FLOOR / 2])
        fill.append(c)
    m = trimesh.boolean.union([bracket] + fill, engine='manifold')
    drill = []
    for bx in BR_HOLE_X:
        c = trimesh.creation.cylinder(radius=M3_CLEAR / 2, height=20, sections=48)
        c.apply_translation([bx, BR_HOLE_Y, 5])
        drill.append(c)
    return m.difference(trimesh.util.concatenate(drill), engine='manifold')


def check_screw_fit():
    tip = 10 - BR_HEAD_FLOOR
    nut_from = PLATE_T - M3_NUT_DEPTH
    assert tip - nut_from >= 2.0 and tip <= PLATE_T, (tip, nut_from)
    need = EAR_T + GAP + (EAR_T - M3_NUT_DEPTH) + M3_NUT_H
    assert CLAMP_SCREW >= need, need
    return tip - nut_from, need


def scene(g, parts, z0, bracket):
    body = box(-g['x'] / 2, g['x'] / 2, -g['y'] / 2, g['y'] / 2, 0, g['body_h'])
    fingers = box(-g['x'] / 2 + 3, g['x'] / 2 - 3, -g['y'] / 2 + 2, g['y'] / 2 - 2, g['body_h'], g['body_h'] + 30)
    br = bracket.copy()
    br.apply_transform(bracket_pose(g['y'] / 2 + PLATE_T, z0))
    face = g['y'] / 2 + PLATE_T
    cam = box(-CAM['w'] / 2, CAM['w'] / 2, face + 5, face + 5 + CAM['h'], z0 + 12, z0 + 12 + CAM['d'])
    return [(body, '#b0b0b0'), (fingers, '#303030')] + [(p, '#3b82f6') for p in parts] + [(br, '#f59e0b'), (cam, '#555577')]


def render(items, title, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(15, 5.5))
    pts = np.vstack([m.vertices for m, _ in items])
    c, r = (pts.max(0) + pts.min(0)) / 2, (pts.max(0) - pts.min(0)).max() / 2
    for i, (el, az, name) in enumerate(((20, -50, '비스듬히'), (0, 0, '옆 (X+)'), (0, 90, '앞 (Y+, 로고 면)'))):
        ax = fig.add_subplot(1, 3, i + 1, projection='3d')
        for m, col in items:
            light = 0.45 + 0.55 * np.clip(m.face_normals @ np.array([0.4, 0.6, -0.7]) / 1.0, 0, 1)
            rgb = np.array(matplotlib.colors.to_rgb(col))
            ax.add_collection3d(Poly3DCollection(m.vertices[m.faces], facecolors=np.clip(rgb * light[:, None], 0, 1),
                                                 edgecolor='none'))
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] + r, c[2] - r)
        ax.view_init(el, az); ax.set_title(name); ax.set_xlabel('X'); ax.set_ylabel('Y'); ax.set_zlabel('Z (손가락 쪽)')
    fig.suptitle(title)
    plt.tight_layout()
    plt.savefig(path, dpi=80)
    plt.close(fig)


def main():
    import matplotlib
    matplotlib.rcParams['font.family'] = ['NanumGothic', 'Noto Sans CJK JP', 'DejaVu Sans']
    bracket = bracket_m3(trimesh.load(BRACKET_STL))
    bracket.export(HERE / 'realsense_bracket_m3.stl')
    engage, need = check_screw_fit()
    report = []

    g = GRIPPERS['egp40']
    z0 = 36.0
    a = plate_a(g, z0)
    a.export(HERE / 'A_egp40_plate.stl')
    render(scene(g, [a], z0, bracket), 'A: EGP 40 측면 M4 고정판', HERE / 'A_egp40_preview.png')
    report.append(f'A_egp40_plate.stl  {np.round(a.extents, 1)}  M4x12 2개 (그리퍼 나사가 M4), M3x10 2개 + M3 너트')

    for name, z0 in (('egp40', 44.0), ('egp64', 52.0)):
        g = GRIPPERS[name]
        za, _ = plate_z_range(z0)
        assert za >= g['plug_z'], f'{name}: 판 윗끝 {za:.1f}이 커넥터 높이 {g["plug_z"]}와 겹침'
        front, back = clamp_half(g, z0, True), clamp_half(g, z0, False)
        front.export(HERE / f'B_{name}_clamp_front.stl')
        back.export(HERE / f'B_{name}_clamp_back.stl')
        render(scene(g, [front, back], z0, bracket), f'B: {name.upper()} 클램프', HERE / f'B_{name}_preview.png')
        report.append(f'B_{name}: 앞쪽 {np.round(front.extents, 1)}, 뒤쪽 {np.round(back.extents, 1)}, '
                      f'M3x{CLAMP_SCREW} 4개 + M3 너트 4개 (최소 {need:.1f}mm), M3x10 2개 + M3 너트 2개 (너트 물림 {engage:.2f}mm), '
                      f'높이 Z {za:.0f}~{za + front.extents[2]:.0f}')
    for p in [a] + [trimesh.load(HERE / f) for f in ('B_egp40_clamp_front.stl', 'B_egp64_clamp_back.stl')]:
        assert p.is_watertight
    print('\n'.join(report))


if __name__ == '__main__':
    main()
