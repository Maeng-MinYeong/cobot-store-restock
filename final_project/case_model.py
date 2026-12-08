"""진열 케이스 3D 모델 (STL) 생성

  python3 case_model.py
"""
import math
from pathlib import Path

# 치수 (mm)
W = 130          # 케이스 폭 (옆판 바깥 기준)
D = 100          # 바닥판 깊이
H = 200          # 뒤판 높이
T = 4            # 판 두께
SNACK_T = 30     # 과자 두께 (그림용)
GUSSET_H = 185   # 옆판 높이 (뒤판 쪽)
GUSSET_D = 80    # 옆판 바닥 길이 (뒤판에서 앞으로)
SLOTS = [(50, 75), (125, 150)]   # 벨크로 구멍 높이 범위
SLOT_GAP = 6             # 벨크로 구멍 폭
GRIP = 34                # 손잡이 한 변 (그리퍼 최대 벌림에 여유. 마커 종이는 여백 2 mm로 잘라 붙임)
MARKER = 30              # 마커 한 변
GRIP_D = 30              # 손잡이가 뒤로 나온 길이
GRIP_ZC = 100            # 손잡이 중심 높이

OUT = Path(__file__).resolve().parent


def box(x0, y0, z0, x1, y1, z1):
    p = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
    q = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    return [t for a, b, c, d in q for t in ((p[a], p[b], p[c]), (p[a], p[c], p[d]))]


def extrude_x(poly, x0, x1):
    area = sum(poly[i][0] * poly[i - 1][1] - poly[i - 1][0] * poly[i][1] for i in range(len(poly)))
    if area > 0:
        poly = poly[::-1]
    a = [(x0, y, z) for y, z in poly]
    b = [(x1, y, z) for y, z in poly]
    n = len(poly)
    tris = [(a[0], a[i + 1], a[i]) for i in range(1, n - 1)]       # x0 면 (-x 방향)
    tris += [(b[0], b[i], b[i + 1]) for i in range(1, n - 1)]      # x1 면 (+x 방향)
    for i in range(n):
        j = (i + 1) % n
        tris += [(a[i], a[j], b[j]), (a[i], b[j], b[i])]
    return tris


def gusset_pieces(x0, x1):
    back = D - T
    ys0 = back - SLOT_GAP

    def yh(z):                        # 빗변의 y
        return back - GUSSET_D * (GUSSET_H - z) / (GUSSET_H - T)

    polys, prev = [], T
    for z0, z1 in sorted(SLOTS):
        assert prev < z0 < z1 < GUSSET_H, "구멍 높이 범위가 겹치거나 옆판 밖"
        assert ys0 > yh(z1) + 3, "구멍 앞 벽이 3mm 미만: GUSSET_H/GUSSET_D 를 늘리거나 구멍을 낮추기"
        polys.append([(yh(prev), prev), (back, prev), (back, z0), (yh(z0), z0)])   # 구멍 사이
        polys.append([(yh(z0), z0), (ys0, z0), (ys0, z1), (yh(z1), z1)])           # 구멍 앞
        prev = z1
    polys.append([(yh(prev), prev), (back, prev), (back, GUSSET_H)])               # 맨 위
    pieces = [extrude_x(p, x0, x1) for p in polys]
    check_closed({f"gusset piece {i}": t for i, t in enumerate(pieces)})
    return [t for piece in pieces for t in piece]


def build():
    assert D - T - GUSSET_D >= 0, "옆판이 바닥판보다 길다"
    gz0, gz1 = GRIP_ZC - GRIP / 2, GRIP_ZC + GRIP / 2
    assert gz1 <= H, "손잡이가 뒤판 위로 나감"
    assert GRIP - MARKER >= 4, "마커 둘레 흰 여백이 2mm 미만: MARKER 를 줄이거나 GRIP 을 키우기"
    for z0, z1 in SLOTS:
        assert gz0 >= z1 + 5 or gz1 <= z0 - 5, "손잡이가 벨크로 구멍 높이와 겹침: GRIP_ZC 나 GRIP 조정"
    return {
        "base": box(0, 0, 0, W, D, T),
        "back": box(0, D - T, T, W, D, H),
        "gusset_l": gusset_pieces(0, T),
        "gusset_r": gusset_pieces(W - T, W),
        "grip": box((W - GRIP) / 2, D, gz0, (W + GRIP) / 2, D + GRIP_D, gz1),
    }


def preview_only():
    back = D - T
    front = back - SNACK_T
    ya, yb = back - SLOT_GAP + 1, back - 1           # 구멍 안을 지나는 끈
    m = GRIP - 1                      # 흰 여백 포함 마커 판
    strap, out_l, out_r, rear, velcro = [], [], [], [], []
    for z0, z1 in SLOTS:
        za, zb = z0 + 2, z1 - 2
        strap += (box(T, front - 3, za, W - T, front, zb)               # 과자 앞을 감쌈
                  + box(T, front - 3, za, T + 2.5, back - 1, zb)        # 옆판 안쪽 면
                  + box(W - T - 2.5, front - 3, za, W - T, back - 1, zb)
                  + box(0, ya, za, T, yb, zb)                           # 구멍 통과
                  + box(W - T, ya, za, W, yb, zb))
        out_l += box(-3, ya, za, 0, D + 3, zb)                          # 옆판 바깥 → 뒤로
        out_r += box(W, ya, za, W + 3, D + 3, zb)
        rear += box(-3, D, za, W + 3, D + 3, zb)                         # 뒤판 뒤를 가로지름
        velcro += box(W * 0.62, D + 3, za - 1, W * 0.88, D + 5, zb + 1)  # 벨크로 맞물림
    return {
        "snack": box(T + 3, front, T, W - T - 3, back, T + 180),
        "strap": strap, "strap_out_l": out_l, "strap_out_r": out_r,
        "strap_back": rear, "velcro": velcro,
        "marker": box((W - m) / 2, D + GRIP_D, GRIP_ZC - m / 2, (W + m) / 2, D + GRIP_D + 0.6, GRIP_ZC + m / 2),
        "marker_bits": marker_cells(MARKER),
    }


# 그림용 마커 패턴
BITS = ["1011",
        "0101",
        "0011",
        "0110"]


def marker_cells(size):
    c = size / 6
    x0, z0 = W / 2 - size / 2, GRIP_ZC + size / 2
    y0, y1 = D + GRIP_D + 0.6, D + GRIP_D + 1.2
    cells = []
    for r in range(6):
        for k in range(6):
            border = r in (0, 5) or k in (0, 5)
            if border or BITS[r - 1][k - 1] == "0":
                cells += box(x0 + k * c, y0, z0 - (r + 1) * c, x0 + (k + 1) * c, y1, z0 - r * c)
    return cells


def normal(t):
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = t
    u, v = (bx - ax, by - ay, bz - az), (cx - ax, cy - ay, cz - az)
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    m = math.sqrt(sum(c * c for c in n)) or 1
    return tuple(c / m for c in n)


def write_stl(parts, path):
    lines = ["solid case"]
    for tris in parts.values():
        for t in tris:
            lines.append("facet normal %.4f %.4f %.4f" % normal(t))
            lines.append(" outer loop")
            lines += [" vertex %.3f %.3f %.3f" % v for v in t]
            lines += [" endloop", "endfacet"]
    lines.append("endsolid case")
    path.write_text("\n".join(lines), encoding="ascii")


COLOR = {"base": (201, 214, 232), "back": (201, 214, 232), "gusset_l": (222, 230, 242),
         "gusset_r": (222, 230, 242), "grip": (122, 140, 168), "snack": (255, 205, 150),
         "strap": (70, 160, 90), "strap_out_l": (70, 160, 90), "strap_out_r": (70, 160, 90),
         "strap_back": (70, 160, 90), "velcro": (35, 110, 55), "marker": (250, 250, 250), "marker_bits": (20, 20, 20)}


def render(parts, cam, order, ox, oy, size):
    def dot(a, b):
        return sum(i * j for i, j in zip(a, b))

    def norm(v):
        m = math.sqrt(dot(v, v))
        return tuple(c / m for c in v)

    cam = norm(cam)
    right = norm((-cam[1], cam[0], 0))                    # z축 × cam
    up = (cam[1] * right[2] - cam[2] * right[1], cam[2] * right[0] - cam[0] * right[2],
          cam[0] * right[1] - cam[1] * right[0])           # cam × right
    light = norm((0.3, -0.5, 0.8))

    faces = []
    for pd, name in enumerate(order):
        for t in parts[name]:
            n = normal(t)
            if dot(n, cam) <= 0:
                continue
            shade = 0.6 + 0.4 * max(0, dot(n, light))
            faces.append(((pd, sum(dot(p, cam) for p in t) / 3), t,
                          tuple(min(255, int(c * shade)) for c in COLOR[name])))
    faces.sort(key=lambda f: f[0])
    pts2 = [(dot(p, right), -dot(p, up)) for _, t, _ in faces for p in t]
    x0, x1 = min(p[0] for p in pts2), max(p[0] for p in pts2)
    y0, y1 = min(p[1] for p in pts2), max(p[1] for p in pts2)
    s = min(size[0] / (x1 - x0), size[1] / (y1 - y0))
    out = []
    for _, t, (r, g, b) in faces:
        pts = " ".join("%.1f,%.1f" % (ox + (dot(p, right) - x0) * s, oy + (-dot(p, up) - y0) * s) for p in t)
        out.append(f'<polygon points="{pts}" fill="rgb({r},{g},{b})" stroke="rgb({r},{g},{b})" stroke-width="0.6"/>')
    return out


def write_preview(parts, path):
    allp = {**parts, **preview_only()}
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="980" height="560" '
           'font-family="Malgun Gothic, sans-serif"><rect width="980" height="560" fill="#fff"/>',
           f'<text x="20" y="30" font-size="16" font-weight="bold">case_model.stl 미리보기 '
           f'(W{W} × D{D} × H{H} mm · 손잡이 {GRIP}□ × {GRIP_D} · 마커 {MARKER}□)</text>',
           '<text x="20" y="52" font-size="13" fill="#666">주황 = 과자, 초록 = 벨크로 끈 (진한 초록 = 뒤에서 맞물리는 부분), 손잡이 뒷면 = 예시 ArUco 마커 (그림용, STL 에는 없음)</text>',
           '<text x="40" y="90" font-size="14" font-weight="bold">고객 쪽에서 본 모습</text>',
           '<text x="520" y="90" font-size="14" font-weight="bold">로봇 쪽에서 본 모습</text>']
    front = ["base", "grip", "marker", "marker_bits", "strap_back", "velcro", "strap_out_l", "back",
             "gusset_l", "snack", "strap", "gusset_r", "strap_out_r"]
    rear = ["base", "gusset_l", "strap_out_l", "strap", "snack", "gusset_r", "back", "strap_out_r",
            "strap_back", "velcro", "grip", "marker", "marker_bits"]
    svg += render(allp, (1, -1, 0.9), front, 60, 110, (380, 420))
    svg += render(allp, (1, 1, 0.9), rear, 540, 110, (380, 420))
    svg.append("</svg>")
    path.write_text("\n".join(svg), encoding="utf-8")


def check_closed(parts):
    for name, tris in parts.items():
        edges = {}
        for t in tris:
            for i in range(3):
                e = tuple(sorted((t[i], t[(i + 1) % 3])))
                edges[e] = edges.get(e, 0) + 1
        bad = [e for e, c in edges.items() if c != 2]
        assert not bad, f"{name} 가 닫혀 있지 않음 ({len(bad)} edges)"


if __name__ == "__main__":
    parts = build()
    check_closed({k: v for k, v in parts.items() if not k.startswith("gusset")})
    write_stl(parts, OUT / "case_model.stl")
    write_preview(parts, OUT / "case_model_preview.svg")
    print("triangles:", sum(len(t) for t in parts.values()))
