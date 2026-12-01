"""시스템 구조도 v3 (PNG, draw.io)

  python3 gen_architecture_v3.py
"""
from pathlib import Path
from xml.sax.saxutils import escape

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Ellipse, FancyBboxPatch, Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
TITLE = 'Convenience Store Restocking Robot · System Architecture v3 (ROS 2)'

KIND = {
    'node':   ('#ffffff', '#6c8ebf', 1.2, True),
    'nodeB':  ('#ffffff', '#6c8ebf', 2.2, True),
    'safe':   ('#ffffff', '#b85450', 2.2, True),
    'cam':    ('#ffe6cc', '#d79b00', 1.2, True),
    'robot':  ('#ffffff', '#9673a6', 1.2, True),
    'tool':   ('#f5f5f5', '#666666', 1.2, True),
    'site':   ('#ffffff', '#666666', 1.2, False),
    'db':     ('#d5e8d4', '#82b366', 1.2, True),
}
LANE = {
    'pc':    ('#dae8fc', '#6c8ebf', False),
    'proc':  ('#f5f9ff', '#6c8ebf', True),
    'robot': ('#e1d5e7', '#9673a6', False),
    'site':  ('#f5f5f5', '#666666', False),
}

LANES = [  # id, x, y, w, h, 제목, 종류
    ('lc', 0, 50, 460, 450, 'Customer PC (Wi-Fi) · kiosk next to shelf', 'pc'),
    ('lk', 20, 95, 420, 390, 'Process · kiosk.py (PyQt6, separate venv, no ROS)', 'proc'),
    ('lw', 0, 640, 460, 330, 'Work site', 'site'),
    ('lo', 540, 50, 940, 860, 'Owner PC · ROS 2 Humble (wired 192.168.137.x robot network + Wi-Fi)', 'pc'),
    ('lr', 540, 950, 940, 190, 'Doosan M0609 (192.168.137.100)', 'robot'),
]
BOXES = [  # id, x, y, w, h, 라벨, 종류
    ('kui', 40, 140, 380, 70, ['Kiosk UI (PyQt6)', 'Cart · −/+ · pay · result screen (retry keeps order ID)'], 'nodeB'),
    ('scan', 40, 270, 175, 95, ['Checkout Scanner', 'ArUco 0–3 in scan box', '0.5 s hold · 1 s gone'], 'node'),
    ('pres', 245, 270, 175, 95, ['Presence Detector', 'MediaPipe Pose', 'person 0/1 · 1.5 s hold'], 'node'),
    ('webcam', 95, 540, 270, 70, ['Kiosk webcam', 'Scan area + shelf front'], 'cam'),
    ('shelf', 20, 685, 200, 110, ['Shelf 2×2', '1 case per slot', 'customer front / robot back', 'slot markers 10–13'], 'site'),
    ('boxes', 240, 685, 200, 110, ['Stock boxes ×4', 'cases lying, marker up', 'wrist cam picks by ID'], 'site'),
    ('drop', 20, 815, 200, 70, ['Drop zone', 'temporary spot for swaps'], 'site'),
    ('mk', 240, 815, 200, 135, ['Markers (ArUco 4×4_50)', 'case 0–3 on handle', '(= home slot S1–S4)', 'slot 10–13 on slot floor', 'visible = empty'], 'site'),
    ('store', 570, 100, 250, 80, ['store_server', 'TCP :21000 · SALE / PERSON', 'publishes /store/state 1 Hz'], 'nodeB'),
    ('db', 570, 230, 250, 90, ['store.db (sqlite3)', 'products · inventory', 'sales · robot_log'], 'db'),
    ('plan', 880, 100, 270, 110, ['task_planner', 'restock queue · patrol rules', 'vision offset via TF (±30 mm)', 'waits while /safety/hold'], 'nodeB'),
    ('oui', 1210, 100, 250, 110, ['owner_ui (PyQt6)', 'shelf 2×2 state · stock · sales', 'wrist camera · task log', 'patrol · auto · restock'], 'nodeB'),
    ('safety', 570, 400, 250, 80, ['safety', 'person or 3 s silence → pause', 'clear 3 s → resume'], 'safe'),
    ('link', 880, 400, 270, 100, ['robot_link', 'action /robot/task', 'HOME · LOOK · PICK · PLACE', 'one goal at a time'], 'nodeB'),
    ('vision', 1210, 400, 250, 100, ['wrist_vision', 'ArUco detect · solvePnP', 'filters IDs 0–3, 10–13', 'service /vision/look'], 'nodeB'),
    ('rs', 1210, 620, 250, 70, ['realsense2_camera', 'color image + camera_info'], 'node'),
    ('drv', 720, 610, 430, 100, ['Doosan ROS 2 driver (dsr_bringup2)', 'motion · tool I/O · move_pause / resume', 'TF base_link → link_6  (+ static link_6 → camera_link)'], 'node'),
    ('tools', 570, 780, 250, 80, ['Tools', 'teach → poses.yaml', 'handeye → camera.yaml'], 'tool'),
    ('grip', 570, 1000, 230, 110, ['Gripper · SCHUNK EGP', 'tool digital out 1 / 2'], 'robot'),
    ('ctrl', 820, 1000, 330, 110, ['Controller (DRCF)', 'motion execution', 'collision detection · E-stop', '(real safety)'], 'robot'),
    ('cam', 1210, 1000, 250, 110, ['RealSense D435', 'on gripper · 3D-printed clamp', 'hand-eye calibrated'], 'cam'),
]
# id, 점, 라벨, 종류, 양방향, 라벨 위치
EDGES = [
    ('e1', [(127, 540), (127, 365)], 'USB', 'solid', False, None),
    ('e2', [(332, 540), (332, 365)], 'USB', 'solid', False, None),
    ('e3', [(127, 270), (127, 210)], 'product ID', 'dashed', False, None),
    ('e4', [(332, 270), (332, 210)], 'person 0/1', 'dashed', False, None),
    ('e5', [(420, 160), (570, 160)], 'TCP :21000 (Wi-Fi)\nSALE · PERSON 1 Hz', 'solid', False, (495, 132)),
    ('e6', [(695, 180), (695, 230)], 'SALE → stock −1', 'dashed', False, (695, 205)),
    ('e7', [(820, 125), (880, 125)], '/store/sale', 'solid', False, (850, 112)),
    ('e8', [(880, 160), (820, 160)], '/store/record', 'solid', False, (850, 147)),
    ('e9', [(695, 100), (695, 88), (1335, 88), (1335, 100)], '/store/state (1 Hz)', 'solid', False, (1015, 88)),
    ('e10', [(1210, 155), (1150, 155)], 'patrol · auto\n/planner/log', 'solid', True, (1180, 132)),
    ('e11', [(570, 115), (555, 115), (555, 440), (570, 440)], '/store/\nperson_present', 'red', False, (575, 360)),
    ('e12', [(820, 420), (850, 420), (850, 195), (880, 195)], '/safety/hold', 'red', False, (850, 300)),
    ('e13', [(695, 480), (695, 660), (720, 660)], 'move_pause\nmove_resume', 'red', False, (695, 560)),
    ('e14', [(1015, 210), (1015, 400)], '/robot/task (action)', 'solid', True, (1015, 305)),
    ('e15', [(1150, 200), (1180, 200), (1180, 450), (1210, 450)], '/vision/look', 'solid', True, (1180, 330)),
    ('e16', [(1015, 500), (1015, 610)], 'move_joint / move_line\ncheck_motion · tool I/O · stop', 'solid', False, (1015, 555)),
    ('e17', [(1335, 620), (1335, 500)], 'image', 'solid', False, (1335, 560)),
    ('e18', [(1335, 1000), (1335, 690)], 'USB 3', 'solid', False, (1335, 920)),
    ('e19', [(935, 710), (935, 1000)], 'DRFL TCP :12345 (wired)', 'solid', True, (935, 920)),
    ('e20', [(820, 1055), (800, 1055)], '', 'dashed', False, None),
    ('e21', [(685, 1110), (685, 1155), (230, 1155), (230, 970)], 'grip · place · patrol', 'solid', False, (450, 1155)),
    ('e22', [(820, 820), (850, 820), (850, 710)], 'teach / calibrate', 'dashed', False, (850, 770)),
]
MESSAGES = [
    'Customer → Owner (TCP 21000): SALE,order_id,product,qty → OK / DUP / OUT_OF_STOCK · PERSON,0|1 every 1 s (3 s silence = person present)',
    'ROS 2 inside Owner PC: /store/sale · /store/state · /store/person_present · /safety/hold · /store/record · /vision/look · /planner/patrol · /planner/auto',
    'task_planner → robot_link: action /robot/task {HOME|LOOK|PICK|PLACE, place, offset} · robot_link rejects a new goal while one runs',
    'safety → driver: /dsr01/motion/move_pause · move_resume directly (does not go through task_planner)',
    'Files: poses.yaml (teach) · camera.yaml link_6→camera_link (handeye) · store_marker_refs.yaml (teach_ref) · store.db',
]
LEGEND = [('cam', 'Camera (hardware)'), ('nodeB', 'ROS 2 node / process'), ('db', 'Data store'), ('safe', 'Safety path (red)'),
          ('robot', 'Robot hardware'), ('solid', 'Between processes / devices'), ('dashed', 'Inside one process / device')]
EDGE_STYLE = {'solid': ('#000000', '-', 2.0), 'dashed': ('#000000', (0, (3, 3)), 1.2),
              'red': ('#b85450', '-', 2.0), 'reddash': ('#b85450', (0, (3, 3)), 1.2)}


def png(path, scale=1.4):
    W, H = 1480, 1410
    fig = plt.figure(figsize=(W * scale / 100, H * scale / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis('off')
    fs = 7.6 * scale
    ax.text(0, 22, TITLE, fontsize=fs * 1.9, fontweight='bold', va='center')
    for _, x, y, w, h, title, kind in LANES:
        head, line, dashed = LANE[kind]
        ls = (0, (4, 3)) if dashed else '-'
        ax.add_patch(Rectangle((x, y), w, h, fc='white' if not dashed else 'none', ec=line, lw=1.2, ls=ls))
        ax.add_patch(Rectangle((x, y), w, 30, fc=head, ec=line, lw=1.2, ls=ls))
        ax.text(x + w / 2, y + 15, title, ha='center', va='center', fontsize=fs * 1.05, fontweight='bold')
    for _, x, y, w, h, lines, kind in BOXES:
        fc, ec, lw, rounded = KIND[kind]
        if kind == 'db':
            ax.add_patch(Rectangle((x, y + 10), w, h - 20, fc=fc, ec='none'))
            ax.plot([x, x], [y + 10, y + h - 10], color=ec, lw=lw)
            ax.plot([x + w, x + w], [y + 10, y + h - 10], color=ec, lw=lw)
            ax.add_patch(Ellipse((x + w / 2, y + h - 10), w, 20, fc=fc, ec=ec, lw=lw))
            ax.add_patch(Ellipse((x + w / 2, y + 10), w, 20, fc=fc, ec=ec, lw=lw))
        elif rounded:
            ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=10', fc=fc, ec=ec, lw=lw))
        else:
            ax.add_patch(Rectangle((x, y), w, h, fc=fc, ec=ec, lw=lw))
        n = len(lines)
        cy0 = y + h / 2 - (n - 1) * 8.5 + (4 if kind == 'db' else 0)
        for k, t in enumerate(lines):
            ax.text(x + w / 2, cy0 + k * 17, t, ha='center', va='center', fontsize=fs * (1.05 if k == 0 else 0.95),
                    fontweight='bold' if k == 0 else 'normal')
    for _, pts, label, kind, both, lp in EDGES:
        color, ls, lw = EDGE_STYLE[kind]
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color=color, ls=ls, lw=lw, solid_capstyle='butt')
        arrow(ax, pts[-2], pts[-1], color)
        if both:
            arrow(ax, pts[1], pts[0], color)
        if label:
            if lp is None:
                (x0, y0), (x1, y1) = pts[0], pts[1]
                lp = ((x0 + x1) / 2, (y0 + y1) / 2)
            ax.text(lp[0], lp[1], label, ha='center', va='center', fontsize=fs * 0.92, color='#000000',
                    linespacing=1.15, bbox=dict(fc='white', ec='none', pad=1.2))
    # 메시지 상자
    x, y, w, h = 0, 1180, 1000, 150
    ax.add_patch(Rectangle((x, y), w, h, fc='#f5f5f5', ec='#666666', lw=1.2))
    ax.text(x + 10, y + 16, 'Messages', fontsize=fs, fontweight='bold', va='center')
    for k, t in enumerate(MESSAGES):
        ax.text(x + 10, y + 40 + k * 22, t, fontsize=fs * 0.9, va='center')
    # 범례
    x, y, w, h = 1040, 1180, 440, 225
    ax.add_patch(Rectangle((x, y), w, h, fc='white', ec='#666666', lw=1.2))
    ax.text(x + w / 2, y + 16, 'Legend', ha='center', fontsize=fs, fontweight='bold', va='center')
    for k, (kind, text) in enumerate(LEGEND):
        yy = y + 42 + k * 26
        if kind in EDGE_STYLE:
            c, ls, lw = EDGE_STYLE[kind]
            ax.plot([x + 15, x + 55], [yy, yy], color=c, ls=ls, lw=lw + 0.8)
        else:
            fc, ec, lw, _ = KIND[kind]
            ax.add_patch(Rectangle((x + 15, yy - 9), 40, 18, fc=fc, ec=ec, lw=lw))
        ax.text(x + 70, yy, text, fontsize=fs, va='center')
    fig.savefig(path, dpi=100, facecolor='white')
    plt.close(fig)


def arrow(ax, p0, p1, color):
    ax.annotate('', xy=p1, xytext=p0, arrowprops=dict(arrowstyle='-|>', color=color, lw=0, mutation_scale=16,
                                                      shrinkA=0, shrinkB=0))


def drawio(path):
    cells = []
    html = lambda lines: '&lt;b&gt;' + escape(lines[0]) + '&lt;/b&gt;' + ''.join('&lt;br&gt;' + escape(t) for t in lines[1:])
    cells.append(f'<mxCell id="title" value="{escape(TITLE)}" style="text;html=1;fontSize=20;fontStyle=1;align=left;'
                 f'verticalAlign=middle;" vertex="1" parent="1"><mxGeometry x="0" y="5" width="900" height="35" as="geometry"/></mxCell>')
    for lid, x, y, w, h, title, kind in LANES:
        head, line, dashed = LANE[kind]
        st = f'swimlane;startSize=30;html=1;fillColor={head};strokeColor={line};fontStyle=1;' + ('dashed=1;' if dashed else '')
        cells.append(f'<mxCell id="{lid}" value="{escape(title)}" style="{st}" vertex="1" parent="1">'
                     f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')
    boxes = {b[0]: b for b in BOXES}
    for bid, x, y, w, h, lines, kind in BOXES:
        fc, ec, lw, rounded = KIND[kind]
        shape = 'shape=cylinder3;boundedLbl=1;size=12;' if kind == 'db' else f'rounded={int(rounded)};'
        st = f'{shape}whiteSpace=wrap;html=1;fillColor={fc};strokeColor={ec};strokeWidth={2 if lw > 2 else 1};'
        cells.append(f'<mxCell id="{bid}" value="{html(lines)}" style="{st}" vertex="1" parent="1">'
                     f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')

    def owner(p):
        for bid, x, y, w, h, *_ in BOXES + [(lid, x, y, w, h) for lid, x, y, w, h, *_ in LANES]:
            if x - 0.5 <= p[0] <= x + w + 0.5 and y - 0.5 <= p[1] <= y + h + 0.5:
                return bid, (p[0] - x) / w, (p[1] - y) / h
        return None, 0, 0
    for eid, pts, label, kind, both, _ in EDGES:
        color, _, lw = EDGE_STYLE[kind]
        src, sx, sy = owner(pts[0])
        dst, tx, ty = owner(pts[-1])
        st = (f'edgeStyle=orthogonalEdgeStyle;rounded=1;html=1;labelBackgroundColor=#ffffff;strokeColor={color};'
              f'strokeWidth={2 if lw >= 2 else 1};' + ('dashed=1;' if 'dash' in kind else '') + ('startArrow=classic;' if both else '')
              + f'exitX={sx:.3f};exitY={sy:.3f};entryX={tx:.3f};entryY={ty:.3f};')
        way = ''.join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in pts[1:-1])
        cells.append(f'<mxCell id="{eid}" value="{escape(label).replace(chr(10), "&lt;br&gt;")}" style="{st}" edge="1" parent="1"'
                     f' source="{src}" target="{dst}"><mxGeometry relative="1" as="geometry">'
                     + (f'<Array as="points">{way}</Array>' if way else '') + '</mxGeometry></mxCell>')
    msg = '&lt;b&gt;Messages&lt;/b&gt;' + ''.join('&lt;br&gt;' + escape(m) for m in MESSAGES)
    cells.append(f'<mxCell id="msg" value="{msg}" style="rounded=0;whiteSpace=wrap;html=1;align=left;verticalAlign=top;'
                 f'spacingLeft=8;spacingTop=4;fillColor=#f5f5f5;strokeColor=#666666;fontSize=11;" vertex="1" parent="1">'
                 f'<mxGeometry x="0" y="1180" width="1000" height="150" as="geometry"/></mxCell>')
    leg = '&lt;b&gt;Legend&lt;/b&gt;&lt;br&gt;' + '&lt;br&gt;'.join(escape(t) for _, t in LEGEND)
    cells.append(f'<mxCell id="legend" value="{leg}" style="rounded=0;whiteSpace=wrap;html=1;fillColor=none;strokeColor=#666666;'
                 f'verticalAlign=top;align=left;spacingLeft=8;" vertex="1" parent="1">'
                 f'<mxGeometry x="1040" y="1180" width="440" height="225" as="geometry"/></mxCell>')
    xml = ('<?xml version="1.0" encoding="UTF-8"?>\n<mxfile host="drawio" version="26.0.0">\n'
           '  <diagram name="System Architecture v3">\n    <mxGraphModel dx="1500" dy="1410" grid="1" gridSize="10" guides="1" '
           'tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="1480" pageHeight="1410" math="0" shadow="0">\n'
           '      <root>\n        <mxCell id="0" />\n        <mxCell id="1" parent="0" />\n'
           + ''.join(f'        {c}\n' for c in cells) + '      </root>\n    </mxGraphModel>\n  </diagram>\n</mxfile>\n')
    path.write_text(xml, encoding='utf-8')
    unknown = [e[0] for e in EDGES if owner(e[1][0])[0] is None or owner(e[1][-1])[0] is None]
    return unknown


if __name__ == '__main__':
    png(HERE / 'architecture_v3.png')
    bad = drawio(HERE / 'architecture_v3.drawio')
    print('architecture_v3.png, architecture_v3.drawio', '/ 박스에 안 붙은 선:', bad or '없음')
