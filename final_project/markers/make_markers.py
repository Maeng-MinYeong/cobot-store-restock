"""ArUco 마커 PDF (케이스 0~15, 칸 20~23, 검은 부분 30 mm)

  python3 make_markers.py
"""
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

KOREAN_FONT = '/usr/share/fonts/truetype/nanum/NanumGothic.ttf'

HERE = Path(__file__).resolve().parent
MARKER_MM, MARGIN_MM = 30.0, 5.0
CASES = [(i, f'상품{i // 4} 케이스 {i % 4 + 1} (S{i // 4 + 1})') for i in range(16)]
SLOTS = [(20 + i, f'칸 S{i + 1} 바닥') for i in range(4)]


def main():
    font_manager.fontManager.addfont(KOREAN_FONT)
    matplotlib.rcParams['font.family'] = font_manager.FontProperties(fname=KOREAN_FONT).get_name()
    matplotlib.rcParams['pdf.fonttype'] = 42
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 210)
    ax.set_ylim(297, 0)
    ax.axis('off')
    ax.text(105, 12, 'ArUco DICT_4X4_50  ·  검은 부분 30 mm  ·  실제 크기(100%)로 인쇄',
            ha='center', fontsize=10)
    cell = MARKER_MM + 2 * MARGIN_MM
    items = CASES + SLOTS
    cols, gap_x, gap_y = 4, 8.0, 10.0
    x0 = (210 - cols * cell - (cols - 1) * gap_x) / 2
    for k, (mid, label) in enumerate(items):
        r, c = divmod(k, cols)
        x, y = x0 + c * (cell + gap_x), 22 + r * (cell + gap_y)
        ax.add_patch(plt.Rectangle((x, y), cell, cell, fill=False, ls=(0, (2, 2)), lw=0.4, ec='0.6'))
        bits = cv2.aruco.generateImageMarker(d, mid, 6)
        u = MARKER_MM / 6
        for i in range(6):
            for j in range(6):
                if bits[i, j] == 0:
                    ax.add_patch(plt.Rectangle((x + MARGIN_MM + j * u, y + MARGIN_MM + i * u), u, u,
                                               fc='black', ec='black', lw=0.05))
        ax.text(x + cell / 2, y + cell + 4, f'ID {mid}  {label}', ha='center', fontsize=7)
    # 100 mm 눈금자
    y = 280
    ax.plot([55, 155], [y, y], 'k', lw=0.8)
    for t in range(0, 101, 10):
        ax.plot([55 + t, 55 + t], [y, y - (3 if t % 50 else 5)], 'k', lw=0.6)
    ax.text(105, y + 6, '100 mm (자로 재서 다르면 인쇄 배율 확인)', ha='center', fontsize=8)
    ax.set_xlim(0, 210)
    ax.set_ylim(297, 0)
    fig.savefig(HERE / 'markers_A4.pdf')
    print(HERE / 'markers_A4.pdf')


if __name__ == '__main__':
    main()
