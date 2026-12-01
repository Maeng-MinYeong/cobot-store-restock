"""손-눈 보정용 ChArUco 보드 PDF (5x7, 칸 30 mm, 마커 22 mm)

  python3 make_charuco.py
"""
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

HERE = Path(__file__).resolve().parent
KOREAN_FONT = '/usr/share/fonts/truetype/nanum/NanumGothic.ttf'
COLS, ROWS, SQUARE_MM, MARKER_MM = 5, 7, 30.0, 22.0
DICT = cv2.aruco.DICT_5X5_100


def board():
    return cv2.aruco.CharucoBoard((COLS, ROWS), SQUARE_MM / 1000, MARKER_MM / 1000,
                                  cv2.aruco.getPredefinedDictionary(DICT))


def main():
    font_manager.fontManager.addfont(KOREAN_FONT)
    matplotlib.rcParams['font.family'] = font_manager.FontProperties(fname=KOREAN_FONT).get_name()
    matplotlib.rcParams['pdf.fonttype'] = 42
    b = board()
    d = cv2.aruco.getPredefinedDictionary(DICT)
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.axis('off')
    x0, y0 = (210 - COLS * SQUARE_MM) / 2, 40.0
    rect = lambda x, y, w, h: ax.add_patch(plt.Rectangle((x0 + x, y0 + y), w, h, fc='black', ec='black', lw=0.05))
    for r in range(ROWS):
        for c in range(COLS):
            if (r + c) % 2 == 0:
                rect(c * SQUARE_MM, r * SQUARE_MM, SQUARE_MM, SQUARE_MM)
    for mid, corners in zip(b.getIds().flatten(), b.getObjPoints()):
        tl = corners.reshape(4, 3)[0] * 1000
        bits = cv2.aruco.generateImageMarker(d, int(mid), 7)
        u = MARKER_MM / 7
        for i in range(7):
            for j in range(7):
                if bits[i, j] == 0:
                    rect(tl[0] + j * u, tl[1] + i * u, u, u)
    ax.text(105, 20, f'손-눈 보정 보드  ChArUco {COLS}x{ROWS}  칸 {SQUARE_MM:.0f} mm  마커 {MARKER_MM:.0f} mm  DICT_5X5_100',
            ha='center', fontsize=9)
    ax.text(105, 28, '실제 크기(100%)로 인쇄 · 휘지 않는 판에 붙여 테이블에 고정', ha='center', fontsize=8)
    y = 280                                     # 100 mm 눈금자
    ax.plot([55, 155], [y, y], 'k', lw=0.8)
    for t in range(0, 101, 10):
        ax.plot([55 + t, 55 + t], [y, y - (3 if t % 50 else 5)], 'k', lw=0.6)
    ax.text(105, y + 6, '100 mm', ha='center', fontsize=8)
    ax.set_xlim(0, 210)
    ax.set_ylim(297, 0)
    fig.savefig(HERE / 'charuco_A4.pdf')
    print(HERE / 'charuco_A4.pdf')


if __name__ == '__main__':
    main()
