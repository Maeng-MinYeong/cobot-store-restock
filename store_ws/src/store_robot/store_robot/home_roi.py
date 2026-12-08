"""HOME 컬러 영상에서 디버그 표시와 순찰이 함께 사용하는 BOX 관측."""
from collections import deque

import cv2
import numpy as np
import yaml

from store_robot.logic import BOXES, EMPTY, MISPLACED, OK, UNKNOWN, box_of, case_ids, home_slot, product_of

NO_ITEM, INDETERMINATE = -1, -2
SHELF_CONFIRM_S = 3
COLORS = {EMPTY: (0, 210, 255), OK: (55, 205, 80), MISPLACED: (45, 50, 245), UNKNOWN: (160, 160, 160)}
LABELS = {EMPTY: 'EMPTY', OK: 'OK', MISPLACED: 'MOVE', UNKNOWN: 'CHECK'}


def status(box, mid):
    if mid == NO_ITEM:
        return EMPTY
    if product_of(mid) < 0:
        return UNKNOWN
    return OK if box_of(product_of(mid)) == box else MISPLACED


class HomeRois:
    def __init__(self, cfg):
        self.width, self.height = cfg['image_size']
        self.rects = cfg['boxes']
        self.drop = cfg.get('drop')
        if set(self.rects) != set(BOXES) or min(self.width, self.height) <= 0:
            raise ValueError('HOME ROI 이미지 크기 또는 BOX 이름 오류')
        rects = dict(self.rects)
        if self.drop is not None:
            rects['DROP'] = self.drop
        for box, (x0, y0, x1, y1) in rects.items():
            if not (0 <= x0 < x1 <= self.width and 0 <= y0 < y1 <= self.height):
                raise ValueError(f'{box} ROI 범위 오류')
        for box, (x0, y0, x1, y1) in self.rects.items():
            for other, (a, b, c, d) in self.rects.items():
                if other != box and x0 < c and a < x1 and y0 < d and b < y1:
                    raise ValueError(f'{box}와 {other} ROI 겹침')

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            return cls(yaml.safe_load(f))

    def _scale(self, width, height):
        if width * self.height != height * self.width:
            raise ValueError('ROI 기준 화면과 영상의 종횡비가 다름')
        return width / self.width

    def pixels(self, width, height):
        scale = self._scale(width, height)
        return {box: tuple(round(v * scale) for v in self.rects[box]) for box in BOXES}

    def drop_pixels(self, width, height):
        if self.drop is None:
            raise ValueError('DROP ROI 설정 없음')
        scale = self._scale(width, height)
        return tuple(round(v * scale) for v in self.drop)


def contains(rect, center):
    x0, y0, x1, y1 = rect
    x, y = center
    return x0 <= x < x1 and y0 <= y < y1


def in_boxes(rects, centers):
    seen = {box: [] for box in BOXES}
    for mid, center in centers:
        for box, rect in rects.items():
            if contains(rect, center):
                seen[box].append(mid)
                break
    return seen


def draw_drop(image, rect, marker_ids):
    x0, y0, x1, y1 = rect
    color = COLORS[OK if len(marker_ids) == 1 else UNKNOWN if marker_ids else EMPTY]
    cv2.rectangle(image, (x0, y0), (x1 - 1, y1 - 1), color, 2)
    ids = ','.join(str(mid) for mid in marker_ids)
    label = f'DROP  ID {ids}' if ids else 'DROP  EMPTY'
    pos = (x0, max(17, y0 - 6))
    cv2.putText(image, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .55, (20, 20, 20), 3, cv2.LINE_AA)
    cv2.putText(image, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .55, color, 1, cv2.LINE_AA)


class HomeWindow:
    def __init__(self):
        self.samples = deque(maxlen=3)

    def add(self, stamp_ns, seen):
        if self.samples and (stamp_ns <= self.samples[-1][0] or stamp_ns - self.samples[-1][0] > 500_000_000):
            self.samples.clear()
        if not self.samples or stamp_ns - self.samples[-1][0] >= 90_000_000:
            self.samples.append((stamp_ns, seen))
        result = dict.fromkeys(BOXES, INDETERMINATE)
        if len(self.samples) < 3:
            return result
        for box in BOXES:
            # 경계를 통과하거나 가려지는 물건을 빈 칸으로 판정하지 않는다.
            observations = [tuple(frame[box]) for _, frame in self.samples] + [tuple(seen[box])]
            if all(ids == observations[0] for ids in observations):
                ids = observations[0]
                if not ids:
                    result[box] = NO_ITEM
                elif len(ids) == 1:
                    result[box] = ids[0]
        # 같은 ID가 두 위치에 있으면 어느 것도 집지 않는다.
        repeated = {mid for mid in result.values() if mid >= 0 and list(result.values()).count(mid) > 1}
        return {box: INDETERMINATE if mid in repeated else mid for box, mid in result.items()}


def draw_boxes(image, rects, seen, layout, centers):
    for index, box in enumerate(BOXES):
        x0, y0, x1, y1 = rects[box]
        mid = layout[box]
        state = status(box, mid)
        color = COLORS[state]
        cv2.rectangle(image, (x0, y0), (x1 - 1, y1 - 1), color, 2)
        expected = sorted(case_ids(index))
        ids = ','.join(str(i) for i in sorted(seen[box])) or '-'
        detail = LABELS[state] if state != MISPLACED else f'MOVE > {box_of(product_of(mid))}'
        for row, text in enumerate((f'{box}  expect {expected[0]}-{expected[-1]}', f'ID {ids}  {detail}')):
            pos = (x0 + 5, y0 + 17 + row * 16)
            cv2.putText(image, text, pos, cv2.FONT_HERSHEY_SIMPLEX, .44, (20, 20, 20), 3, cv2.LINE_AA)
            cv2.putText(image, text, pos, cv2.FONT_HERSHEY_SIMPLEX, .44, color, 1, cv2.LINE_AA)
    for mid, center in centers:
        point = tuple(np.rint(center).astype(int))
        cv2.drawMarker(image, point, (255, 255, 0), cv2.MARKER_CROSS, 10, 2)
        cv2.putText(image, str(mid), (point[0] + 6, point[1] + 13), cv2.FONT_HERSHEY_SIMPLEX,
                    .45, (255, 255, 0), 1, cv2.LINE_AA)


class ShelfWatch:
    """새 HOME 영상에서 같은 칸과 마커가 연속 확인된 시간."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.last = None
        self.since = {}

    def update(self, layout, stamp):
        if self.last is not None and stamp <= self.last:
            return
        if self.last is None or stamp - self.last > 500_000_000:
            self.since.clear()
        self.last = stamp
        self.since = {(box, mid): self.since.get((box, mid), stamp)
                      for box, mid in layout.items() if status(box, mid) in (EMPTY, MISPLACED)}

    def ready(self):
        return {key for key, start in self.since.items()
                if self.last - start >= SHELF_CONFIRM_S * 1_000_000_000}


def next_relocation(layout, staged, eligible=None):
    """빈 목적지를 먼저 채우고, 닫힌 순환은 첫 물건 하나만 DROP에 보관한다."""
    if staged is not None:
        dst = box_of(product_of(staged))
        if layout[dst] == NO_ITEM:
            return 'DROP', dst, staged
    wrong = {box: box_of(product_of(mid)) for box, mid in layout.items()
             if status(box, mid) == MISPLACED and (eligible is None or (box, mid) in eligible)}
    for src, dst in wrong.items():
        if layout[dst] == NO_ITEM:
            return src, dst, layout[src]
    if staged is None:
        for start in BOXES:
            path = []
            src = start
            while src in wrong and src not in path:
                path.append(src)
                src = wrong[src]
            if src in path:
                return src, 'DROP', layout[src]
    return None


def next_shelf_task(layout, staged, eligible, refill_boxes):
    if INDETERMINATE in layout.values():
        return None
    move = next_relocation(layout, staged, eligible)
    if move or staged is not None:
        return move
    # 오배치 상품이 돌아갈 칸은 보충 상품으로 먼저 채우지 않는다.
    reserved = {box_of(product_of(mid)) for box, mid in layout.items() if status(box, mid) == MISPLACED}
    for i, box in enumerate(BOXES):
        if (box in refill_boxes and box not in reserved and layout[box] == NO_ITEM
                and (eligible is None or (box, NO_ITEM) in eligible)):
            return home_slot(i), box, None
    return None
