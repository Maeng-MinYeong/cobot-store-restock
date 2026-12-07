from pathlib import Path

import numpy as np
import pytest

from store_robot.home_roi import (COLORS, INDETERMINATE, NO_ITEM, HomeRois, HomeWindow, draw_boxes,
                                  in_boxes, next_relocation, status)
from store_robot.logic import BOXES, EMPTY, MISPLACED, OK

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'home_rois.yaml'
CENTERS = [(0, (444.5, 374)), (5, (146.25, 381)), (7, (440.75, 140.75)), (9, (156.25, 143))]


def test_real_home_centers_and_gaps():
    rois = HomeRois.load(CONFIG)
    rects = rois.pixels(640, 480)
    centers = CENTERS + [(1, (304, 142)), (8, (146, 231)), (2, (553, 374))]
    seen = in_boxes(rects, centers)
    assert seen == dict(zip(BOXES, [[0], [5], [7], [9]]))
    assert in_boxes(rois.pixels(1280, 960), [(i, (2*x, 2*y)) for i, (x, y) in centers]) == seen
    with pytest.raises(ValueError):
        rois.pixels(1280, 720)
    with pytest.raises(ValueError, match='겹침'):
        HomeRois({'image_size': [640, 480], 'boxes': {**rects, 'BOX1': rects['BOX2']}})


def test_three_distinct_frames_and_visible_debug_use_same_boxes():
    rects = HomeRois.load(CONFIG).pixels(640, 480)
    centers = [(3, CENTERS[0][1]), (7, CENTERS[2][1]), (9, CENTERS[3][1])]
    seen = in_boxes(rects, centers)
    window = HomeWindow()
    for stamp in (0, 1, 100_000_000):
        assert set(window.add(stamp, seen).values()) == {INDETERMINATE}
    layout = window.add(200_000_000, seen)
    assert list(layout.values()) == [3, NO_ITEM, 7, 9]
    assert next_relocation(layout, None) == ('BOX1', 'BOX2', 3)
    img = np.zeros((480, 640, 3), np.uint8)
    draw_boxes(img, rects, seen, layout, centers)
    for box, expected in zip(BOXES, [MISPLACED, EMPTY, OK, OK]):
        x, y, _, _ = rects[box]
        assert status(box, layout[box]) == expected
        assert tuple(img[y, x]) == COLORS[expected]
    assert window.add(290_000_000, {**seen, 'BOX1': []})['BOX1'] == INDETERMINATE
    assert set(window.add(990_000_000, seen).values()) == {INDETERMINATE}


def test_ambiguous_or_duplicate_ids():
    w = HomeWindow()
    seen = dict(zip(BOXES, [[1, 2], [4], [4], []]))
    for t in range(3):
        result = w.add(t*100_000_000, seen)
    assert list(result.values()) == [INDETERMINATE, INDETERMINATE, INDETERMINATE, NO_ITEM]
