#!/usr/bin/env python3
"""Redragon K552 (87 keys, US layout) panel: key map plus the Gazebo texture.

Keyboard frame: origin at the keyboard centre, x right, y down, z into the panel. Metres.
"""
import json
import math
import os
import random
import sys

U = 0.01905
CASE_W, CASE_H = 0.354, 0.123
PANEL_W, PANEL_H = 0.56, 0.30
MARKER = 0.02
MX, MY = CASE_W / 2 + 0.015, CASE_H / 2   # assumed: the rules only say "by the corners"
MARKER_CENTERS = [(-MX, -MY), (MX, -MY), (MX, MY), (-MX, MY)]  # ids 0..3

ROWS = [
    (0.00, [('esc', 1), (None, 1)] + [(f'f{i}', 1) for i in range(1, 5)] + [(None, .5)]
     + [(f'f{i}', 1) for i in range(5, 9)] + [(None, .5)] + [(f'f{i}', 1) for i in range(9, 13)]),
    (1.25, [(c, 1) for c in '`1234567890-='] + [('backspace', 2)]),
    (2.25, [('tab', 1.5)] + [(c, 1) for c in 'qwertyuiop[]'] + [('\\', 1.5)]),
    (3.25, [('caps', 1.75)] + [(c, 1) for c in "asdfghjkl;'"] + [('enter', 2.25)]),
    (4.25, [('lshift', 2.25)] + [(c, 1) for c in 'zxcvbnm,./'] + [('rshift', 2.75)]),
    (5.25, [('lctrl', 1.25), ('win', 1.25), ('lalt', 1.25), ('space', 6.25), ('ralt', 1.25),
            ('fn', 1.25), ('menu', 1.25), ('rctrl', 1.25)]),
]
EXTRA = [(15.25 + i, y, f'{n}{i}') for y, n in ((0, 'prt'), (1.25, 'ins'), (2.25, 'del')) for i in range(3)] \
    + [(16.25, 4.25, 'up')] + [(15.25 + i, 5.25, f'arrow{i}') for i in range(3)]


def place_markers(spread, seed):
    """Where the judges really stuck the markers: [(x, y, angle, id)], within spread of the usual spot.

    The rules only say "by the corners", so position, angle and numbers are all free.
    """
    if not spread:
        return [(x, y, 0.0, i) for i, (x, y) in enumerate(MARKER_CENTERS)]
    rng, out = random.Random(500 + seed), []
    ids = rng.sample(range(50), 4)
    for (x0, y0), i in zip(MARKER_CENTERS, ids):
        while True:
            x, y = x0 + rng.uniform(-spread, spread), y0 + rng.uniform(-spread, spread)
            if abs(x) > CASE_W / 2 + .016 or abs(y) > CASE_H / 2 + .016:   # not on top of the keyboard
                break
        out.append((x, y, math.radians(rng.uniform(-10, 10)), i))
    return out


def keys():
    """{label: (centre_x, centre_y, width, height)} in metres."""
    x0, y0 = -18.25 * U / 2, -6.25 * U / 2
    out = {}
    for y, row in ROWS:
        x = 0.0
        for label, w in row:
            if label:
                out[label] = (x0 + (x + w / 2) * U, y0 + (y + .5) * U, w * U, U)
            x += w
    for x, y, label in EXTRA:
        out[label] = (x0 + (x + .5) * U, y0 + (y + .5) * U, U, U)
    return out


def texture(path, markers, face, ppm=5000):
    """Draw the panel with its markers, and face: the keyboard alone, like a straight photo of it."""
    import cv2
    import numpy as np
    w, h = round(PANEL_W * ppm), round(PANEL_H * ppm)
    im = np.full((h, w, 3), 170, np.uint8)
    px = lambda x, y: (round(w / 2 + x * ppm), round(h / 2 + y * ppm))
    cv2.rectangle(im, px(-CASE_W / 2, -CASE_H / 2), px(CASE_W / 2, CASE_H / 2), (25, 25, 25), -1)
    for label, (x, y, kw, kh) in keys().items():
        cv2.rectangle(im, px(x - kw / 2 + .0015, y - kh / 2 + .0015),
                      px(x + kw / 2 - .0015, y + kh / 2 - .0015), (55, 55, 55), -1)
        if len(label) == 1:
            cv2.putText(im, label.upper(), px(x - .004, y + .004), 0, 1.4, (230, 230, 230), 3)
    (x0, y0), (x1, y1) = px(-CASE_W / 2, -CASE_H / 2), px(CASE_W / 2, CASE_H / 2)
    if os.path.exists('/photo.png'):        # SIM_PHOTO: a real keyboard instead of the drawn one
        im[y0:y1, x0:x1] = cv2.resize(cv2.imread('/photo.png'), (x1 - x0, y1 - y0), interpolation=cv2.INTER_CUBIC)
    cv2.imwrite(face, cv2.resize(im[y0:y1, x0:x1], (round(CASE_W*1000), round(CASE_H*1000)), interpolation=cv2.INTER_AREA))
    cv2.imwrite(os.path.join(os.path.dirname(face), 'face_turned.png'), cv2.rotate(im[y0:y1, x0:x1], cv2.ROTATE_90_CLOCKWISE))
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    m = round(MARKER * ppm)
    for x, y, angle, i in markers:
        sticker = cv2.copyMakeBorder(cv2.aruco.drawMarker(d, i, m), 18, 18, 18, 18, cv2.BORDER_CONSTANT, value=255)
        c, (cx, cy) = (len(sticker) - 1) / 2, px(x, y)
        turn = cv2.getRotationMatrix2D((c, c), -math.degrees(angle), 1)
        turn[:, 2] += cx - c, cy - c
        ink = cv2.warpAffine(sticker, turn, (w, h))
        where = cv2.warpAffine(np.full_like(sticker, 255), turn, (w, h)) > 127
        im[where] = ink[where][:, None]
    # Gazebo maps the texture's x axis to "up" on this panel, so turn the picture to match.
    cv2.imwrite(path, cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE))


if __name__ == '__main__':
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    spread = float(os.environ.get('SIM_MARKER_SPREAD_MM') or 0) / 1000
    texture(os.path.join(out, 'keyboard.png'), place_markers(spread, int(os.environ.get('SIM_SEED') or 1)),
            os.path.join(out, 'face.png'))
    # What the software is told. It never learns where the markers really are.
    json.dump({'case': [CASE_W, CASE_H], 'face': os.path.join(out, 'face.png'), 'keys': keys(), 'marker_size': MARKER, 'marker_centers': MARKER_CENTERS},
              open(os.path.join(out, 'keymap.json'), 'w'))
