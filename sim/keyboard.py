#!/usr/bin/env python3
"""Redragon K552 (87 keys, US layout) panel: key map plus the Gazebo texture.

Keyboard frame: origin at the keyboard centre, x right, y down, z into the panel. Metres.
"""
import json
import os
import sys

U = 0.01905
CASE_W, CASE_H = 0.354, 0.123
PANEL_W, PANEL_H = 0.46, 0.18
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
    return out


def texture(path, ppm=5000):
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
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    m = round(MARKER * ppm)
    for i, (x, y) in enumerate(MARKER_CENTERS):
        cx, cy = px(x, y)
        q = m // 2 + 18
        cv2.rectangle(im, (cx - q, cy - q), (cx + q, cy + q), (255, 255, 255), -1)
        im[cy - m // 2:cy - m // 2 + m, cx - m // 2:cx - m // 2 + m] = \
            cv2.aruco.drawMarker(d, i, m)[:, :, None]
    # Gazebo maps the texture's x axis to "up" on this panel, so turn the picture to match.
    cv2.imwrite(path, cv2.rotate(im, cv2.ROTATE_90_CLOCKWISE))


if __name__ == '__main__':
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    texture(os.path.join(out, 'keyboard.png'))
    json.dump({'keys': keys(), 'marker_size': MARKER, 'marker_centers': MARKER_CENTERS},
              open(os.path.join(out, 'keymap.json'), 'w'))
