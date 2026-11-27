"""Navigation-gate proposals from its painted posts alone (no learned detector).

Rulebook 2027.4.1: the gate is 150 cm wide and 150 cm tall with a red-and-black striped post on
the port side and a green-and-black striped post on the starboard side. The learned detector
(shape3_from_best4, trained on real pool footage) scores a real gate at ~0.9 but the simulated
gate in the dark, blue, grainy frames of the 50 m competition pool at ~0.01, so in simulation the
gate was never proposed and the vehicle could not find it.

The posts are found by contrast with the water BESIDE them, not by absolute colour (the water's
colour cast changes with range, depth, light and camera): in CIELab, each post column is darker
than the water next to it and differs in chroma - the red post redder (a* up), the green post
less blue (b* up) without turning red. Tall thin columns of each kind are paired like the gate
(similar heights, feet level, 0.35-1.3 post heights apart). A proposal only opens a box: the
localizer still needs both post colours and the structural PnP (geometry and reprojection
checks) before the gate exists for the mission.
"""
import cv2
import numpy as np

BACKGROUND_WIDTH = 25     # px at 400 px image width: window for the water beside a column (scales with width)
MIN_CHROMA = 10.          # |delta a*b*| for a pixel to differ from the water beside it
MIN_DARK = -18.           # delta L* of the black bands
RED_A = 10.               # median delta a* of a red post column
GREEN_MAX_A, GREEN_B = 5., 6.   # green post: not redder, less blue than the water
# Hue of the painted pixels (circular mean, OpenCV 0-180): rejects look-alikes such as a yellow
# flare rod (~25, also 'less blue') or an orange one paired as the green post.
RED_HUES, GREEN_HUES = ((138., 180.), (0., 18.)), ((30., 100.),)   # blue rods sit at ~105-125


def _circular_hue(hues):
    angle = np.asarray(hues, np.float64) * (np.pi / 90.)
    return float(np.degrees(np.arctan2(np.sin(angle).mean(), np.cos(angle).mean())) / 2. % 180.)


def _in(hue, windows):
    return any(low <= hue <= high for low, high in windows)


def _columns(structure, min_height, border):
    h_img, w_img = structure.shape
    bridge = max(7, h_img // 25)            # bridge the black bands of a striped post
    closed = cv2.morphologyEx(structure, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (1, bridge)))
    opened = cv2.morphologyEx(closed, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (1, max(5, bridge // 2))))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(opened, connectivity=8)
    out = []
    for i in range(1, count):
        x, y, w, h, area = (int(v) for v in stats[i])
        if h < min_height or h < 4 * w or area < .3 * h:
            continue
        if x <= border or y <= border or x + w >= w_img - border or y + h >= h_img - border:
            continue                            # cut by the image border: no complete gate (localizer rule)
        out.append((i, x, y, w, h, labels))
    return out


def _water_beside(lab):
    """Mean of a horizontal window around each pixel, as wide as 1/16 of the image (>= 25 px), so
    a post covers a small part of it at any resolution; edges replicated (a mirrored edge copies a
    post near it into the margin, and the merged column then looks cut by the image border)."""
    width = max(BACKGROUND_WIDTH, (lab.shape[1] // 16) | 1)
    return cv2.blur(lab, (width, 1), borderType=cv2.BORDER_REPLICATE)


def colour_gate_proposals(image, min_height=14, border=3, max_boxes=2):
    """[{'bbox': [x0, y0, x1, y1], 'confidence': c}] for red/green post pairs that look like the
    gate: similar heights, feet level, separation 0.35-1.3 post heights (the opening is as wide
    as the gate is tall; oblique views shorten it). Best pairs first."""
    if image is None or image.ndim != 3 or image.shape[0] < 2 * min_height:
        return []
    smooth = cv2.medianBlur(image, 3)
    lab = cv2.cvtColor(smooth, cv2.COLOR_BGR2LAB).astype(np.float32)
    hue = cv2.cvtColor(smooth, cv2.COLOR_BGR2HSV)[:, :, 0]
    delta = lab - _water_beside(lab)
    chroma = np.hypot(delta[:, :, 1], delta[:, :, 2])
    structure = ((chroma > MIN_CHROMA) | (delta[:, :, 0] < MIN_DARK)).astype(np.uint8) * 255
    posts = {'red': [], 'green': []}
    for i, x, y, w, h, labels in _columns(structure, min_height, border):
        painted = (labels[y:y + h, x:x + w] == i) & (chroma[y:y + h, x:x + w] > MIN_CHROMA)
        d = delta[y:y + h, x:x + w][painted]
        if len(d) < max(6, h // 6):
            continue                            # a dark column without paint (shadow, seam)
        da, db = float(np.median(d[:, 1])), float(np.median(d[:, 2]))
        tint = _circular_hue(hue[y:y + h, x:x + w][painted])
        post = {'x': x + w / 2., 'top': float(y), 'bottom': float(y + h), 'height': float(h)}
        if da > RED_A and _in(tint, RED_HUES):
            posts['red'].append(post)
        elif da < GREEN_MAX_A and db > GREEN_B and _in(tint, GREEN_HUES):
            posts['green'].append(post)
    pairs = []
    h_img, w_img = image.shape[:2]
    for r in posts['red']:
        for g in posts['green']:
            tall = max(r['height'], g['height'])
            height_mismatch = abs(r['height'] - g['height']) / tall
            feet = abs(r['bottom'] - g['bottom']) / tall
            separation = abs(g['x'] - r['x']) / tall
            if height_mismatch > .35 or feet > .25 or not .35 <= separation <= 1.3:
                continue
            # port (red) on the left when approaching from the starting side; the other order is
            # the gate seen from behind - still a gate, slightly less likely to be the one wanted
            cost = height_mismatch + feet + abs(separation - 1.) * .3 + (0. if r['x'] < g['x'] else .1)
            x0 = min(r['x'], g['x']) - .07 * tall
            x1 = max(r['x'], g['x']) + .07 * tall
            y0 = min(r['top'], g['top']) - .05 * tall
            y1 = max(r['bottom'], g['bottom']) + .05 * tall
            # inside the frame by `border` px: the localizer drops boxes touching the image edge
            # (the posts themselves were checked to be inside)
            pairs.append((cost, [max(float(border), x0), max(float(border), y0),
                                 min(w_img - 1. - border, x1), min(h_img - 1. - border, y1)]))
    pairs.sort(key=lambda p: p[0])
    return [{'bbox': box, 'confidence': float(np.clip(.6 - cost * .5, .31, .6))} for cost, box in pairs[:max_boxes]]
