#!/usr/bin/env python3
"""golf-ball rod colour (task_perception.golf_balls) on the labelled views.
A detected ball is matched to the thin flare whose top projects within max(6 px, 2 r) of it.
usage: rod_colour_eval.py DS METHOD SEED...   METHOD: current | water"""
import json, math, os, sys
from pathlib import Path
import numpy as np
import cv2
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/auv_autonomy'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/object_detection_auv'))
import colour_eval as ce
import colour_dataset as cd
from auv_autonomy import task_perception as tp
from object_detection.colour import gray_world

ds, method, seeds = sys.argv[1], sys.argv[2], [int(s) for s in sys.argv[3:]]


class Cam:
    def __init__(self, w, h):
        f = w / 2 / math.tan(cd.HFOV / 2)
        self.width, self.height, self.fx, self.fy, self.cx, self.cy = w, h, f, f, w / 2, h / 2
        self.k = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.]])

    def rays(self, pixels):
        p = np.asarray(pixels, float)
        return np.stack([(p[:, 0] - self.cx) / self.fx, (p[:, 1] - self.cy) / self.fy, np.ones(len(p))], 1)


MODEL = None
if method.startswith('water:'):
    from object_detection.colour import WaterColourModel
    MODEL = WaterColourModel(method[6:])
rows = []
for seed in seeds:
    sdir = Path(ds) / ('s%d' % seed)
    labels = json.loads((sdir / ('labels_s%d.json' % seed)).read_text())
    flares = [p for p in labels['layout']['props'] if p['kind'] in ('red_flare', 'yellow_flare', 'blue_flare')]
    for rec in labels['records']:
        for v in ce.VARIANTS:
            if os.environ.get('PROFILES') and v[1] not in os.environ['PROFILES'].split(','):
                continue
            path = sdir / 'var' / (Path(rec['image']).stem + '_' + ce.variant_name(v) + '.png')
            if not path.exists():
                continue
            image = cv2.imread(str(path))
            w, h = ce.SIZE[v[0]]
            scale = w / labels['width']
            tops = []
            for p in flares:
                top = np.array([[p['x'], p['y'], p['z'] + p['height'] + .03]])
                box, depth = cd.project(np.vstack([top, top]), rec['base'], rec['yaw'])
                if box is not None:
                    tops.append((p['kind'], box[0] * scale, box[1] * scale, depth))
            if not tops:
                continue
            cam = Cam(w, h)
            if method == 'current':
                balls = tp.golf_balls(image, cam, camera_name='front', colour_image=gray_world(image)[0])
            else:
                balls = tp.golf_balls(image, cam, camera_name='front', colour_model=MODEL)
            for b in balls:
                u, vv = b.pixel
                near = [(math.hypot(u - x, vv - y), k, d) for k, x, y, d in tops]
                near.sort()
                if not near or near[0][0] > max(6., 2.5 * b.radius_px):
                    truth = 'none'
                    dist = None
                else:
                    truth, dist = near[0][1].split('_')[0], near[0][2]
                rows.append({'seed': seed, 'variant': ce.variant_name(v), 'profile': v[1], 'truth': truth,
                             'pred': b.flare_colour, 'distance': dist})
tot = {}
for r in rows:
    key = ('clear ' if r['profile'] == 'clear' else 'water ') + r['truth']
    t = tot.setdefault(key, {'n': 0, 'right': 0, 'unknown': 0, 'wrong': 0, 'wrong_as': {}})
    t['n'] += 1
    if r['pred'] == 'unknown':
        t['unknown'] += 1
    elif r['pred'] == r['truth']:
        t['right'] += 1
    else:
        t['wrong'] += 1
        t['wrong_as'][r['pred']] = t['wrong_as'].get(r['pred'], 0) + 1
print('rod colour, method', method, 'seeds', seeds)
for k, t in sorted(tot.items()):
    print('  %-13s balls %4d  right %4d  unknown %4d  WRONG %4d %s' % (k, t['n'], t['right'], t['unknown'], t['wrong'], t['wrong_as']))
