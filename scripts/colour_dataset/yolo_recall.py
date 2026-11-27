#!/usr/bin/env python3
"""how often YOLO (shape3_from_best4) boxes each task object in the labelled colour views.
An object counts when it is >= 90 % inside the image, not occluded by a nearer prop and at least
MIN_PX tall in the variant image. usage: yolo_recall.py DS SEED..."""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import colour_eval as ce

MIN_PX = 10.
ds, seeds = sys.argv[1], [int(s) for s in sys.argv[2:]]
tally = {}


def add(key, hit):
    t = tally.setdefault(key, [0, 0])
    t[0] += 1
    t[1] += hit


for seed in seeds:
    sdir = Path(ds) / ('s%d' % seed)
    labels = json.loads((sdir / ('labels_s%d.json' % seed)).read_text())
    cache = json.loads((sdir / 'proposals.json').read_text())
    for rec in labels['records']:
        objects = ce.gt_objects(labels, rec)
        for v in ce.VARIANTS:
            key = rec['image'] + '|' + ce.variant_name(v)
            if key not in cache:
                continue
            scale = ce.SIZE[v[0]][0] / labels['width']
            found = set()
            for prop in cache[key]:
                obj = ce.match(prop, objects, scale)
                if isinstance(obj, dict):
                    found.add(obj['name'])
            for obj in objects:
                if obj['kind'] == 'gate' or obj['inside'] < .9 or ce.occluded(obj, objects):
                    continue
                if (obj['box'][3] - obj['box'][1]) * scale < MIN_PX:
                    continue
                hit = obj['name'] in found
                band = '0-2' if obj['depth'] < 2 else ('2-4' if obj['depth'] < 4 else ('4-6' if obj['depth'] < 6 else '6+'))
                add((obj['kind'], v[1]), hit)
                add((obj['kind'], 'water', band), hit) if v[1] != 'clear' else None
print('YOLO boxes per visible task object, seeds', seeds, '(>= 90 %% in view, not occluded, >= %d px tall)' % MIN_PX)
kinds = sorted({k[0] for k in tally})
print('%-14s' % 'object' + ''.join('%16s' % p for p in ('clear', 'pool', 'turbid', 'dim')))
for kind in kinds:
    cells = []
    for prof in ('clear', 'pool', 'turbid', 'dim'):
        n, hit = tally.get((kind, prof), (0, 0))
        cells.append('%16s' % ('%d/%d %3.0f%%' % (hit, n, 100. * hit / n) if n else '-'))
    print('%-14s' % kind + ''.join(cells))
print('in water by distance')
print('%-14s' % 'object' + ''.join('%16s' % b for b in ('0-2', '2-4', '4-6', '6+')))
for kind in kinds:
    cells = []
    for band in ('0-2', '2-4', '4-6', '6+'):
        n, hit = tally.get((kind, 'water', band), (0, 0))
        cells.append('%16s' % ('%d/%d %3.0f%%' % (hit, n, 100. * hit / n) if n else '-'))
    print('%-14s' % kind + ''.join(cells))
