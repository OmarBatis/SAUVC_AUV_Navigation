#!/usr/bin/env python3
"""cut a small set of held-out labelled detections (crop + box) as unit-test fixtures.
usage: colour_fixtures.py DS OUT_DIR SEED... (writes OUT_DIR/index.json + PNG crops)"""
import json, random, sys
from pathlib import Path
import cv2
sys.path.insert(0, str(Path(__file__).resolve().parent))
import colour_fit as cf

ds, out, seeds = sys.argv[1], Path(sys.argv[2]), [int(s) for s in sys.argv[3:]]
out.mkdir(parents=True, exist_ok=True)
import colour_eval as ce
rows = [r for r in cf.load(ds, seeds) if r['ev'] and not r['ev']['weak']]
labels = {s: json.loads(Path('%s/s%d/labels_s%d.json' % (ds, s, s)).read_text()) for s in seeds}
records = {s: {rec['image']: rec for rec in labels[s]['records']} for s in seeds}


def on_real_object(r):
    """A 'background' box that lies on a real object of its shape (loose box, IoU < 0.3)."""
    lab = labels[r['seed']]
    objects = ce.gt_objects(lab, records[r['seed']][r['image']])
    return ce.near_object({'bbox': r['bbox'], 'shape': r['shape']}, objects, ce.SIZE[r['res']][0] / lab['width']) is not None


rows = [r for r in rows if r['truth'] != 'background' or not on_real_object(r)]
random.seed(7)
index = []
def spread(pool, n):
    random.shuffle(pool)
    pool.sort(key=lambda r: (r['distance'] or 0) // 2)     # spread over distance: near / mid / far
    return pool[::max(1, len(pool) // n)][:n]


for truth in ('red_flare', 'yellow_flare', 'blue_flare', 'orange_flare', 'red_drum', 'blue_drum', 'background'):
    picks = spread([r for r in rows if r['truth'] == truth and r['profile'] != 'clear'], 6) + \
        spread([r for r in rows if r['truth'] == truth and r['profile'] == 'clear'], 2)
    for i, r in enumerate(picks):
        img = cv2.imread('%s/s%d/var/%s_%s.png' % (ds, r['seed'], r['image'][:-4], r['variant']))
        x0, y0, x1, y1 = r['bbox']
        h, w = img.shape[:2]
        mx, my = max(8, int(1.2 * (x1 - x0))), max(4, int(.1 * (y1 - y0)))
        a0, b0 = max(0, int(x0) - mx), max(0, int(y0) - my)
        a1, b1 = min(w, int(x1) + mx + 1), min(h, int(y1) + my + 1)
        crop = img[b0:b1, a0:a1]
        name = '%s_%d.png' % (truth, i)
        cv2.imwrite(str(out / name), crop)
        # The classifier reads the box and bands beside it, and the frame height (size features):
        # the test pastes the crop back at `offset` into a frame of `frame_size`.
        index.append({'image': name, 'frame_size': [w, h], 'offset': [a0, b0], 'bbox': [x0, y0, x1, y1],
                      'shape': r['shape'], 'truth': truth, 'distance_m': r['distance'], 'water': r['profile'],
                      'resolution': r['res'], 'source': '%s seed %d %s' % (r['image'], r['seed'], r['variant'])})
(out / 'index.json').write_text(json.dumps(index, indent=1))
print(len(index), 'fixtures')
