#!/usr/bin/env python3
"""evaluate the colour step after YOLO on the labelled simulator views.

  colour_eval.py prepare DS_DIR SEED...      water-model variants + YOLO proposals (cached)
  colour_eval.py evaluate DS_DIR METHOD SEED...   confusion tables for a colour method

Variants per render: 400x300 (ci) clear / pool (2 water draws) / turbid / dim, 800x600 pool.
Ground truth is used here only to label detections (evaluation), never by the classifier.
"""
import json, math, os, sys, time
from pathlib import Path
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
sys.path.insert(0, str(ROOT / 'src/object_detection_auv'))

VARIANTS = [('ci', 'clear', 0), ('ci', 'pool', 1), ('ci', 'pool', 2), ('ci', 'turbid', 1), ('ci', 'dim', 1),
            ('hd', 'pool', 3)]
SIZE = {'ci': (400, 300), 'hd': (800, 600)}
SHAPE_OF = lambda kind: 'Gate' if kind == 'gate' else ('Drum' if kind.endswith('drum') else 'Flare')
COLOUR_OF = lambda kind: None if kind == 'gate' else kind.split('_')[0]


def variant_name(v):
    return '%s_%s_%d' % v


def prepare(ds, seeds):
    from auv_autonomy.underwater_optics import sample_water, OpticalScene, WaterCamera
    from auv_autonomy.geometry import FRONT_OPTICAL, yaw_matrix
    from ultralytics import YOLO
    import torch
    torch.set_num_threads(2)
    model = YOLO(str(ROOT / 'src/object_detection_auv/object_detection/models3/shape3_from_best4.torchscript'),
                 task='detect')
    names = {int(i): n for i, n in model.names.items()}
    for seed in seeds:
        sdir = Path(ds) / ('s%d' % seed)
        labels = json.loads((sdir / ('labels_s%d.json' % seed)).read_text())
        scene = OpticalScene(labels['layout'])
        out_json = sdir / 'proposals.json'
        cache = json.loads(out_json.read_text()) if out_json.exists() else {}
        began = time.time()
        for n, rec in enumerate(labels['records']):
            render = cv2.imread(str(sdir / rec['image']))
            if render is None:
                continue
            for v in VARIANTS:
                key = rec['image'] + '|' + variant_name(v)
                path = sdir / 'var' / (Path(rec['image']).stem + '_' + variant_name(v) + '.png')
                if key in cache and path.exists():
                    continue
                res, profile, wseed = v
                w, h = SIZE[res]
                img = cv2.resize(render, (w, h), interpolation=cv2.INTER_AREA) if (w, h) != render.shape[1::-1] else render
                if profile != 'clear':
                    params = sample_water(seed * 1000 + wseed * 37 + n % 5, profile)
                    f = w / 2 / math.tan(labels['hfov'] / 2)
                    k = [[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]]
                    cam = WaterCamera(params, k, w, h, FRONT_OPTICAL, [.18, 0., 0.], seed=seed + n, name='front')
                    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                    for i in range(2):
                        out = cam.process(rgb, i * .05, yaw_matrix(rec['yaw']), np.array(rec['base']), scene,
                                          [0., 0., .05], [.2, 0., 0.])
                    img = cv2.cvtColor(out, cv2.COLOR_RGB2BGR)
                path.parent.mkdir(exist_ok=True)
                cv2.imwrite(str(path), img)
                result = model.predict(img, conf=.3, imgsz=640, device='cpu', verbose=False)[0]
                props = [{'shape': 'Gate' if 'gate' in names[int(b.cls[0])].lower() else
                          ('Drum' if 'drum' in names[int(b.cls[0])].lower() else 'Flare'),
                          'confidence': float(b.conf[0]), 'bbox': [float(x) for x in b.xyxy[0].tolist()]}
                         for b in result.boxes]
                keep = []
                for shape in ('Flare', 'Gate', 'Drum'):
                    idx = [i for i, p in enumerate(props) if p['shape'] == shape]
                    if idx:
                        boxes = [[props[i]['bbox'][0], props[i]['bbox'][1], props[i]['bbox'][2] - props[i]['bbox'][0],
                                  props[i]['bbox'][3] - props[i]['bbox'][1]] for i in idx]
                        sel = cv2.dnn.NMSBoxes(boxes, [props[i]['confidence'] for i in idx], .3, .45)
                        keep += [idx[int(k)] for k in np.asarray(sel).ravel()]
                cache[key] = [props[i] for i in keep]
            if n % 20 == 0:
                out_json.write_text(json.dumps(cache))
                print('seed', seed, n, len(labels['records']), '%.0f s' % (time.time() - began), flush=True)
        out_json.write_text(json.dumps(cache))
        print('seed', seed, 'prepared', len(cache), flush=True)


def gt_objects(labels, rec):
    """Every task object's ground-truth box in this view (800x600 px), clipped to the image,
    including objects only partly in view (the dataset labels keep only >= 50 % in view)."""
    import colour_dataset as cd
    objects = []
    for p in labels['layout']['props']:
        if p['kind'] == 'surfacing_square':
            continue
        box, depth = cd.project(cd.object_points(p), rec['base'], rec['yaw'])
        if box is None:
            continue
        inside = cd.inside_fraction(box)
        if inside <= 0.:
            continue
        clipped = [max(0., box[0]), max(0., box[1]), min(float(labels['width']), box[2]), min(float(labels['height']), box[3])]
        objects.append({'name': p['name'], 'kind': p['kind'], 'box': clipped, 'depth': depth, 'inside': inside})
    return objects


def gate_overlap(prop, objects, scale):
    """Detections on the gate are not colour-evaluated (its posts are striped)."""
    bx0, by0, bx1, by1 = prop['bbox']
    for o in objects:
        if o['kind'] != 'gate':
            continue
        gx0, gy0, gx1, gy1 = [c * scale for c in o['box']]
        ix, iy = max(0., min(bx1, gx1) - max(bx0, gx0)), max(0., min(by1, gy1) - max(by0, gy0))
        if ix * iy >= .3 * max(1e-6, (bx1 - bx0) * (by1 - by0)):
            return True
    return False


def occluded(obj, objects):
    x0, y0, x1, y1 = obj['box']
    area = max(1e-6, (x1 - x0) * (y1 - y0))
    for other in objects:
        if other is obj or other['kind'] == 'gate' or other['depth'] >= obj['depth']:
            continue
        a0, b0, a1, b1 = other['box']
        ix, iy = max(0., min(x1, a1) - max(x0, a0)), max(0., min(y1, b1) - max(y0, b0))
        if ix * iy / area >= .3:
            return True
    return False


def _explained(labels, rec, props, variant, min_conf):
    """(boxes within 8 px of a same-shape object of this pose, offsets of the boxes that have one)."""
    objs = [o for o in gt_objects(labels, rec) if o['inside'] > .9]
    close, offsets = 0, []
    for p in props:
        if p['confidence'] < min_conf:
            continue
        bx = [c * labels['width'] / SIZE[variant[:2]][0] for c in p['bbox']]
        pc = ((bx[0] + bx[2]) / 2, bx[3])
        d = [math.hypot(pc[0] - (o['box'][0] + o['box'][2]) / 2, pc[1] - o['box'][3])
             for o in objs if SHAPE_OF(o['kind']) == p['shape']]
        if d:
            offsets.append(min(d))
            close += min(d) <= 8.
    return close, offsets


def stale_views(labels, cache, sdir=None, variant='ci_clear_0', min_conf=.5):
    """Renders whose picture does not match their pose label. The generator occasionally saved
    the PREVIOUS pose's picture (seen as a render identical to the one before it, followed by a
    few renders one pose late). Decided from geometry and pixels only, never from colour:
    * a render identical to the previous one (mean |difference| < 0.5 grey levels) while the pose
      changed starts a lag; the following renders stay flagged until one has a confident YOLO box
      (clear variant) within 8 px of an object of its OWN pose;
    * any render whose confident boxes are explained better by the previous pose than by its own;
    * >= 2 confident boxes with a same-shape object of the pose, none within 8 px and their median
      offset > 20 px (800x600)."""
    stale, lag, previous, prev_image = set(), False, None, None
    for rec in labels['records']:
        props = cache.get(rec['image'] + '|' + variant, [])
        close, offsets = _explained(labels, rec, props, variant, min_conf)
        image = None
        if sdir is not None:
            image = cv2.imread(str(Path(sdir) / rec['image']), cv2.IMREAD_GRAYSCALE)
        if image is not None and prev_image is not None and \
                float(np.abs(image.astype(np.float32) - prev_image).mean()) < .5:
            lag = True
        if lag and close > 0:
            lag = False
        bad = lag
        if previous is not None and props:
            close_prev, _ = _explained(labels, previous, props, variant, min_conf)
            bad |= close_prev > close
        if len(offsets) >= 2 and min(offsets) > 8. and float(np.median(offsets)) > 20.:
            bad = True
        if bad:
            stale.add(rec['image'])
        previous = rec
        prev_image = None if image is None else image.astype(np.float32)
    return stale


def near_object(prop, objects, scale):
    """Kind of a same-shape object whose box centre is within 0.6 box widths of an unmatched box
    (a loose box on a real object, typically a far drum a few pixels tall), else None."""
    bx0, by0, bx1, by1 = prop['bbox']
    best = None
    for o in objects:
        if SHAPE_OF(o['kind']) != prop['shape']:
            continue
        gx0, gy0, gx1, gy1 = [c * scale for c in o['box']]
        d = math.hypot((bx0 + bx1 - gx0 - gx1) / 2, (by0 + by1 - gy0 - gy1) / 2) / max(4., bx1 - bx0)
        if d < .6 and (best is None or d < best[0]):
            best = (d, o['kind'])
    return None if best is None else best[1]


def match(prop, objects, scale):
    """Ground-truth object a YOLO box belongs to (same shape), None, or 'ambiguous'."""
    bx0, by0, bx1, by1 = prop['bbox']
    hits = []
    for obj in objects:
        if SHAPE_OF(obj['kind']) != prop['shape']:
            continue
        gx0, gy0, gx1, gy1 = [c * scale for c in obj['box']]
        if prop['shape'] == 'Flare':
            cx, gcx = (bx0 + bx1) / 2, (gx0 + gx1) / 2
            tol = max(6. * scale * 2, .6 * max(bx1 - bx0, gx1 - gx0))
            overlap = max(0., min(by1, gy1) - max(by0, gy0)) / max(1., min(by1 - by0, gy1 - gy0))
            if abs(cx - gcx) <= tol and overlap >= .5:
                hits.append((abs(cx - gcx), obj))
        else:
            ix, iy = max(0., min(bx1, gx1) - max(bx0, gx0)), max(0., min(by1, gy1) - max(by0, gy0))
            inter = ix * iy
            iou = inter / max(1e-6, (bx1 - bx0) * (by1 - by0) + (gx1 - gx0) * (gy1 - gy0) - inter)
            if iou >= .3:
                hits.append((1. - iou, obj))
    if not hits:
        return None
    hits.sort(key=lambda h: h[0])
    if prop['shape'] == 'Flare':
        # A box more than twice as tall or less than half as tall as the flare it is nearest to
        # (e.g. a box on a near flare with a far one behind it) is not clearly that flare's box.
        gy0, gy1 = hits[0][1]['box'][1] * scale, hits[0][1]['box'][3] * scale
        ratio = (by1 - by0) / max(1., gy1 - gy0)
        if ratio > 2. or ratio < .5:
            return 'ambiguous'
    if len(hits) > 1 and hits[1][0] - hits[0][0] < (4. if prop['shape'] == 'Flare' else .15):
        return 'ambiguous'
    return hits[0][1]


def load_method(name):
    """A callable (bgr_image, bbox, shape) -> colour string for the named method."""
    if name == 'current':
        from object_detection.colour import ColourClassifier, gray_world
        share = ROOT / 'src/object_detection_auv/object_detection'
        config = dict(json.loads((share / 'config/colour.json').read_text()), thin_flare_evidence=True,
                      white_balance='gray_world')
        clf = ColourClassifier(config)
        state = {}

        def run(image, bbox, shape):
            key = id(image)
            if state.get('key') != key:
                state['key'], state['balanced'] = key, gray_world(image, config.get('white_balance_limits', (.6, 3.)))[0]
            return clf.classify(state['balanced'], bbox, shape).colour
        return run
    if name == 'water' or name.startswith('water:'):
        # the production path: ColourClassifier(method water_contrast) on the RAW frame
        from object_detection.colour import ColourClassifier
        config = {'method': 'water_contrast'}
        if name.startswith('water:'):
            config['model_path'] = name[6:]
        clf = ColourClassifier(config)
        return lambda image, bbox, shape: clf.classify(image, bbox, shape).colour
    if name.startswith('module:'):
        import importlib
        mod_name, _, attr = name[7:].partition(':')
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        return getattr(importlib.import_module(mod_name), attr or 'make')()
    raise ValueError(name)


def evaluate(ds, method, seeds, rows_out=None):
    classify = load_method(method)
    rows = []
    for seed in seeds:
        sdir = Path(ds) / ('s%d' % seed)
        labels = json.loads((sdir / ('labels_s%d.json' % seed)).read_text())
        cache = json.loads((sdir / 'proposals.json').read_text())
        stale = stale_views(labels, cache, sdir)
        print('seed %d: %d of %d views skipped (picture does not match the pose label): %s' % (
            seed, len(stale), len(labels['records']), ' '.join(sorted(stale))), file=sys.stderr)
        for rec in labels['records']:
            if rec['image'] in stale:
                continue
            objects = gt_objects(labels, rec)
            for v in VARIANTS:
                key = rec['image'] + '|' + variant_name(v)
                if key not in cache:
                    continue
                if os.environ.get('PROFILES') and v[1] not in os.environ['PROFILES'].split(','):
                    continue
                image = cv2.imread(str(sdir / 'var' / (Path(rec['image']).stem + '_' + variant_name(v) + '.png')))
                scale = SIZE[v[0]][0] / labels['width']
                for prop in cache[key]:
                    if gate_overlap(prop, objects, scale):
                        continue
                    obj = match(prop, objects, scale)
                    if obj == 'ambiguous':
                        continue
                    truth = 'background' if obj is None else (None if obj['kind'] == 'gate' else
                                                              ('occluded' if occluded(obj, objects) else obj['kind']))
                    if truth in (None, 'occluded'):
                        continue
                    if prop['shape'] == 'Gate':
                        continue
                    colour = classify(image, prop['bbox'], prop['shape'])
                    rows.append({'seed': seed, 'image': rec['image'], 'variant': variant_name(v), 'res': v[0],
                                 'profile': v[1], 'shape': prop['shape'], 'truth': truth,
                                 'distance': None if obj is None else round(obj['depth'], 2),
                                 'conf': round(prop['confidence'], 3), 'bbox': [round(c, 1) for c in prop['bbox']],
                                 'pred': colour, 'near': near_object(prop, objects, scale) if obj is None else None})
    if rows_out:
        Path(rows_out).write_text(json.dumps(rows))
    return rows


def report(rows, title=''):
    lines = ['## ' + title] if title else []
    real = [r for r in rows if r['truth'] != 'background']
    def summary(sub):
        n = len(sub)
        right = sum(1 for r in sub if r['pred'] == COLOUR_OF(r['truth']))
        unknown = sum(1 for r in sub if r['pred'] in ('unknown', 'multicolour'))
        wrong = n - right - unknown
        return n, right, unknown, wrong
    def fmt(label, sub):
        n, right, unknown, wrong = summary(sub)
        if not n:
            return '%-28s      0' % label
        dec = right + wrong
        return '%-28s %6d  correct %5.1f%%  unknown %5.1f%%  WRONG %5.2f%% (%d)  wrong-of-decided %5.2f%%' % (
            label, n, 100 * right / n, 100 * unknown / n, 100 * wrong / n, wrong, 100 * wrong / max(1, dec))
    lines.append(fmt('all objects', real))
    lines.append(fmt('objects in water (no clear)', [r for r in real if r['profile'] != 'clear']))
    water = [r for r in real if r['profile'] != 'clear']
    for kind in sorted({r['truth'] for r in real}):
        lines.append(fmt('  ' + kind + ' (water)', [r for r in water if r['truth'] == kind]))
    for lo, hi in ((0, 2), (2, 4), (4, 6), (6, 99)):
        lines.append(fmt('  distance %g-%g m (water)' % (lo, hi), [r for r in water if lo <= r['distance'] < hi]))
    for prof in ('clear', 'pool', 'turbid', 'dim'):
        lines.append(fmt('  water %s (400x300)' % prof, [r for r in real if r['profile'] == prof and r['res'] == 'ci']))
    lines.append(fmt('  800x600 pool', [r for r in real if r['res'] == 'hd']))
    confusions = {}
    for r in real:
        c = COLOUR_OF(r['truth'])
        if r['pred'] not in (c, 'unknown', 'multicolour'):
            confusions[(r['truth'], r['pred'])] = confusions.get((r['truth'], r['pred']), 0) + 1
    lines.append('  confusions: ' + (', '.join('%s->%s %d' % (a, b, n) for (a, b), n in sorted(confusions.items()))
                                      or 'none'))
    water_conf = {}
    for r in real:
        c = COLOUR_OF(r['truth'])
        if r['profile'] != 'clear' and r['pred'] not in (c, 'unknown', 'multicolour'):
            water_conf[(r['truth'], r['pred'])] = water_conf.get((r['truth'], r['pred']), 0) + 1
    lines.append('  confusions in water: ' + (', '.join('%s->%s %d' % (a, b, n) for (a, b), n in sorted(water_conf.items()))
                                               or 'none'))
    bg = [r for r in rows if r['truth'] == 'background' and not r.get('near')]
    coloured = [r for r in bg if r['pred'] not in ('unknown', 'multicolour')]
    lines.append('  boxes on no task object: %d, given a colour: %d (%s)' % (
        len(bg), len(coloured), ', '.join('%s %s %s' % (r['shape'], r['pred'], r['profile']) for r in coloured[:12])))
    loose = [r for r in rows if r['truth'] == 'background' and r.get('near')]
    lc = [r for r in loose if r['pred'] not in ('unknown', 'multicolour')]
    lines.append('  loose boxes on a real object (IoU < 0.3, centre within 0.6 widths): %d, given a colour: %d, '
                 'of which the object\'s own colour: %d' % (len(loose), len(lc), sum(1 for r in lc if r['pred'] == COLOUR_OF(r['near']))))
    return '\n'.join(lines)


if __name__ == '__main__':
    stage, ds = sys.argv[1], sys.argv[2]
    if stage == 'prepare':
        prepare(ds, [int(s) for s in sys.argv[3:]])
    else:
        method, seeds = sys.argv[3], [int(s) for s in sys.argv[4:]]
        rows = evaluate(ds, method, seeds, rows_out=os.environ.get('ROWS_OUT'))
        print(report(rows, '%s on seeds %s' % (method, seeds)))
