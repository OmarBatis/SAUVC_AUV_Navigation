#!/usr/bin/env python3
"""Colour evidence of the matched YOLO boxes, model fitting and leave-one-layout-out checks.
  colour_fit.py dump DS SEED...                 -> DS/ev_sSEED.json (object_detection.colour.water_evidence)
  colour_fit.py fit DS SEEDS OUT.json [clear]   fit a model on the layouts (comma-separated seeds);
                                                 'clear' also uses the bare renders (no-water model)
  colour_fit.py loso DS SEEDS                   each layout predicted by a model fitted on the others
  colour_fit.py run DS TRAIN_SEEDS TEST_SEEDS [P_MIN M_MAX SNR_MIN]"""
import json, sys
from pathlib import Path
import numpy as np
import cv2
sys.path.insert(0, str(Path(__file__).resolve().parent))
import colour_eval as ce
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/object_detection_auv'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from object_detection.colour import water_evidence as evidence, WaterColourModel
import fit_colour_model as fcm


def dump(ds, seed):
    sdir = Path(ds) / ('s%d' % seed)
    labels = json.loads((sdir / ('labels_s%d.json' % seed)).read_text())
    cache = json.loads((sdir / 'proposals.json').read_text())
    rows, gt = [], {}
    for rec in labels['records']:
        for v in ce.VARIANTS:
            key = rec['image'] + '|' + ce.variant_name(v)
            if key not in cache:
                continue
            image = None
            scale = ce.SIZE[v[0]][0] / labels['width']
            for prop in cache[key]:
                if prop['shape'] == 'Gate':
                    continue
                objects = gt.setdefault(rec['image'], ce.gt_objects(labels, rec))
                if ce.gate_overlap(prop, objects, scale):
                    continue
                obj = ce.match(prop, objects, scale)
                if obj == 'ambiguous':
                    continue
                truth = 'background' if obj is None else (None if obj['kind'] == 'gate' else
                                                          ('occluded' if ce.occluded(obj, objects) else obj['kind']))
                if truth in (None, 'occluded'):
                    continue
                if image is None:
                    image = cv2.imread(str(sdir / 'var' / (Path(rec['image']).stem + '_' + ce.variant_name(v) + '.png')))
                rows.append({'seed': seed, 'image': rec['image'], 'variant': ce.variant_name(v), 'res': v[0],
                             'profile': v[1], 'shape': prop['shape'], 'truth': truth,
                             'distance': None if obj is None else round(obj['depth'], 2),
                             'conf': round(prop['confidence'], 3), 'bbox': prop['bbox'],
                             'ev': evidence(image, prop['bbox'], prop['shape'])})
    (Path(ds) / ('ev_s%d.json' % seed)).write_text(json.dumps(rows))
    print(seed, len(rows), flush=True)


def label_of(row):
    return 'background' if row['truth'] == 'background' else row['truth'].split('_')[0]


def load(ds, seeds, drop_stale=True):
    """Evidence rows of the seeds, without views whose picture does not match their pose label
    (colour_eval.stale_views: geometry only)."""
    rows = []
    for s in seeds:
        part = json.loads((Path(ds) / ('ev_s%d.json' % s)).read_text())
        if drop_stale:
            sdir = Path(ds) / ('s%d' % s)
            stale = ce.stale_views(json.loads((sdir / ('labels_s%d.json' % s)).read_text()),
                                   json.loads((sdir / 'proposals.json').read_text()), sdir)
            part = [r for r in part if r['image'] not in stale]
        rows += part
    return rows


def samples_of(rows, include_clear=False):
    """Training samples. 'clear' (the Gazebo render without any water) is left out by default:
    a real underwater camera always sees the water's veil."""
    return [{'shape': r['shape'], 'label': label_of(r), 'x': r['ev']['x'], 'snr': r['ev']['snr']}
            for r in rows if r['ev'] and not r['ev']['weak'] and (include_clear or r['profile'] != 'clear')]


def fit(rows, provenance=''):
    return WaterColourModel(fcm.fit(samples_of(rows), provenance=provenance))


def predict(model, row, p_min=None, m_max=None, snr_min=None):
    d = model.decision
    if p_min is not None: d['min_posterior'] = p_min
    if m_max is not None: d['max_mahalanobis2'] = m_max
    if snr_min is not None: d['min_snr'] = snr_min
    ev = row['ev']
    if not ev or ev['weak'] or ev['snr'] < d['min_snr']:
        return 'unknown'
    image_h = 300. if row['res'] == 'ci' else 600.
    if row['shape'] == 'Flare' and (row['bbox'][3] - row['bbox'][1]) < d.get('min_flare_height_fraction', 0.) * image_h:
        return 'unknown'
    if row['shape'] == 'Flare' and ev.get('black_rows', 0.) > d.get('max_black_rows', 1.):
        return 'unknown'
    post, m2 = model.posteriors(ev['x'], row['shape'])
    best = max(post, key=post.get)
    if best == 'background' or post[best] < d['min_posterior']:
        return 'unknown'
    if d.get('max_mahalanobis2') is not None and m2[best] > d['max_mahalanobis2']:
        return 'unknown'
    if row['shape'] == 'Drum' and best not in ('red', 'blue'):
        return 'unknown'
    return best


PROVENANCE = ('SAUVC_AUV_Navigation simulator (Gazebo render + underwater_optics water profiles pool/turbid/dim, '
              '400x300 and 800x600), layout seeds %s (views whose picture does not match the pose label removed), '
              'YOLO shape3_from_best4 boxes%s')


if __name__ == '__main__':
    if sys.argv[1] == 'dump':
        for s in sys.argv[3:]:
            dump(sys.argv[2], int(s))
    elif sys.argv[1] == 'fit':
        seeds = [int(v) for v in sys.argv[3].split(',')]
        with_clear = len(sys.argv) > 5 and sys.argv[5] == 'clear'
        model = fcm.fit(samples_of(load(sys.argv[2], seeds), include_clear=with_clear),
                        provenance=PROVENANCE % (sys.argv[3], '; also the bare renders (water:=clear)' if with_clear else ''))
        Path(sys.argv[4]).write_text(json.dumps(model, indent=1))
        print('wrote', sys.argv[4], json.dumps(model['training_counts']))
    elif sys.argv[1] == 'loso':
        ds, seeds = sys.argv[2], [int(v) for v in sys.argv[3].split(',')]
        rows_all = []
        for test in seeds:
            train = load(ds, [s for s in seeds if s != test])
            water_model = WaterColourModel(fcm.fit(samples_of(train)))
            clear_model = WaterColourModel(fcm.fit(samples_of(train, include_clear=True)))
            for r in load(ds, [test]):
                r['pred'] = predict(clear_model if r['profile'] == 'clear' else water_model, r)
                rows_all.append(r)
        print(ce.report(rows_all, 'leave-one-layout-out over %s (water model in water, no-water model on the bare render)' % seeds))
    else:
        ds = sys.argv[2]
        train = [int(s) for s in sys.argv[3].split(',')]
        test = [int(s) for s in sys.argv[4].split(',')]
        p_min = float(sys.argv[5]) if len(sys.argv) > 5 else .99
        m_max = float(sys.argv[6]) if len(sys.argv) > 6 else None
        snr_min = float(sys.argv[7]) if len(sys.argv) > 7 else 2.
        model = fit(load(ds, train))
        rows = load(ds, test)
        for r in rows:
            r['pred'] = predict(model, r, p_min, m_max, snr_min)
        print(ce.report(rows, 'v2 Gaussian, train %s test %s p_min %.3f m_max %s snr_min %.1f' % (train, test, p_min, m_max, snr_min)))
