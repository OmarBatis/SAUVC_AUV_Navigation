#!/usr/bin/env python3
"""Fit the water-relative colour model (object_detection/config/colour_model.json).

The model is one Gaussian per shape and colour over object_detection.colour.water_evidence()
features, plus a "background" class for boxes that are not painted task objects. Refit it for a
real pool: collect labelled detections (image + YOLO box + shape + true colour), e.g. by filming
one known flare/drum at a time and keeping its boxes, then

    python3 scripts/fit_colour_model.py samples.jsonl [more.jsonl ...] -o colour_model.json

Input lines (JSON): {"image": path, "bbox": [x0,y0,x1,y1], "shape": "Flare"|"Drum",
"label": "red"|"yellow"|"blue"|"orange"|"background"}  or, with features already computed,
{"shape": ..., "label": ..., "x": [...], "snr": ...}. Images must be raw camera frames.
Check the result on detections it was not fitted on: scripts/check_colour_model.py.
"""
import argparse
import datetime
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/object_detection_auv'))

CLASSES = {'Flare': ('red', 'yellow', 'blue', 'orange', 'background'), 'Drum': ('red', 'blue', 'background')}
DECISION = {'min_posterior': .95, 'min_snr': 2., 'max_mahalanobis2': None, 'min_flare_height_fraction': .12,
            'max_black_rows': .25}


def fit_gaussians(X, y, classes, shrink=.15):
    """Class means and shrunk covariances (toward a scaled diagonal of the overall spread)."""
    X, y = np.asarray(X, float), np.asarray(y)
    spread = np.cov(X.T) + 1e-6 * np.eye(X.shape[1])
    out = {}
    for name in classes:
        Xc = X[y == name]
        if len(Xc) < 3:
            continue
        cov = np.cov(Xc.T)
        cov = (1 - shrink) * cov + shrink * np.diag(np.diag(spread)) * .25 + 1e-4 * np.eye(X.shape[1])
        out[name] = {'mean': Xc.mean(0).tolist(), 'inv_cov': np.linalg.inv(cov).tolist(),
                     'log_det': float(np.linalg.slogdet(cov)[1]), 'samples': int(len(Xc))}
    return out


def features_of(sample, cache):
    if 'x' in sample:
        return sample['x'], sample.get('snr', 99.)
    import cv2
    from object_detection.colour import water_evidence
    path = sample['image']
    if path not in cache:
        cache.clear()
        cache[path] = cv2.imread(path)
    image = cache[path]
    if image is None:
        return None, 0.
    ev = water_evidence(image, sample['bbox'], sample['shape'])
    if not ev or ev['weak']:
        return None, 0.
    return ev['x'], ev['snr']


def fit(samples, min_snr=DECISION['min_snr'], provenance=None):
    from object_detection.colour import WATER_FEATURES
    shapes, counts, cache = {}, {}, {}
    rows = {'Flare': ([], []), 'Drum': ([], [])}
    for s in samples:
        if s['shape'] not in rows:
            continue
        x, snr = features_of(s, cache)
        if x is None or snr < min_snr:
            continue
        rows[s['shape']][0].append(x)
        rows[s['shape']][1].append(s['label'])
    for shape, (X, y) in rows.items():
        if not X:
            continue
        shapes[shape] = {'classes': fit_gaussians(X, y, CLASSES[shape])}
        counts[shape] = {c: int(sum(1 for v in y if v == c)) for c in CLASSES[shape]}
    return {'version': 1, 'features': {'Flare': list(WATER_FEATURES), 'Drum': list(WATER_FEATURES[:8])},
            'shapes': shapes, 'decision': dict(DECISION), 'training_counts': counts,
            'fitted_utc': datetime.datetime.utcnow().replace(microsecond=0).isoformat() + 'Z',
            'provenance': provenance or ''}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('samples', nargs='+', help='JSON-lines files of labelled detections')
    parser.add_argument('-o', '--output', default=str(ROOT / 'src/object_detection_auv/object_detection/config/colour_model.json'))
    parser.add_argument('--provenance', default='')
    args = parser.parse_args()
    samples = []
    for path in args.samples:
        for line in Path(path).read_text().splitlines():
            if line.strip():
                samples.append(json.loads(line))
    model = fit(samples, provenance=args.provenance)
    Path(args.output).write_text(json.dumps(model, indent=1))
    print('wrote', args.output, json.dumps(model['training_counts']))


if __name__ == '__main__':
    main()
