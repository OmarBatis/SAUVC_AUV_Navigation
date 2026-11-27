#!/usr/bin/env python3
"""Offline VO test bench on RENDERED Gazebo down-camera sequences.

Input: a directory recorded by scripts/record_vo_sequence.py (PNG frames,
frames.csv, imu.csv, truth.csv, scenario.json). Bottom-sonar returns and depth
are regenerated from truth with the SAME analytic sensor model and noise as
sim_sensors. Truth is used only for those sensor models and for scoring.

Perturbations (applied to the recorded frames): dropped frames, burst outage,
motion blur, lighting change, image noise, low texture (heavy blur).

Usage:
  python3 scripts/vo_bench.py SEQ_DIR [--variants all] [--estimator v3|v24 --v24-src PATH] [--out report.json]
"""
import argparse, csv, importlib, json, math, sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def load_estimator(name, v24_src):
    if name == 'v24':
        sys.path.insert(0, str(Path(v24_src)))
    else:
        sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
    for key in [k for k in sys.modules if k.startswith('auv_autonomy')]:
        del sys.modules[key]
    vo = importlib.import_module('auv_autonomy.sonar_vo')
    geometry = importlib.import_module('auv_autonomy.geometry')
    scenario = importlib.import_module('auv_autonomy.scenario') if name != 'v24' else None
    sys.path.pop(0)
    return vo, geometry


def slerp(q0, q1, f):
    q0, q1 = np.asarray(q0), np.asarray(q1)
    if q0 @ q1 < 0:
        q1 = -q1
    d = float(np.clip(q0 @ q1, -1, 1))
    if d > .9995:
        q = q0 + f * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - f) * th) * q0 + math.sin(f * th) * q1) / math.sin(th)


def interp_rows(table, t):
    i = int(np.searchsorted(table[:, 0], t))
    i = min(max(i, 1), len(table) - 1)
    a, b = table[i - 1], table[i]
    f = 0. if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
    return a, b, float(np.clip(f, 0, 1))


def perturb(image, index, t, variant, rng):
    if variant == 'blur' and index % 3 == 0:
        k = np.zeros((9, 9), np.float32); k[4, :] = 1 / 9.
        return cv2.filter2D(image, -1, k)
    if variant == 'lighting':
        gain = 0.55 + 0.45 * (0.5 + 0.5 * math.sin(t * 0.5))
        return np.clip(image.astype(np.float32) * gain, 0, 255).astype(np.uint8)
    if variant == 'noise':
        return np.clip(image.astype(np.float32) + rng.normal(0, 8, image.shape), 0, 255).astype(np.uint8)
    if variant == 'low_texture':
        return cv2.GaussianBlur(image, (0, 0), 9)
    if variant.startswith('scale'):
        factor = float(variant[5:])
        return cv2.resize(image, None, fx=factor, fy=factor, interpolation=cv2.INTER_AREA)
    return image


def run(seq, estimator, variant, v24_src, seed=7):
    # Sensor models always come from THIS project's simulator (precomputed below);
    # only the estimator under test may come from another source tree.
    sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
    for key in [k for k in sys.modules if k.startswith('auv_autonomy')]:
        del sys.modules[key]
    from auv_autonomy import scenario, geometry as sim_geometry
    sys.path.pop(0)
    layout = json.load(open(seq / 'scenario.json'))
    frames = [(int(r[0]), float(r[1])) for r in csv.reader(open(seq / 'frames.csv'))]
    imu = np.array([[float(x) for x in r] for r in csv.reader(open(seq / 'imu.csv'))])
    truth = np.array([[float(x) for x in r] for r in csv.reader(open(seq / 'truth.csv'))])
    imu = imu[np.argsort(imu[:, 0])]
    truth = truth[np.argsort(truth[:, 0])]
    rng_sensor = np.random.default_rng(seed + 1000)
    inputs = {}
    for index, t in frames:
        a, b, fr = interp_rows(truth, t)
        tp = a[1:4] + fr * (b[1:4] - a[1:4])
        tr = sim_geometry.quaternion_matrix(slerp(a[4:8], b[4:8], fr))
        inputs[index] = (tp, tr, scenario.bottom_returns(tp, tr, sim_geometry.DOWN_OPTICAL, np.array([0., 0., -.15]), rng_sensor, layout),
                         max(0., -tp[2] + rng_sensor.normal(0, .003)))
    vo_mod, geometry = load_estimator(estimator, v24_src)
    first = perturb(cv2.imread(str(seq / 'frames/00000.png')), 0, 0., variant, np.random.default_rng(0))
    h, w = first.shape[:2]
    hfov = 1.9198621771937625
    f = (w / 2) / math.tan(hfov / 2)
    camera = geometry.Camera(w, h, [f, 0, w / 2, 0, f, h / 2, 0, 0, 1], [0, 0, 0, 0, 0])
    down_optical, mount = geometry.DOWN_OPTICAL, np.array([0., 0., -.15])
    rng = np.random.default_rng(seed)
    vo = vo_mod.SonarVisualOdometry()
    reference = initial_lever = origin = None
    rows = []
    drop = set()
    if variant == 'drop20':
        drop = {i for i, _ in frames if rng.random() < .2}
    if variant == 'outage':
        mid = frames[len(frames) // 2][1]
        drop = {i for i, t in frames if mid <= t < mid + 1.0}
    for index, t in frames:
        if index in drop:
            continue
        a, b, fr = interp_rows(imu, t)
        q = slerp(a[1:5], b[1:5], fr)
        raw = geometry.quaternion_matrix(q)
        tp, tr, points, depth = inputs[index]
        if reference is None:
            reference = geometry.yaw_matrix(-geometry.heading(raw))
            origin = tp.copy()
            yaw0 = geometry.heading(tr)
        rotation = reference @ raw
        lever = rotation @ mount
        if initial_lever is None:
            initial_lever = lever[:2].copy()
        gray = cv2.cvtColor(perturb(cv2.imread(str(seq / ('frames/%05d.png' % index))), index, t, variant, rng), cv2.COLOR_BGR2GRAY)
        try:
            xy, velocity, valid, count, reason, plane = vo.process(gray, camera, rotation @ down_optical, points, t,
                                                                    camera_height=-depth + lever[2])
        except ValueError as error:
            valid, count, reason = False, 0, str(error)
            xy = vo.xy.copy()
        base = xy - lever[:2] + initial_lever
        true_rel = (geometry.yaw_matrix(-yaw0) @ (tp - origin))[:2]
        err = base - true_rel
        var = float(vo.variance)
        rows.append({'t': t, 'valid': bool(valid), 'reason': reason, 'count': int(count), 'err': float(np.linalg.norm(err)),
                     'err_xy': err.tolist(), 'std': math.sqrt(var), 'nees': float(err @ err / max(var, 1e-9) / 2),
                     'true': true_rel.tolist(), 'est': base.tolist()})
    true = np.array([r['true'] for r in rows])
    distance = float(np.sum(np.linalg.norm(np.diff(true, axis=0), axis=1))) if len(true) > 1 else 0.
    errs = np.array([r['err'] for r in rows])
    nees = np.array([r['nees'] for r in rows])
    valid = np.array([r['valid'] for r in rows])
    segments = json.load(open(seq / 'segments.json'))['segments']
    per_segment = {}
    for s0, s1, label in segments:
        sel = [r for r in rows if s0 <= r['t'] < s1]
        if sel:
            per_segment[label] = {'end_error_m': sel[-1]['err'], 'end_std_m': sel[-1]['std'],
                                  'valid_fraction': float(np.mean([r['valid'] for r in sel]))}
    return {'estimator': estimator, 'variant': variant, 'frames_used': len(rows), 'distance_m': distance,
            'final_error_m': float(errs[-1]), 'rmse_m': float(np.sqrt(np.mean(errs ** 2))), 'max_error_m': float(errs.max()),
            'final_error_pct_distance': float(100 * errs[-1] / max(distance, 1e-6)), 'final_std_m': rows[-1]['std'],
            'mean_nees_2dof': float(nees.mean()), 'fraction_nees_below_chi2_95': float(np.mean(nees * 2 < 5.991)),
            'valid_fraction': float(valid.mean()), 'per_segment': per_segment,
            'reasons': {k: int(v) for k, v in zip(*np.unique([r['reason'] for r in rows], return_counts=True))}}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('sequence')
    ap.add_argument('--estimator', default='v3', choices=['v3', 'v24'])
    ap.add_argument('--v24-src', default='')
    ap.add_argument('--variants', default='clean')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    variants = ['clean', 'drop20', 'outage', 'blur', 'lighting', 'noise', 'low_texture', 'scale0.75'] if a.variants == 'all' else a.variants.split(',')
    reports = []
    for variant in variants:
        report = run(Path(a.sequence), a.estimator, variant, a.v24_src)
        reports.append(report)
        print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in report.items() if k not in ('per_segment', 'reasons')}))
        print('   reasons:', report['reasons'])
    if a.out:
        json.dump(reports, open(a.out, 'w'), indent=2)


if __name__ == '__main__':
    main()
