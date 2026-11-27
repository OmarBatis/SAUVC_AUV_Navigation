#!/usr/bin/env python3
"""Offline evaluation of recorded simulation runs against the private scenario truth.

EVALUATION ONLY: reads each run's scenario.json (truth) and rec.jsonl (recorded
topics, scripts/mission_recorder.py). Nothing here feeds back into the vehicle.

  python3 scripts/analyze_runs.py RUN_DIR [RUN_DIR ...] [--out report.json]
  python3 scripts/analyze_runs.py ~/sauvc_eval/*          # every run of a batch

Per run:
  * mapping: for every task object, whether a CONFIRMED track (>= 3 hits) of the
    right class was ever within 1 m, when, the final position error and the error
    normalised by the track's reported sigma; spurious confirmed tracks (no object
    of that class within 1.5 m);
  * localization: XY error of /localization/odom against /ground_truth over time
    (initial pose alignment only, no scale fit);
  * flare-avoidance trigger events and hold reasons (from /planner/events).
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

CLASS_OF = {'gate': 'gate', 'orange_flare': 'orange_flare', 'red_flare': 'red_flare', 'yellow_flare': 'yellow_flare',
            'blue_flare': 'blue_flare', 'red_drum': 'red_drum', 'blue_drum': 'blue_drum',
            'qualification_gate': 'gate'}


def load_records(path):
    records = []
    with open(path) as handle:
        for line in handle:
            try:
                records.append(json.loads(line))
            except ValueError:
                pass
    return records


def find_scenario(run):
    for candidate in (run / 'scenario.json', run / 'run' / 'scenario.json'):
        if candidate.exists():
            return candidate
    hits = list(run.rglob('scenario.json'))
    return hits[0] if hits else None


def analyze(run):
    run = Path(run)
    scenario_path, rec_path = find_scenario(run), run / 'rec.jsonl'
    if scenario_path is None or not rec_path.exists():
        return {'run': run.name, 'error': 'missing scenario.json or rec.jsonl'}
    layout = json.loads(scenario_path.read_text())
    spawn = np.asarray(layout['spawn'][:2], float)
    # Pool-aligned odometry (v3.1, floor-line heading): truth is compared in the pool axes.
    yaw0 = 0. if layout.get('odom_frame') == 'pool_aligned' else float(layout.get('spawn_yaw', 0.))
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    to_odom = lambda xy: np.array([[c, -s], [s, c]]) @ (np.asarray(xy, float) - spawn)
    objects = []
    for prop in layout['props']:
        label = CLASS_OF.get(prop['kind'])
        if label:
            objects.append({'name': prop['name'], 'label': label, 'xy': to_odom([prop['x'], prop['y']])})
    records = load_records(rec_path)
    snapshots = [r for r in records if r['topic'] == '/perception/tracked_targets']
    mapping = {}
    for obj in objects:
        first, final = None, None
        for snap in snapshots:
            near = [t for t in snap['data'] if t['label'] == obj['label'] and t['hits'] >= 3 and
                    np.linalg.norm(np.asarray(t['p'][:2]) - obj['xy']) < 1.0]
            if near:
                best = min(near, key=lambda t: np.linalg.norm(np.asarray(t['p'][:2]) - obj['xy']))
                if first is None:
                    first = snap['t_sim']
                error = float(np.linalg.norm(np.asarray(best['p'][:2]) - obj['xy']))
                final = {'t': snap['t_sim'], 'error_m': round(error, 3), 'std_xy_m': best.get('std_xy'),
                         'error_over_sigma': round(error / max(1e-3, best.get('std_xy') or 1e-3), 2),
                         'method': best.get('method')}
        mapping[obj['name']] = {'label': obj['label'], 'mapped': first is not None, 'first_confirmed_t': first,
                                'last': final}
    spurious_max, spurious_final = 0, []
    for snap in snapshots:
        bad = []
        for t in snap['data']:
            if t['hits'] < 3 or t['label'] in ('flare', 'drum'):
                continue
            same = [o for o in objects if o['label'] == t['label']]
            if not same or min(np.linalg.norm(np.asarray(t['p'][:2]) - o['xy']) for o in same) > 1.5:
                bad.append({'label': t['label'], 'id': t['id'], 'p': t['p'], 'hits': t['hits'], 'method': t.get('method')})
        spurious_max = max(spurious_max, len(bad))
        spurious_final = bad
    # Localization error over time (odometry vs truth, both in the start frame).
    stamp = lambda r: float(r['data'].get('stamp', r['t_sim']))
    truth = [(stamp(r), to_odom(r['data']['p'][:2])) for r in records if r['topic'] == '/ground_truth']
    odom = [(stamp(r), np.asarray(r['data']['p'][:2], float),
             math.sqrt(max(r['data']['cov_xy'][0], r['data']['cov_xy'][3], 0.)) if r['data'].get('cov_xy') else None)
            for r in records if r['topic'] == '/localization/odom' and 'p' in r['data']]
    errors = []
    if truth and odom:
        tt = np.array([t for t, _ in truth])
        for t, p, std in odom:
            k = int(np.argmin(np.abs(tt - t)))
            if abs(tt[k] - t) < .3:
                errors.append((t, float(np.linalg.norm(p - truth[k][1])), std))
    loc = None
    if errors:
        e = np.array([x[1] for x in errors])
        loc = {'samples': len(e), 'rmse_m': round(float(np.sqrt(np.mean(e ** 2))), 3), 'max_m': round(float(e.max()), 3),
               'p95_m': round(float(np.percentile(e, 95)), 3), 'final_m': round(float(e[-1]), 3)}
        stds = [(x[1], x[2]) for x in errors if x[2]]
        if stds:
            loc['fraction_within_2sigma'] = round(float(np.mean([err <= 2 * sd for err, sd in stds])), 3)
    avoidance = [r['data'] for r in records if r['topic'] == '/planner/events' and isinstance(r['data'], dict)
                 and r['data'].get('event') == 'flare_avoidance_started']
    holds = {}
    for r in records:
        if r['topic'] == '/planner/events' and isinstance(r['data'], dict) and r['data'].get('event') == 'motion_hold':
            key = r['data'].get('reason', '').split(':')[0][:80]
            holds[key] = holds.get(key, 0) + 1
    mapped = [m for m in mapping.values() if m['mapped']]
    return {'run': run.name, 'seed': layout.get('seed'), 'profile': layout.get('profile'),
            'mapping': mapping, 'objects': len(mapping), 'objects_mapped': len(mapped),
            'mapping_error_m': [m['last']['error_m'] for m in mapped if m['last']],
            'spurious_confirmed_tracks_final': spurious_final, 'spurious_confirmed_tracks_max': spurious_max,
            'localization': loc,
            'flare_avoidance_events': [{k: a.get(k) for k in ('label', 'centre_to_axis_m', 'trigger_distance_m',
                                                              'front_surface_clearance_m', 'speed_m_s', 'latency_s')}
                                       for a in avoidance],
            'hold_counts': holds}


def aggregate(reports):
    ok = [r for r in reports if 'error' not in r]
    by_class = {}
    for r in ok:
        for name, m in r['mapping'].items():
            entry = by_class.setdefault(m['label'], {'objects': 0, 'mapped': 0, 'errors': [], 'error_over_sigma': []})
            entry['objects'] += 1
            if m['mapped']:
                entry['mapped'] += 1
                if m['last']:
                    entry['errors'].append(m['last']['error_m'])
                    entry['error_over_sigma'].append(m['last']['error_over_sigma'])
    summary = {}
    for label, e in by_class.items():
        summary[label] = {'objects': e['objects'], 'mapped_fraction': round(e['mapped'] / max(1, e['objects']), 3),
                          'median_error_m': round(float(np.median(e['errors'])), 3) if e['errors'] else None,
                          'p90_error_m': round(float(np.percentile(e['errors'], 90)), 3) if e['errors'] else None,
                          'median_error_over_sigma': round(float(np.median(e['error_over_sigma'])), 2)
                          if e['error_over_sigma'] else None}
    locs = [r['localization'] for r in ok if r.get('localization')]
    return {'runs': len(reports), 'analyzed': len(ok), 'mapping_by_class': summary,
            'spurious_confirmed_tracks_final_total': sum(len(r['spurious_confirmed_tracks_final']) for r in ok),
            'localization_rmse_m': [l['rmse_m'] for l in locs], 'localization_max_m': [l['max_m'] for l in locs],
            'localization_fraction_within_2sigma': [l.get('fraction_within_2sigma') for l in locs]}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('runs', nargs='+')
    parser.add_argument('--out', default='')
    args = parser.parse_args()
    reports = [analyze(Path(r)) for r in args.runs if Path(r).is_dir()]
    result = {'scope': 'simulation runs scored against simulator truth (evaluation only)',
              'aggregate': aggregate(reports), 'runs': reports}
    text = json.dumps(result, indent=2, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    if args.out:
        Path(args.out).write_text(text)
    print(json.dumps(result['aggregate'], indent=2))


if __name__ == '__main__':
    main()
