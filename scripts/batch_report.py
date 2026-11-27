#!/usr/bin/env python3
"""Competition-style metrics from a run_missions.py output folder (or several).

    python3 scripts/batch_report.py ~/sauvc_eval [~/sauvc_stress ...] [--json out.json] [--md out.md]

Per batch: task success %, mission completion %, collision rate, detection
reliability (props mapped with the right class within 1 m, from analyze_runs.py),
localization error, completion time, recovery success, main failure causes. Every
number comes from the referee (simulation truth) and the recorded topics; nothing
is estimated. A batch of N runs gives proportions with a binomial uncertainty: the
Wilson 95 % interval is printed with each rate.
"""
import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

RECOVERY_FAMILIES = {
    'gate': ('SEARCH_GATE', 'ALIGN_GATE', 'CROSS_GATE', 'Q_SEARCH_GATE', 'Q_ALIGN', 'Q_CROSS_1', 'Q_REALIGN', 'Q_CROSS_2'),
    'drum': ('SELECT_DRUM', 'APPROACH_DRUM', 'ALIGN_DROP', 'DEPLOY_BALL', 'CONFIRM_DROP', 'RECOVER_CLAW'),
    'regrasp': ('LEAVE_ZONE', 'RETURN_TO_DRUM', 'ALIGN_GRASP', 'GRASP', 'VERIFY_POSSESSION', 'RECOVER_LOST_BALL'),
    'flares': ('FLARE_SEARCH', 'FLARE_APPROACH', 'FLARE_BUMP', 'FLARE_CONFIRM', 'FLARE_RETREAT'),
    'square': ('GOTO_SQUARE', 'ALIGN_SQUARE', 'ASCEND_SQUARE', 'SURFACE'),
}
RECOVERY_WORDS = ('timeout', 'retry', 'lost', 'not found', 'failed', 'fallback', 'stuck', 'stall', 'blocked', 'recover',
                  'not re-detected', 'exception', 'unverified', 'skipped')


def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return round(100 * p, 1), round(100 * max(0., centre - half), 1), round(100 * min(1., centre + half), 1)


def rate(k, n):
    w = wilson(k, n)
    return '—' if w is None else '%d/%d = %.0f %% [%.0f–%.0f]' % (k, n, w[0], w[1], w[2])


def family_of(state):
    for name, states in RECOVERY_FAMILIES.items():
        if state in states:
            return name
    return None


def recoveries(summary):
    """Recovery episodes (a transition whose reason reports a timeout/retry/failure) per task
    family, and whether that family's task still succeeded."""
    episodes = {}
    for t in summary.get('transitions') or []:
        _, source, target, reason = (t + [None] * 4)[:4]
        reason = str(reason or '').lower()
        family = family_of(source) or family_of(target)
        if family and any(word in reason for word in RECOVERY_WORDS):
            episodes[family] = episodes.get(family, 0) + 1
    success = {'gate': bool(summary.get('navigation')) or bool((summary.get('qualification') or {}).get('points')),
               'drum': (summary.get('acquisition_points') or 0) > 0,
               'regrasp': bool(summary.get('reacquisition')),
               'flares': len(summary.get('flares_knocked_order') or []) > 0,
               'square': bool(summary.get('surfaced'))}
    return {f: {'episodes': n, 'task_succeeded': success[f]} for f, n in episodes.items()}


def failure_cause(summary):
    """First task (in mission order) that did not score, with the FSM's own reason."""
    if summary.get('profile') == 'qualification':
        q = summary.get('qualification') or {}
        return None if (q.get('points') or 0) >= 2 else 'qualification: %s' % (q.get('failure') or summary.get('end_reason'))
    if summary.get('aborted'):
        return 'aborted: %s' % summary['aborted']
    tasks = summary.get('final_tasks') or {}
    transitions = summary.get('transitions') or []
    last_reason = lambda family: next((str(t[3]) for t in reversed(transitions)
                                       if family_of(t[1]) == family or family_of(t[2]) == family), '')
    if not summary.get('navigation'):
        return 'navigation not completed: ' + last_reason('gate')[:90]
    if summary.get('profile') == 'navigation_demo':
        return None
    if not (summary.get('acquisition_points') or 0):
        return 'acquisition: ' + str(tasks.get('acquisition') or last_reason('drum'))[:90]
    if not summary.get('reacquisition'):
        return 'reacquisition: ' + str(tasks.get('reacquisition') or last_reason('regrasp'))[:90]
    knocked = len(summary.get('flares_knocked_order') or [])
    if knocked < 3:
        results = [str(f.get('result')) for f in tasks.get('flares') or [] if not str(f.get('result')).startswith('completed')]
        return 'flares %d/3: %s' % (knocked, (results[0] if results else last_reason('flares'))[:90])
    if not summary.get('surfaced'):
        return 'not surfaced: ' + str(summary.get('end_reason'))
    return None


def load(folder):
    folder = Path(folder).expanduser()
    path = folder / 'mission_summary.json'
    runs = json.loads(path.read_text())['runs'] if path.exists() else \
        [json.loads(p.read_text()) for p in sorted(folder.glob('*/summary.json'))]
    analysis_path = folder / 'analysis.json'
    analysis = {}
    if analysis_path.exists():
        for a in json.loads(analysis_path.read_text()).get('runs', []):
            analysis[a.get('run')] = a
    for r in runs:
        r['_analysis'] = analysis.get(r.get('run'))
    return runs


def detection(run):
    """Fraction of mappable props mapped with the right class within 1 m (analyze_runs.py)."""
    a = run.get('_analysis') or {}
    mapping = a.get('mapping') or {}
    if not mapping:
        return None
    found = sum(1 for m in mapping.values() if m.get('mapped'))
    return found, len(mapping)


def metrics(runs):
    full = [r for r in runs if r.get('profile') == 'full_tasks']
    qual = [r for r in runs if r.get('profile') == 'qualification']
    nav = [r for r in runs if r.get('profile') in ('full_tasks', 'navigation_demo')]
    n = len(full)
    m = {'runs': len(runs), 'full_task_runs': n}
    m['navigation'] = rate(sum(1 for r in nav if r.get('navigation')), len(nav))
    m['acquisition_any_drum'] = rate(sum(1 for r in full if (r.get('acquisition_points') or 0) > 0), n)
    m['acquisition_pinger_drum'] = rate(sum(1 for r in full if r.get('acquisition_drum') and
                                            r.get('acquisition_drum') == r.get('pinger_drum')), n)
    m['reacquisition'] = rate(sum(1 for r in full if r.get('reacquisition')), n)
    m['flares_knocked'] = rate(sum(len(r.get('flares_knocked_order') or []) for r in full), 3 * n)
    m['flare_order_bonus'] = rate(sum(1 for r in full if (r.get('flare_order_bonus') or 0) > 0), n)
    m['surfaced'] = rate(sum(1 for r in full if r.get('surfaced')), n)
    m['square_bonus'] = rate(sum(1 for r in full if r.get('square_bonus')), n)
    m['qualification_2_points'] = rate(sum(1 for r in qual if ((r.get('qualification') or {}).get('points') or 0) >= 2),
                                       len(qual))
    complete = sum(1 for r in full if r.get('navigation') and (r.get('acquisition_points') or 0) > 0 and
                   r.get('reacquisition') and len(r.get('flares_knocked_order') or []) == 3 and r.get('surfaced'))
    m['mission_completion_all_tasks'] = rate(complete, n)
    m['attempt_ended_by_surfacing'] = rate(sum(1 for r in full if r.get('surfaced')), n)
    contacts = [(r.get('gate_touches') or 0) + (r.get('wall_floor_touches') or 0) + (r.get('obstacle_contacts') or 0)
                for r in runs]
    m['collisions_per_run'] = round(sum(contacts) / max(1, len(runs)), 2)
    m['runs_with_any_collision'] = rate(sum(1 for c in contacts if c > 0), len(runs))
    m['orange_flare_aborts'] = sum(1 for r in runs if 'orange' in str(r.get('aborted') or ''))
    det = [d for d in (detection(r) for r in runs) if d]
    m['detection_props_mapped'] = rate(sum(d[0] for d in det), sum(d[1] for d in det)) if det else 'not analysed'
    spurious = [((r.get('_analysis') or {}).get('spurious_confirmed_tracks_max')) for r in runs]
    spurious = [v for v in spurious if v is not None]
    if spurious:
        m['spurious_confirmed_tracks_max_per_run'] = max(spurious)
    by_class = {}
    for r in runs:
        for item in ((r.get('_analysis') or {}).get('mapping') or {}).values():
            entry = by_class.setdefault(item['label'], [0, 0])
            entry[0] += bool(item.get('mapped'))
            entry[1] += 1
    if by_class:
        m['detection_by_class'] = {k: '%d/%d' % tuple(v) for k, v in sorted(by_class.items())}
    loc = [r['localization'] for r in runs if r.get('localization') and r['localization'].get('rmse_m') is not None]
    if loc:
        rmse = sorted(l['rmse_m'] for l in loc)
        m['localization_rmse_m_median_max'] = (round(rmse[len(rmse) // 2], 3), round(rmse[-1], 3))
        m['localization_max_error_m_max'] = round(max(l.get('max_m') or 0 for l in loc), 3)
    times = sorted(r.get('run_time_s') for r in full if r.get('run_time_s'))
    if times:
        m['run_time_s_median_min_max'] = (round(times[len(times) // 2]), round(times[0]), round(times[-1]))
    points = sorted(r.get('total_points') or 0 for r in full)
    if points:
        m['points_mean_median_min_max'] = (round(sum(points) / len(points), 1), points[len(points) // 2], points[0], points[-1])
    episodes, recovered = 0, 0
    for r in runs:
        for family, e in recoveries(r).items():
            episodes += 1
            recovered += bool(e['task_succeeded'])
    m['recovery_success'] = rate(recovered, episodes)
    causes = {}
    for r in runs:
        cause = failure_cause(r)
        if cause:
            key = cause.split(':')[0]
            causes.setdefault(key, []).append(cause)
    m['failure_causes'] = {k: {'runs': len(v), 'examples': sorted(set(v))[:4]} for k, v in
                           sorted(causes.items(), key=lambda kv: -len(kv[1]))}
    m['false_task_claims'] = sum(len((r.get('claims_vs_referee') or {}).get('flares_false_claims') or []) +
                                 int(bool((r.get('claims_vs_referee') or {}).get('acquisition_claimed') and
                                          not (r.get('claims_vs_referee') or {}).get('acquisition_scored')))
                                 for r in full)
    m['fsm_exceptions'] = sum((r.get('planner_events') or {}).get('fsm_exception', 0) for r in runs)
    return m


def markdown(name, m):
    lines = ['### %s' % name, '', '| Metric | Value |', '|---|---|']
    for key, value in m.items():
        if key == 'failure_causes':
            continue
        lines.append('| %s | %s |' % (key.replace('_', ' '), value))
    lines += ['', 'Main failure causes (first task that did not score, per run):', '']
    for cause, info in m['failure_causes'].items():
        lines.append('* **%s** — %d run(s); e.g. %s' % (cause, info['runs'], '; '.join(info['examples'][:2])))
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folders', nargs='+')
    parser.add_argument('--json', default='')
    parser.add_argument('--md', default='')
    args = parser.parse_args()
    report, text = {}, []
    for folder in args.folders:
        m = metrics(load(folder))
        report[str(folder)] = m
        text.append(markdown(Path(folder).name, m))
    print('\n'.join(text))
    if args.json:
        Path(args.json).write_text(json.dumps(report, indent=2))
    if args.md:
        Path(args.md).write_text('\n'.join(text))


if __name__ == '__main__':
    main()
