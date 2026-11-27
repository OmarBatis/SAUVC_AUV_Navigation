#!/usr/bin/env python3
"""Automated SAUVC mission runner: randomized seeds, flare orders, stress scenarios.

Runs complete simulated attempts (Gazebo + the full autonomy stack) one after the
other, records each run with scripts/mission_recorder.py and collects the
referee results (src/auv_autonomy/auv_autonomy/evaluation_node.py) into a
summary. Simulator truth is used only by the referee/evaluator.

Examples (WSL, after `source install/setup.bash`):
  python3 scripts/run_missions.py --seeds 20 --out ~/sauvc_eval
  python3 scripts/run_missions.py --seeds 20 --camera-profile ci --bridge python --out ~/sauvc_eval
  python3 scripts/run_missions.py --scenarios low_texture,camera_dropout --seeds 1 --out ~/sauvc_stress
  python3 scripts/run_missions.py --summarize ~/sauvc_eval
  python3 scripts/run_missions.py --seeds 20 --out ~/sauvc_eval --resume   # continue an interrupted batch

Flare orders cycle through all six permutations (R-Y-B, R-B-Y, ...) unless
--order is given. Each run directory contains scenario.json (truth), world.sdf,
results.json (referee), rec.jsonl (recorded topics) and launch.log.
"""
import argparse
import itertools
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
ORDERS = ['-'.join(p) for p in itertools.permutations('RYB')]
SCENARIOS = {
    # name: (launch arguments, profile override or None, description)
    'nominal': ({}, None, 'nominal full attempt'),
    'low_texture': ({'floor_texture': 'plain'}, 'navigation_demo', 'untextured pool floor (VO stress)'),
    'camera_delay': ({'fault_camera': 'down', 'fault_delay': '0.25'}, None, 'down camera +250 ms transport delay'),
    'camera_dropout': ({'fault_camera': 'down', 'fault_drop': '0.25'}, None, '25 % random down-camera frame loss'),
    'camera_outage': ({'fault_camera': 'down', 'fault_outage_start': '40', 'fault_outage_duration': '3'}, None,
                      '3 s down-camera outage while cruising'),
    'front_dropout': ({'fault_camera': 'front', 'fault_drop': '0.4'}, None, '40 % front-camera frame loss'),
    'acoustic_interference': ({'acoustic_interference_hz': '44000', 'acoustic_interference_level': '0.5'}, None,
                              'continuous in-band 44 kHz interferer at -6 dB'),
    'acoustic_out_of_band': ({'acoustic_interference_hz': '40000', 'acoustic_interference_level': '1.0'}, None,
                             'out-of-band 40 kHz interferer at 0 dB'),
    'acoustic_dropout': ({'acoustic_dropout': '0.4'}, None, '40 % missed pings'),
    'sonar_dropout': ({'sonar_dropout': '0.3'}, None, '30 % missed obstacle-sonar scans'),
    'dim_light': ({'water': 'dim'}, None, 'overcast/dusk: light 30-45 % of nominal (long exposures, gain noise, blur)'),
    'turbid_water': ({'water': 'turbid'}, None, 'turbid water: attenuation 0.2-0.6 /m on all channels, bright green veil'),
    'clear_water': ({'water': 'clear'}, None, 'v3.0 rendering (no water model) for comparison'),
    'poor_imu': ({'imu_model': 'poor'}, None, 'AHRS heading drift up to 1.5 deg/min'),
    'low_cost_suite': ({'obstacle_sonar': 'false', 'bottom_ranging': 'prior'}, None,
                       'no scanning sonar, no bottom sonars: floor from depth + pool profile, obstacles from cameras'),
    'gripper_fault': ({'fault_gripper': 'true'}, None, 'cage cannot secure the ball after the first release'),
    'unknown_obstacle': ({'extra_obstacle': 'true'}, None,
                         'unmapped grey column (no detector class) on the gate-to-mat route: sonar/occupancy avoidance'),
    'qualification': ({}, 'qualification', 'qualification profile'),
    'qualification_low_cost': ({'obstacle_sonar': 'false', 'bottom_ranging': 'prior'}, 'qualification',
                               'qualification with the low-cost sensor suite (camera-only gate)'),
    'navigation_demo': ({}, 'navigation_demo', 'navigation demonstration (no physical task claims)'),
}


def launch_command(args, seed, order, run_dir, extra, profile):
    cmd = ['ros2', 'launch', 'auv_autonomy', 'simulation.launch.py', 'seed:=%d' % seed, 'profile:=' + profile,
           'headless:=true', 'rviz:=false', 'show_window:=false', 'camera_profile:=' + args.camera_profile,
           'bridge:=' + args.bridge, 'run_dir:=' + str(run_dir)]
    if profile == 'full_tasks':
        cmd.append('flare_order:=' + order)
    cmd += ['%s:=%s' % kv for kv in extra.items()]
    cmd += args.launch_arg or []
    return cmd


def stop_group(process, grace=8.):
    """SIGINT the launch (lets Gazebo and the nodes shut down), then make sure nothing
    started in the run's session survives (the next run must start on a clean bus)."""
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=grace)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            pass
    for sig in (signal.SIGTERM, signal.SIGKILL):
        if process.poll() is None:
            try:
                os.killpg(process.pid, sig)
                process.wait(timeout=4.)
            except (subprocess.TimeoutExpired, ProcessLookupError):
                pass
    # Children that changed process group are still in the session (start_new_session).
    subprocess.run(['pkill', '-KILL', '-s', str(process.pid)], check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run_one(args, index, seed, order, scenario):
    extra, profile_override, description = SCENARIOS[scenario]
    profile = profile_override or args.profile
    name = '%03d_%s_seed%d' % (index, scenario, seed)
    run_dir = Path(args.out).expanduser() / name
    run_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONUNBUFFERED='1')
    cmd = launch_command(args, seed, order, run_dir, extra, profile)
    (run_dir / 'command.txt').write_text(' '.join(cmd) + '\n')
    started = time.time()
    with open(run_dir / 'launch.log', 'w') as log:
        launch = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        time.sleep(6.)
        recorder = subprocess.Popen([sys.executable, str(ROOT / 'scripts/mission_recorder.py'), str(run_dir / 'rec.jsonl')],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, start_new_session=True)
        ended, reason = False, 'wall-clock limit'
        try:
            while time.time() - started < args.wall_limit:
                time.sleep(5.)
                results = run_dir / 'results.json'
                if results.exists():
                    try:
                        if json.loads(results.read_text()).get('ended'):
                            ended, reason = True, 'attempt ended'
                            time.sleep(4.)
                            break
                    except ValueError:
                        pass
                if launch.poll() is not None:
                    reason = 'launch exited (code %s)' % launch.returncode
                    break
        finally:
            stop_group(recorder, 3.)
            stop_group(launch)
    wall = time.time() - started
    summary = summarize_run(run_dir)
    summary.update({'run': name, 'scenario': scenario, 'scenario_description': description, 'profile': profile,
                    'seed': seed, 'requested_order': order if profile == 'full_tasks' else None,
                    'wall_s': round(wall, 1), 'stopped_because': reason, 'ended': ended})
    (run_dir / 'summary.json').write_text(json.dumps(summary, indent=2, default=str))
    return summary


def summarize_run(run_dir):
    run_dir = Path(run_dir)
    out = {}
    results_path = run_dir / 'results.json'
    if results_path.exists():
        try:
            r = json.loads(results_path.read_text())
        except ValueError:
            r = {}
        score = r.get('score', {})
        acq = score.get('acquisition') or {}
        profile = {'full': 'full_tasks'}.get(r.get('profile'), r.get('profile'))
        command = run_dir / 'command.txt'
        if command.exists():
            for token in command.read_text().split():
                if token.startswith('profile:='):
                    profile = token.split(':=', 1)[1]
        out.update({'profile': profile, 'ended': bool(r.get('ended')), 'requested_order': r.get('flare_order'),
                    'seed': r.get('seed'),
            'end_reason': r.get('end_reason'), 'total_points': r.get('total'), 'points': r.get('points'),
            'navigation': score.get('navigation'), 'acquisition_drum': acq.get('drum'), 'acquisition_points': acq.get('points'),
            'pinger_drum': r.get('pinger_drum'), 'reacquisition': score.get('reacquisition'),
            'flares_knocked_order': r.get('flares_knocked_order'), 'order_released': r.get('order_released'),
            'flare_order_bonus': (r.get('points') or {}).get('flare_order_bonus'), 'surfaced': score.get('surfaced'),
            'square_bonus': score.get('square_bonus'), 'aborted': score.get('aborted'),
            'gate_touches': r.get('gate_touches'), 'wall_floor_touches': r.get('wall_floor_touches'),
            'obstacle_contacts': r.get('obstacle_contacts'),
            'contacts': r.get('contacts'), 'run_time_s': r.get('run_time_s'), 'min_clearance_m': r.get('min_clearance_m'),
            'localization': r.get('localization'), 'qualification': r.get('qualification'),
            'fsm_transitions': len(r.get('fsm_transitions', []))})
    rec = run_dir / 'rec.jsonl'
    if rec.exists():
        holds, events, pause_time, compute, sim_end, wall_span, transitions = {}, {}, 0., [], None, None, []
        last_status, first_wall, last_wall, first_sim = None, None, None, None
        avoidance = []
        for line in rec.open():
            try:
                record = json.loads(line)
            except ValueError:
                continue
            topic, data = record['topic'], record['data']
            first_wall = first_wall if first_wall is not None else record['t_wall']
            first_sim = first_sim if first_sim is not None else record['t_sim']
            last_wall, sim_end = record['t_wall'], record['t_sim']
            if topic == '/planner/events' and isinstance(data, dict):
                kind = data.get('event')
                events[kind] = events.get(kind, 0) + 1
                if kind == 'motion_hold':
                    key = data.get('reason', '').split(':')[0]
                    holds[key] = holds.get(key, 0) + 1
                if kind == 'flare_avoidance_started':
                    avoidance.append({k: data.get(k) for k in ('label', 'centre_to_axis_m', 'trigger_distance_m',
                                                               'front_surface_clearance_m', 'speed_m_s', 'latency_s')})
            elif topic == '/mission/status' and isinstance(data, dict):
                if data.get('planner_compute_ms') is not None:
                    compute.append(float(data['planner_compute_ms']))
                last_status = data
            elif topic == '/mission/fsm' and isinstance(data, dict) and 'to' in data:
                transitions.append([data.get('t'), data.get('from'), data.get('to'), data.get('reason')])
        out.update({'hold_counts': holds, 'planner_events': events, 'avoidance_events': avoidance[:20],
                    'planner_compute_ms_p50': percentile(compute, 50), 'planner_compute_ms_p95': percentile(compute, 95),
                    'sim_span_s': None if sim_end is None else round(sim_end - (first_sim or 0.), 1),
                    'real_time_factor': None if not last_wall or last_wall == first_wall else
                    round((sim_end - first_sim) / (last_wall - first_wall), 3),
                    'final_state': None if last_status is None else last_status.get('state'),
                    'final_tasks': None if last_status is None else last_status.get('tasks'),
                    'pause_duration_s': None if last_status is None else last_status.get('pause_duration_s'),
                    'transitions': transitions})
        out['claims_vs_referee'] = compare_claims(out)
    return out


def compare_claims(summary):
    """The vehicle's own task claims (mission status) against the referee's physical
    outcomes: a claim without the outcome is a false positive, an outcome without the
    claim a false negative (e.g. a ball that fell from contact the vehicle did not see)."""
    tasks = summary.get('final_tasks') or {}
    knocked = set(summary.get('flares_knocked_order') or [])
    claimed = {f.get('flare') for f in tasks.get('flares') or [] if str(f.get('result', '')).startswith('completed')}
    acquisition_claim = str(tasks.get('acquisition', '')).startswith('deposited')
    reacq_claim = str(tasks.get('reacquisition', '')).startswith(('verified', 'holding', 'grasped', 'succeeded'))
    return {'flares_claimed': sorted(claimed), 'flares_false_claims': sorted(claimed - knocked),
            'flares_unclaimed_outcomes': sorted(knocked - claimed),
            'acquisition_claimed': acquisition_claim, 'acquisition_scored': bool(summary.get('acquisition_points')),
            'reacquisition_claim': tasks.get('reacquisition'), 'reacquisition_claimed': reacq_claim,
            'reacquisition_scored': bool(summary.get('reacquisition'))}


def percentile(values, q):
    if not values:
        return None
    values = sorted(values)
    return round(values[min(len(values) - 1, int(round(q / 100 * (len(values) - 1))))], 1)


def aggregate(summaries):
    full = [s for s in summaries if s.get('profile') == 'full_tasks']
    count = lambda items, key: sum(1 for s in items if s.get(key))
    loc = [s['localization'] for s in summaries if s.get('localization') and s['localization'].get('rmse_m') is not None]
    agg = {'runs': len(summaries), 'full_task_runs': len(full),
           'ended_normally': count(summaries, 'ended'),
           'navigation': count(full, 'navigation'),
           'acquisition_scored': sum(1 for s in full if (s.get('acquisition_points') or 0) > 0),
           'acquisition_pinger_drum': sum(1 for s in full if s.get('acquisition_drum') and
                                          s.get('acquisition_drum') == s.get('pinger_drum')),
           'reacquisition': count(full, 'reacquisition'),
           'flares_knocked_total': sum(len(s.get('flares_knocked_order') or []) for s in full),
           'flare_order_bonus': sum(1 for s in full if (s.get('flare_order_bonus') or 0) > 0),
           'surfaced': count(full, 'surfaced'), 'square_bonus': count(full, 'square_bonus'),
           'aborts': [s.get('aborted') for s in summaries if s.get('aborted')],
           'gate_touches': sum(s.get('gate_touches') or 0 for s in summaries),
           'wall_floor_touches': sum(s.get('wall_floor_touches') or 0 for s in summaries),
           'obstacle_contacts': sum(s.get('obstacle_contacts') or 0 for s in summaries),
           'fsm_exceptions': sum((s.get('planner_events') or {}).get('fsm_exception', 0) for s in summaries),
           'false_flare_claims': sum(len((s.get('claims_vs_referee') or {}).get('flares_false_claims') or [])
                                     for s in full),
           'false_acquisition_claims': sum(1 for s in full if (s.get('claims_vs_referee') or {}).get('acquisition_claimed')
                                           and not (s.get('claims_vs_referee') or {}).get('acquisition_scored')),
           'false_reacquisition_claims': sum(1 for s in full if (s.get('claims_vs_referee') or {}).get('reacquisition_claimed')
                                             and not (s.get('claims_vs_referee') or {}).get('reacquisition_scored')),
           'orders_covered': sorted({s.get('requested_order') for s in full if s.get('requested_order')}),
           'pinger_drums_covered': sorted({s.get('pinger_drum') for s in full if s.get('pinger_drum')}),
           'mean_points_full_tasks': round(sum(s.get('total_points') or 0 for s in full) / max(1, len(full)), 2),
           'localization_rmse_m': [round(l['rmse_m'], 3) for l in loc],
           'localization_max_m': [round(l['max_m'], 3) for l in loc if l.get('max_m') is not None],
           'nees_fraction_below_chi2_95': [round(l['fraction_nees_below_chi2_95'], 3) for l in loc
                                           if l.get('fraction_nees_below_chi2_95') is not None],
           'mean_nees_2dof': [round(l['mean_nees_2dof'], 3) for l in loc if l.get('mean_nees_2dof') is not None],
           'points_per_run': [s.get('total_points') for s in full],
           'run_time_s': [s.get('run_time_s') for s in full],
           'real_time_factor': [s.get('real_time_factor') for s in summaries if s.get('real_time_factor')],
           'planner_compute_ms_p95': [s.get('planner_compute_ms_p95') for s in summaries if s.get('planner_compute_ms_p95')],
           'end_reasons': {}, 'hold_reasons_total': {}}
    for s in summaries:
        reason = str(s.get('end_reason'))
        agg['end_reasons'][reason] = agg['end_reasons'].get(reason, 0) + 1
        for key, value in (s.get('hold_counts') or {}).items():
            agg['hold_reasons_total'][key] = agg['hold_reasons_total'].get(key, 0) + value
    agg['hold_reasons_total'] = dict(sorted(agg['hold_reasons_total'].items(), key=lambda kv: -kv[1])[:15])
    return agg


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--seeds', type=int, default=20, help='number of seeds per scenario')
    parser.add_argument('--start-seed', type=int, default=1000)
    parser.add_argument('--profile', default='full_tasks', choices=['full_tasks', 'navigation_demo', 'qualification'])
    parser.add_argument('--scenarios', default='nominal', help='comma list of: ' + ', '.join(SCENARIOS))
    parser.add_argument('--order', default='', help='fixed flare order (default: cycle all six)')
    parser.add_argument('--camera-profile', default='default', choices=['default', 'ci'])
    parser.add_argument('--bridge', default='ros_gz', choices=['ros_gz', 'python'])
    parser.add_argument('--wall-limit', type=float, default=5400., help='wall-clock seconds per run')
    parser.add_argument('--launch-arg', action='append', help='extra key:=value passed to the launch file')
    parser.add_argument('--out', default='~/sauvc_mission_runs')
    parser.add_argument('--summarize', default='', help='only (re)build the summary of an existing output folder')
    parser.add_argument('--resume', action='store_true', help='skip runs whose summary.json already exists in --out')
    parser.add_argument('--max-new', type=int, default=0, help='stop after this many new runs (0 = no limit)')
    args = parser.parse_args()
    if args.summarize:
        folder = Path(args.summarize).expanduser()
        summaries = []
        for run in sorted(p for p in folder.iterdir() if p.is_dir()):
            path = run / 'summary.json'
            item = json.loads(path.read_text()) if path.exists() else dict(summarize_run(run), run=run.name)
            summaries.append(item)
        report = {'aggregate': aggregate(summaries), 'runs': summaries}
        (folder / 'mission_summary.json').write_text(json.dumps(report, indent=2, default=str))
        print(json.dumps(report['aggregate'], indent=2))
        return
    out = Path(args.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    summaries = []
    index = new_runs = 0
    for scenario in [s.strip() for s in args.scenarios.split(',') if s.strip()]:
        if scenario not in SCENARIOS:
            raise SystemExit('unknown scenario %s (choose from %s)' % (scenario, ', '.join(SCENARIOS)))
        for k in range(args.seeds):
            seed = args.start_seed + k
            order = args.order or ORDERS[k % len(ORDERS)]
            existing = out / ('%03d_%s_seed%d' % (index, scenario, seed)) / 'summary.json'
            if args.resume and existing.exists():
                summaries.append(json.loads(existing.read_text()))
                print('[run %d] scenario=%s seed=%d: already done (resume)' % (index, scenario, seed), flush=True)
                index += 1
                continue
            if args.max_new and new_runs >= args.max_new:
                index += 1
                continue
            print('[run %d] scenario=%s seed=%d order=%s' % (index, scenario, seed, order), flush=True)
            summary = run_one(args, index, seed, order, scenario)
            new_runs += 1
            summaries.append(summary)
            print('  -> %s | points %s | %s' % (summary.get('stopped_because'), summary.get('total_points'),
                                                  summary.get('end_reason')), flush=True)
            report = {'aggregate': aggregate(summaries), 'runs': summaries}
            (out / 'mission_summary.json').write_text(json.dumps(report, indent=2, default=str))
            index += 1
    print(json.dumps(aggregate(summaries), indent=2))


if __name__ == '__main__':
    main()
