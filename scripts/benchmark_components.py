#!/usr/bin/env python3
"""Synthetic component benchmarks (no ROS, no Gazebo). NOT a pool or competition score.

  python3 scripts/benchmark_components.py [--out validation/component_benchmarks.json] [--quick]

1. Monocular ranging Monte Carlo (floor-contact + known width, near-side sigma):
   bias, spread and the fraction of estimates whose 2-sigma near bound is still
   FARTHER than the truth ("unsafe"), for drums and flares at 2-8 m.
2. Pinger bearing accuracy from synthesized 4-channel PCM: frequency offsets over
   the +-1 kHz manufacturer tolerance, range (SNR), multipath, in-band and
   out-of-band interferers.
3. Drum association on randomized layouts: bearings collected along a transit
   path; how often the selected drum is the pinger drum, how often the result is
   (correctly) ambiguous, and how often a wrong drum would be selected.
4. Reactive avoidance trigger distance vs speed and position uncertainty.
5. Closed-loop braking check: the omnidirectional planner drives toward a thin
   obstacle with latency; minimum footprint clearance reached.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy.acoustics import synthesize, detect_bearing, BearingAssociation  # noqa: E402
from auv_autonomy.geometry import Camera, FRONT_OPTICAL, floor_object_range  # noqa: E402
from auv_autonomy.mapping import avoidance_threshold  # noqa: E402
from auv_autonomy.models import Obstacle  # noqa: E402
from auv_autonomy.planning import choose_omni_velocity, rect_trajectory_clearance  # noqa: E402
from auv_autonomy import scenario as sc  # noqa: E402
from auv_autonomy.vehicle import HULL_LENGTH, HULL_WIDTH, CIRCUMSCRIBED_RADIUS  # noqa: E402


def camera(width, height, hfov=1.9199):
    f = width / 2 / math.tan(hfov / 2)
    return Camera(width, height, [[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], [])


def project_box(cam, centre, radius, height, cam_z, floor):
    pts = np.array([[centre[0] + radius * math.cos(a), centre[1] + radius * math.sin(a), z - cam_z]
                    for a in np.linspace(0, 2 * math.pi, 48) for z in (floor, floor + height)]) @ FRONT_OPTICAL
    pix = cam.project(pts)
    (x0, y0), (x1, y1) = pix.min(axis=0), pix.max(axis=0)
    return np.array([(x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0])


def ranging(trials, rng):
    out = []
    for name, (w, h) in {'400x300': (400, 300), '800x600': (800, 600)}.items():
        cam = camera(w, h)
        up = FRONT_OPTICAL.T @ np.array([0, 0, 1.])
        for obj, radius, height, diameter_visible in (('drum', .30, .30, True), ('flare', .008, .80, False)):
            for distance in (2., 3., 4., 5., 6., 8.):
                errors, unsafe, refused, sigmas = [], 0, 0, []
                for _ in range(trials):
                    cam_z, floor = -.65 + rng.normal(0, .01), -1.45
                    lateral = rng.uniform(-1., 1.)
                    truth = np.array([distance, lateral])
                    box = project_box(cam, truth, radius, height, cam_z, floor)
                    box[:2] += rng.normal(0, 1.5, 2)
                    box[2:] = np.maximum(1., box[2:] + rng.normal(0, 1.5, 2))
                    # measured floor plane: offset noise 2 cm, slope noise 1.5 deg
                    tilt = rng.normal(0, math.radians(1.5), 2)
                    normal_world = np.array([math.sin(tilt[0]), math.sin(tilt[1]), 1.])
                    normal_world /= np.linalg.norm(normal_world)
                    plane = (FRONT_OPTICAL.T @ normal_world, floor - cam_z + rng.normal(0, .02))
                    try:
                        centre, cov, _ = floor_object_range(cam, box, up, plane, radius, height, diameter_visible)
                    except ValueError:
                        refused += 1
                        continue
                    est = (FRONT_OPTICAL @ centre)[:2]
                    rng_true, rng_est = np.linalg.norm(truth), np.linalg.norm(est)
                    ray = est / max(rng_est, 1e-9)
                    sigma = math.sqrt(max(0., float(ray @ (FRONT_OPTICAL @ cov @ FRONT_OPTICAL.T)[:2, :2] @ ray)))
                    errors.append(rng_est - rng_true)
                    sigmas.append(sigma)
                    unsafe += int(rng_est - 2 * sigma > rng_true)
                n = len(errors)
                out.append({'camera': name, 'object': obj, 'distance_m': distance, 'trials': trials,
                            'refused': refused, 'bias_m': round(float(np.mean(errors)), 4) if n else None,
                            'std_m': round(float(np.std(errors)), 4) if n else None,
                            'median_reported_sigma_m': round(float(np.median(sigmas)), 4) if n else None,
                            'unsafe_fraction': round(unsafe / n, 4) if n else None})
    return out


def acoustics(trials, rng):
    rows = []
    cases = [('nominal 3 m', 3., 0., None, True), ('nominal 8 m', 8., 0., None, True), ('far 14 m', 14., 0., None, True),
             ('+1 kHz offset', 6., 1000., None, True), ('-1 kHz offset', 6., -1000., None, True),
             ('no multipath', 6., 0., None, False), ('in-band 44 kHz -6 dB', 6., 0., (44000., .5), True),
             ('out-of-band 40 kHz 0 dB', 6., 0., (40000., 1.), True)]
    for name, distance, offset, interference, multipath in cases:
        errors, valid = [], 0
        for _ in range(trials):
            bearing = rng.uniform(-math.pi, math.pi)
            source = np.array([distance * math.cos(bearing), distance * math.sin(bearing), -1.3])
            position = np.array([0., 0., -.65])
            pcm = synthesize(source, position, np.eye(3), frequency=45000. + offset, snr_db=max(6., 30. - distance * .8),
                             rng=rng, multipath=multipath, floor_z=-1.45, interference=interference)
            result = detect_bearing(pcm, 192000.)
            if result.valid:
                valid += 1
                az = math.atan2(result.direction[1], result.direction[0])
                truth = math.atan2(source[1] - position[1], source[0] - position[0])
                errors.append(abs((az - truth + math.pi) % (2 * math.pi) - math.pi))
        rows.append({'case': name, 'trials': trials, 'detection_rate': round(valid / trials, 3),
                     'median_azimuth_error_deg': round(math.degrees(float(np.median(errors))), 2) if errors else None,
                     'p90_azimuth_error_deg': round(math.degrees(float(np.percentile(errors, 90))), 2) if errors else None})
    return rows


def association(layouts, rng):
    correct = wrong = ambiguous = 0
    for seed in range(layouts):
        layout = sc.generate_layout(5000 + seed)
        drums = [p for p in layout['props'] if p['kind'] in ('red_drum', 'blue_drum')]
        spawn = np.asarray(layout['spawn'][:2])
        zone = dict(layout['target_zone'])
        zone_odom = {'center': list(np.asarray(zone['center']) - spawn), 'length': zone['length'], 'width': zone['width'],
                     'margin': 1.5}
        assoc = BearingAssociation(zone=zone_odom)
        source = np.asarray(layout['pinger_position'][:2]) - spawn
        for i, x in enumerate(np.linspace(12.5, 19.5, 45)):            # transit from the gate toward the mat
            origin = np.array([x, .8 * math.sin(i / 7.)])
            d = source - origin
            angle = math.atan2(d[1], d[0]) + rng.normal(0., math.radians(4.))
            if rng.random() < .1:
                angle += rng.normal(0., math.radians(25.))              # occasional multipath outlier
            assoc.add(origin, [math.cos(angle), math.sin(angle)], math.radians(5.), float(i))
        mapped = [(k + 1, np.asarray([p['x'], p['y']]) - spawn + rng.normal(0, .15, 2), .3)
                  for k, p in enumerate(drums) if p['kind'] == 'red_drum']
        result = assoc.posterior(mapped)
        pinger_id = next(k + 1 for k, p in enumerate(drums) if p.get('pinger'))
        if result['ambiguous']:
            ambiguous += 1
        elif result['best'] == pinger_id:
            correct += 1
        else:
            wrong += 1
    return {'layouts': layouts, 'selected_pinger_drum': correct, 'selected_wrong_drum': wrong,
            'ambiguous_more_data_needed': ambiguous,
            'note': 'bearing noise 4 deg + 10 % multipath outliers; red drum map noise 0.15 m'}


def avoidance():
    rows = []
    for speed in (.10, .20, .35, .50):
        for sigma in (.05, .15, .30):
            rows.append({'speed_m_s': speed, 'position_sigma_m': sigma, 'latency_s': .45,
                         'trigger_centre_to_axis_m': round(avoidance_threshold(speed, .008 + 2 * sigma, CIRCUMSCRIBED_RADIUS,
                                                                               .12, .25, .45, 0., 1.5), 3)})
    return rows


def braking(rng, trials):
    """Closed loop: desired 0.35 m/s straight at a flare 4 m ahead (radius incl. 2 sigma)."""
    results = []
    for _ in range(trials):
        position = np.zeros(2)
        velocity = np.zeros(2)
        flare = np.array([4., rng.uniform(-.15, .15)])
        radius = .008 + 2 * rng.uniform(.03, .12)
        latency, dt = .45, .1
        history = []
        min_clear = np.inf
        for _ in range(300):
            obstacles = [Obstacle(flare - position, radius, 1, 'flare')]
            v, _, ok, _ = choose_omni_velocity(np.array([.35, 0.]), velocity, 0., obstacles, HULL_LENGTH / 2, HULL_WIDTH / 2,
                                               .12, .35, .25, latency)
            history.append(v if ok else np.zeros(2))
            applied = history[-int(latency / dt) - 1] if len(history) > latency / dt else np.zeros(2)
            delta = applied - velocity
            velocity = velocity + delta * min(1., .25 * dt / max(np.linalg.norm(delta), 1e-9))
            position = position + velocity * dt
            clearance, _ = rect_trajectory_clearance([np.zeros(2)], [0.], np.zeros(2), [flare - position], [radius],
                                                     HULL_LENGTH / 2, HULL_WIDTH / 2, .25, 0.)
            min_clear = min(min_clear, float(clearance[0]))
        results.append(min_clear)
    return {'trials': trials, 'min_footprint_clearance_m': round(float(np.min(results)), 4),
            'median_min_clearance_m': round(float(np.median(results)), 4),
            'collisions': int(np.sum(np.asarray(results) <= 0.)),
            'note': 'command delayed by 0.45 s, 0.25 m/s^2 acceleration limit; clearance of the bare hull rectangle'}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', default=str(ROOT / 'validation/component_benchmarks.json'))
    parser.add_argument('--quick', action='store_true')
    args = parser.parse_args()
    rng = np.random.default_rng(2027)
    started = time.time()
    k = .2 if args.quick else 1.
    report = {'scope': 'synthetic component benchmarks; not Gazebo, pool or competition performance',
              'ranging': ranging(int(400 * k), rng), 'acoustics': acoustics(int(150 * k), rng),
              'association': association(int(200 * k), rng), 'avoidance_trigger': avoidance(),
              'braking_closed_loop': braking(rng, int(40 * k))}
    report['runtime_s'] = round(time.time() - started, 1)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ('association', 'braking_closed_loop', 'runtime_s')}, indent=2))
    print('written', args.out)


if __name__ == '__main__':
    main()
