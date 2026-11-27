#!/usr/bin/env python3
"""Headless closed-loop SAUVC attempt (no ROS, no Gazebo): the REAL mission FSM drives a
kinematic XYZ Octagon through a randomized SAUVC 2027 layout.

    python3 scripts/headless_mission.py --seeds 1-20            # summary table
    python3 scripts/headless_mission.py --seed 7 --verbose      # state transitions of one run
    python3 scripts/headless_mission.py --seeds 1-20 --task-order flares_first --json out.json

What is real here: MissionFSM (every state, timeout and retry), the start-frame venue priors
(pool.start_frame_priors), the 2-hydrophone acoustics (synthesize -> detect_tdoa ->
ConeAssociation on the mapped drum tracks), the green-lamp GreenLightDecoder (fed with lamp
intensity samples), OccupancyMap A* routing around tracked props, the winch/magnet geometry
(vehicle.py) and the planner's command shaping (speeds, servo gain).
What is synthesized from the scenario truth: object detections (range / field-of-view limited,
noisy, with odometry drift), the down-camera drum-rim and ball fixes, the up-camera square
markers, the hall sensor, and the vehicle motion (first-order kinematics). It is a LOGIC test
of the whole task sequence, not a physics or vision test - the Gazebo runs remain the
reference (docs/SIMULATOR.md).

Referee (rulebook 2027.4.1, simplified): gate passed with the whole hull between the posts;
ball released over a drum mouth -> lands in that drum (pinger drum / blue drum / other red);
entire hull outside the mat after the drop; ball picked up from the drum after that; golf balls
knocked off in the communicated order; surfaced with the hull centre inside the square; contact
with the orange flare ends the run; any other prop contact is counted.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy import pool, scenario as sc  # noqa: E402
from auv_autonomy.acoustics import synthesize, detect_tdoa, ConeAssociation, HYDROPHONES  # noqa: E402
from auv_autonomy.geometry import yaw_matrix, wrap_angle  # noqa: E402
from auv_autonomy.guidance import RouteFollower  # noqa: E402
from auv_autonomy.mapping import OccupancyMap  # noqa: E402
from auv_autonomy.mission_fsm import MissionFSM, WorldView  # noqa: E402
from auv_autonomy.models import Target  # noqa: E402
from auv_autonomy.optical_comms import GreenLightDecoder, encode_order, lamp_state  # noqa: E402
from auv_autonomy.vehicle import (HULL_LENGTH, HULL_WIDTH, HULL_TOP_Z, CIRCUMSCRIBED_RADIUS, CLAW_AXIS, CLAW_TRAVEL,  # noqa: E402
                                  MAGNET_FACE_IN_STAGE_Z, MAGNET_MAX_GAP, MAGNET_LATERAL_RANGE, BALL_RADIUS,
                                  FRONT_CAMERA_MOUNT, DOWN_CAMERA_MOUNT, UP_CAMERA_MOUNT, base_xy_for_tool,
                                  footprint_corners)

DT = .1
LABELS = {'gate': 'gate', 'orange_flare': 'orange_flare', 'red_flare': 'red_flare', 'yellow_flare': 'yellow_flare',
          'blue_flare': 'blue_flare', 'red_drum': 'red_drum', 'blue_drum': 'blue_drum'}
DETECT_RANGE = {'gate': 12., 'orange_flare': 9., 'red_flare': 6.5, 'yellow_flare': 6.5, 'blue_flare': 6.5,
                'red_drum': 9., 'blue_drum': 9.}
LAMP_CONTRAST = ((0., 70.), (9., 66.), (16., 49.), (20., 21.), (24., 10.), (40., 0.))   # simulated optics (render_lamp)
# Navigation gate as the camera pipeline sees it (localizer_node + geometry.gate_pose): a pose
# needs BOTH posts and the whole gate inside the image (boxes touching the border are dropped),
# a view within ~65 deg of the gate normal and enough range for the post colours; beyond that
# the detector box alone gives 'gate_bbox_approx' (position from the known height, no normal).
FRONT_HALF_HFOV, FRONT_HALF_VFOV = math.radians(40. - 3.), math.radians(32.2 - 2.)


def lamp_contrast(distance):
    d, c = zip(*LAMP_CONTRAST)
    return float(np.interp(distance, d, c))


class Track:
    def __init__(self, tid, label, radius, height, normal=None):
        self.tid, self.label, self.radius, self.height, self.normal = tid, label, radius, height, normal
        self.position, self.weight, self.hits, self.stamp, self.camera = None, 0., 0, -1e9, 'front'

    def update(self, measured, sigma, t, camera='front'):
        self.camera = camera
        w = 1. / sigma ** 2
        self.position = measured if self.position is None else (self.position * self.weight + measured * w) / (self.weight + w)
        self.weight = min(self.weight + w, 4e4)
        self.hits, self.stamp = self.hits + 1, t

    def target(self, method):
        sigma = max(1. / math.sqrt(self.weight), .02)
        return Target(self.label, self.position.copy(), np.eye(3) * sigma ** 2, self.stamp, radius=self.radius,
                      height=self.height, normal=None if self.normal is None else np.r_[self.normal, 0.],
                      method=method, track_id=self.tid, hits=self.hits, camera=self.camera)


class Attempt:
    def __init__(self, seed, task_order='drums_first', team_delay=10., budget=840., verbose=False, lamp=True,
                 operator_delay=None, gate_range=7., gate_flaky=False, gate_pnp_fail=0., detector_rate=None):
        self.seed, self.verbose, self.rng = seed, verbose, np.random.default_rng(seed + 1000)
        self.layout = layout = sc.generate_layout(seed)
        self.spawn = np.asarray(layout['spawn'][:2], float)
        self.s = lambda xy: pool.to_start_frame(xy, self.spawn, 0.)     # nominal_yaw 0 (full profile)
        self.w = lambda xy: np.asarray(xy, float) + self.spawn
        priors = pool.start_frame_priors(self.spawn, 0.)
        arena = {k[len('arena_'):]: v for k, v in priors.items() if k.startswith('arena_')}
        arena.update(pool_bounds=priors['pool_bounds'], target_zone_length=8., target_zone_width=2.,
                     task_order=task_order, cruise_speed=.45, magnetic_gripper=True, gripper_fingers=False,
                     front_camera_x=FRONT_CAMERA_MOUNT[0], gate_search_half_width=5.5, listen_range=16.,
                     listen_range_close=9., listen_time=30. if operator_delay is None else 120.,
                     altitude_measures_drum_floor=True)
        self.fsm = MissionFSM('full_tasks', arena, .65, budget)
        self.grid, self.follower, self.path, self.path_key, self.path_time = OccupancyMap(priors['pool_bounds']), \
            RouteFollower(), [], None, -1e9
        # truth (start frame)
        self.props = []
        for p in layout['props']:
            if p['kind'] in ('qualification_gate', 'surfacing_square', 'target_mat', 'unknown_obstacle'):
                continue
            q = dict(p)
            q['xy'] = self.s([p['x'], p['y']])
            self.props.append(q)
        self.drums = [p for p in self.props if p['kind'] in ('red_drum', 'blue_drum')]
        for d in self.drums:
            d['rim_z'] = d['z'] + d['height']
        self.golf = {b['flare']: dict(b, xy=self.s([b['x'], b['y']]), on_top=True) for b in layout['golf_balls']}
        sq = layout['surfacing_square']
        self.square = {'xy': self.s([sq['x'], sq['y']]), 'yaw': sq.get('yaw', 0.), 'size': sq.get('size', 2.)}
        light = layout['topside_light']
        self.lamp_xy, self.lamp_z = self.s(light['position'][:2]), light['position'][2]
        self.order = layout['flare_order']
        self.lamp_enabled, self.team_delay, self.lamp_start = lamp, team_delay, None
        # operator_delay: comms_mode:=manual - a person switches the lamp this many seconds
        # after the vehicle starts listening (nothing is sent before)
        self.operator_delay = operator_delay
        self.pinger = next(d for d in self.drums if d.get('pinger'))
        self.pinger_source_world = np.r_[self.w(self.pinger['xy']), self.pinger['z'] + .06]
        # vehicle truth + odometry drift
        self.xy, self.yaw, self.depth = np.zeros(2), float(layout.get('spawn_yaw', 0.)), .03
        self.velocity, self.drift = np.zeros(2), np.zeros(2)
        self.extension, self.magnet = 0., True
        self.ball = {'attached': True, 'xy': None, 'z': None, 'drum': None}
        self.tracks, self.next_tid = {}, 20
        # gate camera model: PnP range, per-run range-scale bias (monocular), track fragmentation
        self.gate_range, self.gate_bias = gate_range, float(self.rng.uniform(-.06, .06))
        self.gate_last_pnp, self.gate_detections = -1e9, 0
        # --gate-flaky: the detector misses the gate in bursts (2-8 s blackouts, ~1 every 7 s) and the
        # long-range bias doubles - the "found it, lost it" case seen in Gazebo
        self.gate_flaky, self.gate_blackout_until = gate_flaky, -1.
        # --gate-pnp-fail: share of frames where the box is found but the post keypoints / fit fail
        self.gate_pnp_fail = float(gate_pnp_fail)
        # --detector-rate: front-camera frames the detector processes per second (camera_profile ci:
        # 5 Hz shared by three cameras, the front one ~3 Hz); None = every simulation step
        self.detector_period, self.gate_frame_t = (1. / detector_rate if detector_rate else 0.), -1e9
        if gate_flaky:
            self.gate_bias *= 2.
        self.association = ConeAssociation(zone={'center': list(arena['target_zone_xy']), 'width': 2., 'length': 8.},
                                           source_z=self.pinger['z'] + .06)
        self.decoder, self.order_text = GreenLightDecoder(), None
        self.t, self.last_ping = 0., -1.
        self.result = {'seed': seed, 'order': self.order, 'navigation': False, 'drop': None, 'zone_exit': False,
                       'reacquired': False, 'flares': [], 'flares_in_order': False, 'surfaced_in_square': False,
                       'surfaced': False, 'orange_contact': False, 'contacts': 0, 'order_decoded_t': None,
                       'states': [], 'end': None, 'time': None, 'drop_t': None, 'zone_exit_t': None,
                       'reacquired_t': None, 'listen_t': None, 'lamp_on_t': None, 'first_flare_t': None,
                       'gate_first_seen_t': None, 'gate_t': None, 'gate_searches': 0, 'gate_contact': False}
        self.contact_with = set()

    # ── geometry ───────────────────────────────────────────────────────
    def odom_xy(self):
        return self.xy + self.drift

    def to_base(self, xy, z):
        """Truth point (start frame) -> base frame."""
        r = yaw_matrix(self.yaw)
        return r.T @ np.r_[np.asarray(xy, float) - self.xy, z + self.depth]

    def visible(self, xy, z, camera, max_range, fov=math.radians(40), vfov=math.radians(31)):
        mount = {'front': FRONT_CAMERA_MOUNT, 'back': (-.3, 0., 0.)}[camera]
        r = yaw_matrix(self.yaw)
        cam = np.r_[self.xy, -self.depth] + r @ np.asarray(mount)
        d = np.r_[np.asarray(xy, float), z] - cam
        rng = float(np.linalg.norm(d[:2]))
        if rng > max_range or rng < .25:
            return False
        heading = self.yaw + (0. if camera == 'front' else math.pi)
        bearing = wrap_angle(math.atan2(d[1], d[0]) - heading)
        return abs(bearing) < fov and abs(math.atan2(d[2], rng)) < vfov + .35

    # ── perception ─────────────────────────────────────────────────────
    def track_for(self, prop):
        key = prop['name']
        if key not in self.tracks:
            normal = None
            if prop['kind'] == 'gate':
                normal = np.array([math.cos(prop['yaw']), math.sin(prop['yaw'])])
                if normal[0] < 0:
                    normal = -normal
            height = prop.get('height', .8)
            self.tracks[key] = Track(self.next_tid, LABELS[prop['kind']], prop.get('radius', .05), height, normal)
            self.next_tid += 1
        return self.tracks[key]

    def gate_measurement(self, p):
        """Front-camera gate measurement, or None (see FRONT_HALF_HFOV above)."""
        if self.t - self.gate_frame_t < self.detector_period - 1e-9:
            return None
        self.gate_frame_t = self.t
        if self.gate_flaky:
            if self.t < self.gate_blackout_until:
                return None
            if self.rng.random() < .15 * DT:
                self.gate_blackout_until = self.t + float(self.rng.uniform(2., 8.))
                return None
        r = yaw_matrix(self.yaw)
        cam = np.r_[self.xy, -self.depth] + r @ np.asarray(FRONT_CAMERA_MOUNT)
        normal = np.array([math.cos(p['yaw']), math.sin(p['yaw'])])
        tangent = np.array([-normal[1], normal[0]])
        rng_c = float(np.linalg.norm(p['xy'] - cam[:2]))
        if rng_c > self.gate_range + 3. or rng_c < .3:
            return None
        feet_in, tops_elevation = True, []
        for side in (-1., 1.):
            post = p['xy'] + side * p['span'] / 2 * tangent
            d = post - cam[:2]
            if abs(wrap_angle(math.atan2(d[1], d[0]) - self.yaw)) > FRONT_HALF_HFOV:
                return None
            ahead = float(d @ np.array([math.cos(self.yaw), math.sin(self.yaw)]))
            if ahead < .3:
                return None
            top = math.atan2(p['z'] + p['height'] - cam[2], ahead)
            if abs(top) > FRONT_HALF_VFOV:
                return None                     # top bar out of view: the box is cut at the top
            tops_elevation.append(abs(top))
            feet_in &= abs(math.atan2(p['z'] - cam[2], ahead)) <= FRONT_HALF_VFOV
        sight = (p['xy'] - cam[:2]) / rng_c
        method = None
        if rng_c <= self.gate_range and abs(float(sight @ normal)) > .42:
            if feet_in:
                method = 'gate_structural_keypoints_pnp'     # whole gate in the image: 4-point PnP
            elif min(tops_elevation) >= .07:
                method = 'gate_post_tops'                    # feet cut off: tops on the bar + span
            if method is not None and self.rng.random() < self.gate_pnp_fail:
                method = None                                # keypoints failed: a box only
        if method is not None:
            if self.rng.random() > float(np.clip(.95 - .6 * (rng_c / self.gate_range) ** 2, .3, .95)):
                return None
            sigma = (.04 + .035 * rng_c) if method == 'gate_structural_keypoints_pnp' else (.05 + .045 * rng_c)
            centre = cam[:2] + (1. + self.gate_bias) * (p['xy'] - cam[:2])
            return method, centre + self.rng.normal(0., sigma, 2), sigma
        if not feet_in or self.rng.random() > .5:
            return None                          # a box cut by the image bottom is dropped
        sigma = .08 * rng_c
        return 'gate_bbox_approx', p['xy'] + self.rng.normal(0., sigma, 2), sigma

    def perceive(self):
        t, odom = self.t, self.odom_xy()
        targets, relative, balls = [], [], []
        for p in self.props:
            kind = p['kind']
            if kind == 'gate':
                m = self.gate_measurement(p)
                if m is None:
                    continue
                method, xy, sigma = m
                key = 'gate_approx' if method == 'gate_bbox_approx' else 'gate'
                if key == 'gate':
                    # the tracker re-initialises a gate track now and then after a long gap
                    if t - self.gate_last_pnp > 4. and 'gate' in self.tracks and self.rng.random() < .5:
                        self.tracks['gate_old_%d' % self.next_tid] = self.tracks.pop('gate')
                    self.gate_last_pnp = t
                    self.gate_detections += 1
                if key not in self.tracks:
                    normal = None
                    if key == 'gate':
                        yaw = p['yaw'] + float(self.rng.normal(0., .05))
                        normal = np.array([math.cos(yaw), math.sin(yaw)])
                        normal = normal if normal[0] > 0 else -normal
                    self.tracks[key] = Track(self.next_tid, 'gate', p['radius'], p['height'], normal)
                    self.tracks[key].method = method
                    self.next_tid += 1
                self.tracks[key].update(np.r_[xy - self.xy + odom, p['z'] + p['height'] / 2], sigma, t)
                self.tracks[key].method = method
                continue
            centre_z = p['z'] + p.get('height', 1.) / 2 if kind != 'gate' else -.75
            seen = any(self.visible(p['xy'], centre_z, cam, DETECT_RANGE[kind]) for cam in ('front', 'back'))
            if seen:
                truth = np.r_[p['xy'], centre_z]
                rng = float(np.linalg.norm(p['xy'] - self.xy))
                sigma = .03 + .015 * rng
                measured = np.r_[truth[:2] - self.xy + odom, truth[2]] + self.rng.normal(0., sigma, 3) * [1, 1, .3]
                self.track_for(p).update(measured, sigma, t)
        for key, track in self.tracks.items():
            if track.position is None:
                continue
            method = getattr(track, 'method', None) or ('gate_structural_keypoints_pnp' if track.label == 'gate' else (
                'floor_contact' if track.label.endswith('drum') else 'stereo_free'))
            if t - track.stamp > 30. and track.label == 'gate':
                continue
            targets.append(track.target(method))
        gate = None      # planner best_gate(): validated pose, >= 3 hits, < 30 s, nearest
        gates = [g for g in targets if g.label == 'gate' and g.normal is not None and g.hits >= 3 and t - g.stamp < 30.
                 and g.method in ('gate_structural_keypoints_pnp', 'gate_post_tops')]
        if gates:
            gate = min(gates, key=lambda g: np.linalg.norm(g.position[:2] - odom))
        # down camera: drum rims and the payload ball (base frame, no odometry)
        altitude_cam = self.floor_depth() - self.depth + DOWN_CAMERA_MOUNT[2]
        for d in self.drums:
            rel = self.to_base(d['xy'], d['rim_z'] - .15)
            cam_alt = (-self.depth + DOWN_CAMERA_MOUNT[2]) - d['rim_z']
            if cam_alt > .1 and np.hypot(rel[0] - DOWN_CAMERA_MOUNT[0], rel[1]) < 1.0 * cam_alt + d['radius']:
                # (part of) the drum in the down image: the detector updates its track
                measured = np.r_[d['xy'] - self.xy + odom, d['rim_z'] - .15] + self.rng.normal(0., .02, 3)
                self.track_for(d).update(measured, .03, t, camera='down')
            if cam_alt > .1 and np.hypot(rel[0] - DOWN_CAMERA_MOUNT[0], rel[1]) + d['radius'] < 1.0 * cam_alt + .05:
                noise = self.rng.normal(0., .004, 3)
                relative.append(Target(LABELS[d['kind']], rel + noise, np.eye(3) * .005 ** 2, t, radius=d['radius'],
                                       height=d['height'], camera='down', method='overhead_colour_disc',
                                       track_id=self.track_for(d).tid, hits=5))
        if not self.ball['attached'] and self.ball['xy'] is not None:
            rel = self.to_base(self.ball['xy'], self.ball['z'])
            cam_alt = (-self.depth + DOWN_CAMERA_MOUNT[2]) - self.ball['z']
            if cam_alt > .05 and np.hypot(rel[0] - DOWN_CAMERA_MOUNT[0], rel[1]) < 1.1 * cam_alt:
                odom_ball = self.ball['xy'] - self.xy + odom
                balls.append({'label': 'payload_ball', 'context': 'drum' if self.ball['drum'] else 'floor',
                              'colour': '', 'camera': 'down', 'stamp': t, 'confidence': .9,
                              'base': (rel + self.rng.normal(0., .003, 3)).tolist(),
                              'camera_base': list(DOWN_CAMERA_MOUNT), 'xy': odom_ball.tolist(), 'z': self.ball['z']})
        # golf balls on the flare tops (front camera)
        for flare, b in self.golf.items():
            if not b['on_top'] or not self.visible(b['xy'], b['z'], 'front', 3.2, vfov=math.radians(45)):
                continue
            cam = np.r_[self.xy, -self.depth] + yaw_matrix(self.yaw) @ np.asarray(FRONT_CAMERA_MOUNT)
            if np.linalg.norm(b['xy'] - cam[:2]) < .45:
                continue
            odom_ball = b['xy'] - self.xy + odom + self.rng.normal(0., .02, 2)
            balls.append({'label': 'golf_ball', 'context': 'flare_top', 'colour': flare.split('_')[0], 'camera': 'front',
                          'stamp': t, 'confidence': .9, 'xy': odom_ball.tolist(), 'z': b['z'],
                          'base': self.to_base(b['xy'], b['z']).tolist(),
                          'camera_xyz': np.r_[cam[:2] - self.xy + odom, cam[2]].tolist()})
        return targets, gate, relative, balls, altitude_cam

    def floor_depth(self):
        return pool.floor_depth(self.w(self.xy)[1])

    def square_view(self):
        centre = self.square['xy']
        odom_centre = centre - self.xy + self.odom_xy()
        up = np.r_[self.xy, -self.depth] + yaw_matrix(self.yaw) @ np.asarray(UP_CAMERA_MOUNT)
        half = self.square['size'] / 2
        markers = [centre + [mx, my] for mx in (-half, 0., half) for my in (-half, 0., half) if (mx, my) != (0., 0.)]
        if self.depth > .45 and min(np.linalg.norm(m - up[:2]) for m in markers) < .35:
            return {'centre': (odom_centre + self.rng.normal(0., .03, 2)).tolist(), 'yaw': 0., 'std': .06,
                    'stamp': self.t, 'camera': 'up', 'method': 'marker correction'}
        if self.visible(centre, -.2, 'front', 9.) or np.linalg.norm(centre - self.xy) < 2.5:
            return {'centre': (odom_centre + self.rng.normal(0., .12, 2)).tolist(), 'yaw': 0., 'std': .3,
                    'stamp': self.t, 'camera': 'front'}
        return None

    # ── acoustics and the lamp ─────────────────────────────────────────
    def ping(self):
        if self.t - self.last_ping < 1. or self.depth < .3:
            return
        self.last_ping = self.t
        rotation = yaw_matrix(self.yaw)
        position_world = np.r_[self.w(self.xy), -self.depth]
        pcm = synthesize(self.pinger_source_world, position_world, rotation, rng=self.rng, snr_db=22.,
                         floor_z=-pool.floor_depth(position_world[1]), array=HYDROPHONES)
        m = detect_tdoa(pcm, 192000)
        if m.valid:
            origin = np.r_[self.odom_xy(), -self.depth] + rotation @ HYDROPHONES.mean(axis=0)
            self.association.add(origin, rotation @ m.baseline, m.kappa, m.sigma, self.t)

    def acoustic_view(self, targets):
        drums = [(tg.track_id, tg.position, math.sqrt(tg.covariance[0, 0])) for tg in targets
                 if tg.label.endswith('drum') and tg.hits >= 3]
        if not drums or not self.association.measurements:
            return {'association': {}, 'ambiguous': True, 'bearing': None}
        key = (len(self.association.measurements), len(drums))
        if getattr(self, '_acoustic_key', None) == key and self.t - self._acoustic_time < 2.:
            return self._acoustic_cache                  # the estimator publishes at the ping rate
        result = self.association.posterior(drums)
        self._acoustic_key, self._acoustic_time = key, self.t
        self._acoustic_cache = {'association': {int(k): float(v) for k, v in result['posterior'].items()},
                                'ambiguous': bool(result['ambiguous']), 'bearing': None}
        return self._acoustic_cache

    def lamp_sample(self):
        if not self.lamp_enabled or self.lamp_start is None or self.t < self.lamp_start:
            on = False
        else:
            on = lamp_state(encode_order(self.order), self.t, self.lamp_start)
        if not self.visible(self.lamp_xy, self.lamp_z, 'front', 40., fov=math.radians(38)) and \
                not self.visible(self.lamp_xy, self.lamp_z, 'back', 40., fov=math.radians(38)):
            return
        contrast = lamp_contrast(float(np.linalg.norm(self.lamp_xy - self.xy)))
        for order in self.decoder.add(self.t, 20. + (contrast if on else 0.) + self.rng.normal(0., 3.)):
            if self.order_text is None:
                self.result['order_decoded_t'] = round(self.t, 1)
            self.order_text = order

    # ── manipulator and physics ────────────────────────────────────────
    def magnet_face(self):
        stage = np.r_[self.xy, -self.depth] + yaw_matrix(self.yaw) @ np.r_[CLAW_AXIS[:2], CLAW_AXIS[2] - self.extension]
        return stage + [0., 0., MAGNET_FACE_IN_STAGE_Z]

    def manipulator_physics(self, goal):
        target = float(np.clip(goal.get('extension', 0.), 0., CLAW_TRAVEL)) if goal else 0.
        self.extension += float(np.clip(target - self.extension, -.12 * DT, .12 * DT))
        self.magnet = bool(self.fsm.magnet_enabled)
        face = self.magnet_face()
        if self.ball['attached'] and not self.magnet:
            self.ball['attached'] = False
            centre = face[:2]
            drum = next((d for d in self.drums if np.linalg.norm(centre - d['xy']) < d['radius'] - BALL_RADIUS), None)
            if drum is not None and face[2] - 2 * BALL_RADIUS < drum['rim_z'] + .02:
                self.ball.update(xy=drum['xy'] + np.clip(centre - drum['xy'], -.15, .15), z=drum['z'] + BALL_RADIUS,
                                 drum=drum['name'])
                if self.result['drop'] is None:
                    self.result['drop'] = 'pinger drum' if drum.get('pinger') else (
                        'blue drum' if drum['kind'] == 'blue_drum' else 'red drum (no pinger)')
            else:
                self.ball.update(xy=centre.copy(), z=-pool.floor_depth(self.w(centre)[1]) + BALL_RADIUS, drum=None)
                if self.result['drop'] is None:
                    self.result['drop'] = 'missed (ball on the pool floor)'
        elif not self.ball['attached'] and self.magnet and self.ball['xy'] is not None:
            top = self.ball['z'] + BALL_RADIUS
            if 0. <= face[2] - top <= MAGNET_MAX_GAP and np.linalg.norm(face[:2] - self.ball['xy']) <= MAGNET_LATERAL_RANGE:
                self.ball['attached'] = True
                if self.result['zone_exit'] and self.ball['drum']:
                    self.result['reacquired'] = True
                self.ball['drum'] = None
        return {'extension': self.extension, 'finger_positions': [], 'fingers_closed': True,
                'fingers_open': not self.magnet, 'ball_present': self.ball['attached'], 'visual_possession': False,
                'visual_check_available': False, 'stalled': False,
                'state': 'HOLDING_BALL' if self.ball['attached'] else 'EMPTY', 'last_event': ''}

    def referee(self, previous_xy):
        corners = footprint_corners(self.xy, self.yaw)
        gate = next(p for p in self.props if p['kind'] == 'gate')
        normal = np.array([math.cos(gate['yaw']), math.sin(gate['yaw'])])
        normal = normal if normal[0] > 0 else -normal
        tangent = np.array([-normal[1], normal[0]])
        if not self.result['navigation']:
            along = (corners - gate['xy']) @ normal
            lateral = float((self.xy - gate['xy']) @ tangent)
            if along.min() > 0. and float((previous_xy - gate['xy']) @ normal) <= HULL_LENGTH / 2 + .3 and abs(lateral) < .75:
                self.result['navigation'] = True
                if self.operator_delay is None:
                    self.lamp_start = self.t + self.team_delay
        # contacts: hull rectangle vs prop discs (vertical overlap)
        top, bottom = -self.depth + HULL_TOP_Z, -self.depth - .27
        for p in self.props:
            discs = []
            if p['kind'] == 'gate':
                discs = [(p['xy'] + s * .77 * tangent, .03) for s in (-1., 1.)]
            elif p['kind'] in ('orange_flare', 'red_flare', 'yellow_flare', 'blue_flare', 'red_drum', 'blue_drum'):
                if p['z'] + p['height'] < bottom or p['z'] > top:
                    continue
                discs = [(p['xy'], p['radius'])]
            for centre, radius in discs:
                local = yaw_matrix(self.yaw)[:2, :2].T @ (centre - self.xy)
                dx, dy = max(abs(local[0]) - HULL_LENGTH / 2, 0.), max(abs(local[1]) - HULL_WIDTH / 2, 0.)
                inside = math.hypot(dx, dy) < radius
                key = p['name'] + str(centre[0])
                if inside and key not in self.contact_with:
                    self.contact_with.add(key)
                    if p['kind'] == 'gate':
                        self.result['gate_contact'] = True
                    if p['kind'] == 'orange_flare':
                        self.result['orange_contact'] = True
                    elif p['kind'].endswith('_flare'):
                        ball = self.golf.get(p['kind'])
                        if ball and ball['on_top'] and np.linalg.norm(self.velocity) > .02:
                            ball['on_top'] = False
                            self.result['flares'].append(p['kind'].split('_')[0][0].upper())
                    else:
                        self.result['contacts'] += 1
                elif not inside:
                    self.contact_with.discard(key)
        if self.ball['xy'] is not None and not self.result['zone_exit'] and self.result['drop'] and \
                self.result['drop'] != 'missed (ball on the pool floor)':
            # whole hull outside the TRUE mat (not the vehicle's prior): a mat axis separates them
            zone = self.layout['target_zone']
            rel = corners - self.s(zone['center'])
            c, sn = math.cos(zone['yaw']), math.sin(zone['yaw'])
            across, along = rel @ np.array([c, sn]), rel @ np.array([-sn, c])
            hw, hl = zone['width'] / 2, zone['length'] / 2
            if np.all(across > hw) or np.all(across < -hw) or np.all(along > hl) or np.all(along < -hl):
                self.result['zone_exit'] = True

    # ── motion (planner command shaping, simplified) ─────────────────────
    def command(self, intent, targets):
        odom = self.odom_xy()
        goal = None
        if intent.tool_goal is not None:
            goal = base_xy_for_tool(np.asarray(intent.tool_goal, float), intent.yaw if intent.yaw is not None else self.yaw)
        elif intent.goal is not None:
            goal = np.asarray(intent.goal, float)
        mode = intent.motion
        max_speed = .45 if intent.max_speed is None else min(.45, intent.max_speed)
        if mode in ('precision', 'manipulation', 'retreat'):
            max_speed = min(max_speed, .12 if mode != 'manipulation' else .08)
        desired = np.zeros(2)
        if goal is not None and mode != 'hold':
            b = self.fsm.arena['pool_bounds']
            goal = np.clip(goal, [b[0] + .7, b[2] + .7], [b[1] - .7, b[3] - .7])
            distance = float(np.linalg.norm(goal - odom))
            waypoint = goal
            routed = False
            if not (intent.direct or distance < 1.5 or mode in ('manipulation', 'bump', 'retreat', 'gate')):
                circles = [(tg.position[:2], tg.radius) for tg in targets if tg.label != 'gate'
                           and not (tg.label.endswith('drum') and -self.depth - .27 > tg.position[2] + tg.height / 2 + .1)]
                gate = [tg for tg in targets if tg.label == 'gate' and tg.normal is not None]
                for g in gate:
                    n = g.normal[:2] / max(np.linalg.norm(g.normal[:2]), 1e-9)
                    for sgn in (-1., 1.):
                        circles.append((g.position[:2] + sgn * .77 * np.array([-n[1], n[0]]), .05))
                blocked = self.grid.blocked(CIRCUMSCRIBED_RADIUS + .12, circles, [])
                cell = self.grid.cell(odom)
                if self.grid.inside(cell) and blocked[cell]:
                    blocked = self.grid.escape_mask(blocked, odom, 1.0, self.grid.blocked(.15, circles, []))
                key = (intent.state, tuple(np.round(goal, 1)))
                if not self.path or self.path_key != key or self.t - self.path_time > 3.:
                    self.path = self.grid.astar(odom, goal, blocked, goal_tolerance=1.2) or []
                    if self.path:
                        self.path.append(goal.copy())
                    self.follower.reset(self.path)
                    self.path_key, self.path_time = key, self.t
                waypoint = self.follower.waypoint(odom, .65, self.grid, blocked) if self.path else goal
                waypoint = goal if waypoint is None else waypoint
                routed = bool(self.path)
            to_wp = np.asarray(waypoint) - odom
            d_wp = float(np.linalg.norm(to_wp))
            if mode in ('precision', 'manipulation', 'retreat', 'bump'):
                desired = to_wp * (.9 if mode != 'manipulation' else .7)
            else:
                envelope = min(max_speed, math.sqrt(2 * .25 * max(0., distance - .03)), .9 * distance + .02)
                desired = to_wp / max(d_wp, 1e-6) * envelope if d_wp > .02 else np.zeros(2)
            speed = float(np.linalg.norm(desired))
            if speed > max_speed:
                desired *= max_speed / speed
            heading_goal = intent.yaw                       # planner heading policy (face travel, turn first)
            if mode == 'cruise' and getattr(intent, 'face_travel', True) and distance > 2.5 and d_wp > .3:
                ahead = self.follower.point_at(self.follower.progress + 2.) if routed else goal
                to_ahead = np.asarray(ahead, float) - odom
                if float(np.linalg.norm(to_ahead)) < .5:
                    to_ahead = to_wp
                heading_goal = math.atan2(to_ahead[1], to_ahead[0])
            self._heading_goal = heading_goal
            if heading_goal is not None:
                error = abs(wrap_angle(heading_goal - self.yaw))
                if mode != 'manipulation' and error > .35:
                    desired *= max(.05, 1. - (error - .35) / .65)
        if intent.tool_error_body is not None and mode == 'manipulation':
            body = np.asarray(intent.tool_error_body, float) * .7
            speed = float(np.linalg.norm(body))
            if speed > max_speed:
                body *= max_speed / speed
            desired = yaw_matrix(self.yaw)[:2, :2] @ body
        heading_goal = getattr(self, '_heading_goal', intent.yaw) if goal is not None and mode != 'hold' else intent.yaw
        self._heading_goal = None
        yaw_rate = 0. if heading_goal is None else float(np.clip(1. * wrap_angle(heading_goal - self.yaw), -.35, .35))
        depth_rate = 0. if intent.depth is None else float(np.clip(.8 * (intent.depth - self.depth), -.25, .25))
        return desired, yaw_rate, depth_rate

    def step_motion(self, desired, yaw_rate, depth_rate):
        accel = .2 * DT
        self.velocity += np.clip(desired - self.velocity, -accel, accel)
        previous = self.xy.copy()
        self.xy = self.xy + self.velocity * DT
        # pool walls
        b = self.fsm.arena['pool_bounds']
        self.xy = np.clip(self.xy, [b[0] + .3, b[2] + .3], [b[1] - .3, b[3] - .3])
        self.yaw = wrap_angle(self.yaw + yaw_rate * DT)
        floor = self.floor_depth()
        self.depth = float(np.clip(self.depth + depth_rate * DT, 0., floor - .3))
        # odometry drift: 0.4 % of the distance travelled, random direction
        moved = float(np.linalg.norm(self.xy - previous))
        self.drift += self.rng.normal(0., .004 * moved + 1e-5, 2)
        return previous

    def surfacing(self):
        """Hull at the surface: inside the Surfacing Square (hull centre within the 2 m frame)?"""
        self.result['surfaced'] = True
        local = yaw_matrix(-self.square['yaw'])[:2, :2] @ (self.xy - self.square['xy'])
        self.result['surfaced_in_square'] = bool(np.all(np.abs(local) < self.square['size'] / 2))
        return self.fsm.state in ('ASCEND_SQUARE', 'SURFACE', 'FINISHED')

    # ── run ────────────────────────────────────────────────────────────
    def run(self, max_time=900.):
        fsm = self.fsm
        fsm.start(0.)
        manip = self.manipulator_physics({'extension': 0.})
        last_state = None
        while self.t < max_time:
            targets, gate, relative, balls, altitude = self.perceive()
            self.ping()
            self.lamp_sample()
            order = None
            if self.order_text and fsm.task['navigation']:
                order = [{'R': 'red_flare', 'Y': 'yellow_flare', 'B': 'blue_flare'}[c] for c in self.order_text.split('-')]
            view = WorldView(now=self.t, position=np.r_[self.odom_xy(), -self.depth], yaw=self.yaw,
                             velocity=self.velocity.copy(), localization_ok=True,
                             sigma=float(np.linalg.norm(self.drift)) + .05, depth=self.depth, altitude=altitude,
                             targets=targets, gate=gate, balls=[b for b in balls if b.get('xy') is not None],
                             balls_base=balls, relative=relative, mat=None, square=self.square_view(),
                             acoustic=self.acoustic_view(targets), manipulator=manip, flare_order=order,
                             mission_elapsed=self.t)
            intent = fsm.step(view)
            if fsm.state != last_state:
                self.result['states'].append((round(self.t, 1), fsm.state))
                if fsm.state == 'SEARCH_GATE':
                    self.result['gate_searches'] += 1
                if fsm.state == 'LISTEN_ORDER' and self.result['listen_t'] is None:
                    self.result['listen_t'] = round(self.t, 1)
                    if self.operator_delay is not None and self.lamp_start is None:
                        self.lamp_start = self.t + self.operator_delay
                        self.result['lamp_on_t'] = round(self.lamp_start, 1)
                if self.verbose:
                    reason = fsm.log[-1]['reason'] if fsm.log else ''
                    print('%7.1f  %-20s %s' % (self.t, fsm.state, reason))
                last_state = fsm.state
            if fsm.state in ('FINISHED', 'ESTOP', 'ABORT_HOLD'):
                break
            desired, yaw_rate, depth_rate = self.command(intent, targets)
            previous = self.step_motion(desired, yaw_rate, depth_rate)
            manip = self.manipulator_physics(intent.manipulator)
            self.referee(previous)
            for key in ('drop', 'zone_exit', 'reacquired'):
                if self.result[key] and self.result[key + '_t'] is None:
                    self.result[key + '_t'] = round(self.t, 1)
            if self.gate_detections and self.result['gate_first_seen_t'] is None:
                self.result['gate_first_seen_t'] = round(self.t, 1)
            if self.result['navigation'] and self.result['gate_t'] is None:
                self.result['gate_t'] = round(self.t, 1)
            if self.result['flares'] and self.result['first_flare_t'] is None:
                self.result['first_flare_t'] = round(self.t, 1)
            if self.result['orange_contact']:
                self.result['end'] = 'orange flare contact (run ends)'
                break
            if self.depth < .05 and self.t > 30. and self.surfacing():
                break
            self.t += DT
        if self.depth < .1:
            self.surfacing()
        self.result['time'] = round(self.t, 1)
        self.result['end'] = self.result['end'] or fsm.state
        expected = self.order.replace('-', '')
        self.result['flares_in_order'] = ''.join(self.result['flares']) == expected
        gate = next(p for p in self.props if p['kind'] == 'gate')
        self.result['gate_offset'] = float(gate['xy'][1])
        # rule order: drop -> leave the mat -> pick up, and (wait for the lamp ->) flares after
        # or before that block, as the task order says
        drums = [self.result[k] for k in ('drop_t', 'zone_exit_t', 'reacquired_t')]
        flares = [self.result['first_flare_t']]
        if self.operator_delay is not None:
            flares = [self.result['listen_t'], self.result['lamp_on_t']] + flares
        chain = flares + drums if self.fsm.arena.get('task_order') == 'flares_first' else drums + flares
        self.result['sequence_ok'] = all(v is not None for v in chain) and \
            all(a <= b for a, b in zip(chain[:-1], chain[1:]))
        self.result['fsm_task'] = {k: (v if isinstance(v, (str, bool, type(None), int, float)) else str(v))
                                   for k, v in fsm.task.items() if k != 'flares'}
        return self.result


def parse_seeds(text):
    seeds = []
    for part in text.split(','):
        if '-' in part:
            a, b = part.split('-')
            seeds += list(range(int(a), int(b) + 1))
        elif part:
            seeds.append(int(part))
    return seeds


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--seed', type=int)
    parser.add_argument('--seeds', default='1-10')
    parser.add_argument('--task-order', default='drums_first', choices=('drums_first', 'flares_first'))
    parser.add_argument('--team-delay', type=float, default=10.)
    parser.add_argument('--no-lamp', action='store_true', help='the team never switches the lamp on')
    parser.add_argument('--gate-range', type=float, default=7.,
                        help='range [m] up to which the camera gets a gate pose (water clarity); boxes to +3 m')
    parser.add_argument('--detector-rate', type=float, default=None,
                        help='front-camera detector frames per second (Gazebo ci profile ~3)')
    parser.add_argument('--gate-pnp-fail', type=float, default=0.,
                        help='share of gate views where the box is found but the 3-D fit fails (0-1)')
    parser.add_argument('--gate-flaky', action='store_true',
                        help='gate detector blackouts of 2-8 s and a doubled long-range bias (stress test)')
    parser.add_argument('--operator-delay', type=float, default=None,
                        help='manual lamp: a person switches it on this many s after the vehicle starts listening')
    parser.add_argument('--verbose', action='store_true')
    parser.add_argument('--json', default='')
    args = parser.parse_args()
    seeds = [args.seed] if args.seed is not None else parse_seeds(args.seeds)
    results = []
    print('seed order  gate drop                 exit reacq flares   square time  end')
    for seed in seeds:
        r = Attempt(seed, args.task_order, args.team_delay, verbose=args.verbose, lamp=not args.no_lamp,
                    operator_delay=args.operator_delay, gate_range=args.gate_range, gate_flaky=args.gate_flaky,
                    gate_pnp_fail=args.gate_pnp_fail, detector_rate=args.detector_rate).run()
        results.append(r)
        print('%4d %s  %-4s %-20s %-4s %-5s %-8s %-6s %5.0f  %s' % (
            seed, r['order'], 'yes' if r['navigation'] else 'NO', (r['drop'] or 'none')[:20],
            'yes' if r['zone_exit'] else 'no', 'yes' if r['reacquired'] else 'no',
            ('-'.join(r['flares']) or '-') + (' ok' if r['flares_in_order'] else ''),
            'yes' if r['surfaced_in_square'] else 'no', r['time'], r['end']))
        print('     gate: first pose %s s, passed %s s, searches %d, touched %s, offset %.1f m' % (
            r['gate_first_seen_t'], r['gate_t'], r['gate_searches'], 'YES' if r['gate_contact'] else 'no', r['gate_offset']))
        if args.operator_delay is not None or args.verbose:
            print('     drop %s  left mat %s  picked up %s  listening %s  lamp on %s  first flare %s  order of tasks %s' % tuple(
                [r[k] for k in ('drop_t', 'zone_exit_t', 'reacquired_t', 'listen_t', 'lamp_on_t', 'first_flare_t')] +
                ['ok' if r['sequence_ok'] else 'WRONG']))
    n = len(results)
    summary = {key: sum(1 for r in results if test(r)) for key, test in {
        'navigation': lambda r: r['navigation'], 'drop_pinger': lambda r: r['drop'] == 'pinger drum',
        'drop_any_drum': lambda r: bool(r['drop']) and 'drum' in r['drop'], 'zone_exit': lambda r: r['zone_exit'],
        'reacquired': lambda r: r['reacquired'], 'three_flares': lambda r: len(r['flares']) == 3,
        'flares_in_order': lambda r: r['flares_in_order'], 'square': lambda r: r['surfaced_in_square'],
        'orange_contact': lambda r: r['orange_contact'], 'task_sequence': lambda r: r['sequence_ok']}.items()}
    print('\n%d runs: ' % n + ', '.join('%s %d/%d' % (k, v, n) for k, v in summary.items()))
    gate_times = [r['gate_t'] for r in results if r['gate_t'] is not None]
    if gate_times:
        print('gate passed in %d/%d runs: mean %.1f s, max %.1f s; re-searches %d; gate touched %d' % (
            len(gate_times), n, sum(gate_times) / len(gate_times), max(gate_times),
            sum(max(0, r['gate_searches'] - 1) for r in results), sum(r['gate_contact'] for r in results)))
    if args.json:
        Path(args.json).write_text(json.dumps({'summary': summary, 'runs': results}, indent=1, default=str))


if __name__ == '__main__':
    main()
