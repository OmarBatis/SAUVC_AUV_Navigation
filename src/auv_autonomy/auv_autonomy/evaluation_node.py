"""SIMULATION ONLY: independent referee/evaluator using physical simulator truth.

Scores physical outcomes under the SAUVC 2027 rule profile (rulebook 2027.4.1; scoring unchanged since 2027.2.1):
gate passage by the whole hull, discrete contacts and penalties, automatic and
orange-flare aborts, the FIRST released ball resting inside a drum, zone exit
by the whole footprint followed by a physical grasp held to the end, golf balls
that physically fell, Surfacing Square containment, timing bonus.
Qualification profile (rulebook section 7 / 8.1): forward pass through the
hanging gate (1 point), U-turn, second pass (2 points); a pass counts when the
back-most part of the vehicle has crossed the gate line; touching the gate,
walls or bottom, or surfacing, fails the attempt.
RUN_TIME starts when the vehicle starts moving under its own thrust (rule
section 3), detected from simulator truth (speed > 3 cm/s).
Autonomy claims (/mission/fsm) are recorded only to measure confirmation
accuracy; they never change a score. This node is the only consumer of
/sim/world_state and /sim/gripper_state besides logging tools.
"""
from collections import deque
import json
import math
from pathlib import Path

import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .geometry import quaternion_matrix, heading, yaw_matrix
from .ros_utils import seconds, quaternion
from .runtime import run
from .vehicle import (HULL_LENGTH, HULL_WIDTH, HULL_HEIGHT, HULL_TOP_Z, HULL_BOTTOM_Z, CLAW_AXIS,
                      MAGNET_FACE_IN_STAGE_Z, footprint_corners)
from .scenario import (DRUM_RADIUS, DRUM_WALL, DRUM_DEPTH, GATE_SPAN, GATE_CLEAR_WIDTH, QUAL_GATE_WIDTH,
                       QUAL_GATE_DEPTH, QUAL_POST, START_ZONE_SIZE)

POOL_MODEL = 'competition_pool_model'
CAGED_DISTANCE = .035     # ball centre within this distance of the cage centre with closed fingers [m]
POINTS = {'gate': 15, 'blue_drum': 30, 'pinger_drum': 50, 'red_drum': 10, 'reacquisition': 60, 'flare': 20,
          'flare_order': 60, 'surfacing': 5, 'square': 20, 'gate_touch': -2, 'wall_floor_touch': -5}


class Episode:
    def __init__(self, gap=.5):
        self.gap, self.active_since, self.last, self.count, self.total = gap, None, -1e9, 0, 0.

    def update(self, touching, t):
        if touching:
            if self.active_since is None and t - self.last > self.gap:
                self.count += 1
                self.active_since = t
            elif self.active_since is None:
                self.active_since = t
            self.last = t
        elif self.active_since is not None and t - self.last > self.gap:
            self.total += self.last - self.active_since
            self.active_since = None

    def duration(self, t):
        return self.total + ((self.last - self.active_since) if self.active_since is not None else 0.)


class Evaluation(Node):
    def __init__(self):
        super().__init__('navigation_evaluation')
        self.declare_parameter('scenario_file', '')
        self.declare_parameter('results_file', '')
        self.declare_parameter('run_time_limit', 900.)
        scenario = self.get_parameter('scenario_file').value
        self.layout = json.loads(Path(scenario).read_text()) if scenario else None
        self.truth = deque(maxlen=600)
        self.origin = self.alignment = self.estimated_origin = None
        self.loc = {'n': 0, 'sum_sq': 0., 'max': 0., 'nees': [], 'errors': []}
        self.gate_ep, self.wall_ep, self.square_contact_time = Episode(), Episode(), -1e9
        self.contact_log, self.events, self.claims = [], [], []
        self.score = {'navigation': False, 'acquisition': None, 'reacquisition': False, 'flares_knocked': [],
                      'surfaced': False, 'square_bonus': False, 'aborted': None, 'ended': False}
        self.gate_side, self.gate_crossing_lateral = None, None
        self.first_release, self.ball_rest_since, self.last_ball, self.ball_history = None, None, None, deque(maxlen=40)
        self.left_zone_after_drop, self.picked_after_exit, self.attached = False, False, ''
        # Physical possession: the gripper constraint OR the ball enclosed by the closed cage
        # (contact physics alone keeps a caged ball: the closed fingers' inner faces leave
        # 1.7 cm < 2.0 cm ball radius). Measured from the simulator's gripper state.
        self.holding, self.holding_since = False, None
        self.run_start, self.end_time, self.robot, self.robot_yaw = None, None, None, 0.
        self.claw_extension = 0.
        self.min_clearance = {}
        self.obstacle_contacts, self.obstacle_contact_time = 0, -1e9
        self.order_released = None
        self.qualification = bool(self.layout) and self.layout.get('profile') == 'qualification'
        self.qual = {'passes': 0, 'points': 0, 'entered': None, 'failed': None, 'pass_times': []}
        self.motion_start = None
        self.submerged_once, self.start_rule = False, None
        self.pub = self.create_publisher(String, '/evaluation/localization', 10)
        self.score_pub = self.create_publisher(String, '/evaluation/score', 10)
        self.event_pub = self.create_publisher(String, '/evaluation/events', 50)
        self.referee_pub = self.create_publisher(String, '/sim/referee/events', 10)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 20)
        self.create_subscription(Odometry, '/localization/odom', self.estimated, 20)
        self.create_subscription(String, '/sim/world_state', self.on_world, 20)
        self.create_subscription(String, '/sim/gripper_state', self.on_gripper, 20)
        self.create_subscription(String, '/mission/fsm', self.on_fsm, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_timer(1.0, self.publish_score)
        self.create_timer(10.0, lambda: self.write_results('in progress') if not self.score['ended'] else None)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, kind, **data):
        record = dict(t=round(self.now(), 3), event=kind, **data)
        self.events.append(record)
        self.event_pub.publish(String(data=json.dumps(record)))
        self.get_logger().info('EVAL %s %s' % (kind, json.dumps(data)))

    def on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == 'claw_extend':
                self.claw_extension = float(position)

    # ── localization metrics ──────────────────────────────────────────
    def on_truth(self, msg):
        self.truth.append(msg)
        p = msg.pose.pose.position
        self.robot = np.array([p.x, p.y, p.z])
        self.robot_yaw = heading(quaternion_matrix(quaternion(msg.pose.pose.orientation)))
        t = seconds(msg.header.stamp)
        if self.layout is None or self.score['ended']:
            return
        if self.run_start is None:
            moved = np.linalg.norm(self.robot - np.array(self.layout['spawn']))
            if len(self.truth) > 10:
                old = self.truth[-11]
                q = old.pose.pose.position
                dt = t - seconds(old.header.stamp)
                speed = np.linalg.norm(self.robot - np.array([q.x, q.y, q.z])) / dt if dt > 1e-3 else 0.
            else:
                speed = 0.
            if speed > .03 or moved > .10:
                self.run_start = t
                self.event('run_started', note='vehicle started moving under its own thrust (RUN_TIME starts)')
        top = self.robot[2] + HULL_TOP_Z
        if top < -.06:
            self.submerged_once = True
        spawn = np.array(self.layout['spawn'][:2])
        if self.start_rule is None and np.max(np.abs(self.robot[:2] - spawn)) > START_ZONE_SIZE / 2:
            # Rule 8.2: submerge autonomously BEFORE leaving the starting zone.
            self.start_rule = 'ok' if self.submerged_once else 'left the starting zone before submerging'
            if self.start_rule != 'ok':
                self.event('start_rule_violation', note=self.start_rule)
        if self.run_start is not None and t - self.run_start > self.get_parameter('run_time_limit').value:
            self.end(t, 'run time limit reached')
            return
        if self.qualification:
            self.check_qualification(t)
            return
        self.check_gate(t)
        self.check_zone(t)
        self.check_clearance()
        if top >= -.02 and self.run_start is not None and self.submerged_once and not self.score['surfaced']:
            self.surfaced(t)

    def estimated(self, msg):
        if not self.truth or self.score['ended']:
            return
        t = seconds(msg.header.stamp)
        gt = min(self.truth, key=lambda m: abs(seconds(m.header.stamp) - t))
        if abs(seconds(gt.header.stamp) - t) > .04:
            return
        p = gt.pose.pose.position
        real = np.array([p.x, p.y, p.z])
        q = msg.pose.pose.position
        est = np.array([q.x, q.y, q.z])
        if self.origin is None:
            real_heading = heading(quaternion_matrix(quaternion(gt.pose.pose.orientation)))
            est_heading = heading(quaternion_matrix(quaternion(msg.pose.pose.orientation)))
            # Pool-aligned odometry (floor-line heading correction): compare in the pool axes, so a
            # start-heading error is counted. Older runs: align the initial headings.
            pool = (self.layout or {}).get('odom_frame') == 'pool_aligned'
            # pool-aligned: odometry x = the nominal start heading snapped to a pool axis
            nominal = float((self.layout or {}).get('nominal_yaw', 0.))
            self.alignment = yaw_matrix(-nominal) if pool else yaw_matrix(est_heading - real_heading)
            self.origin, self.estimated_origin = real.copy(), est.copy()
        aligned = self.alignment @ (real - self.origin) + self.estimated_origin
        error = (est - aligned)[:2]
        cov = np.array(msg.pose.covariance).reshape(6, 6)[:2, :2]
        nees = float(error @ np.linalg.solve(cov + np.eye(2) * 1e-9, error))
        e = float(np.linalg.norm(error))
        self.loc['n'] += 1
        self.loc['sum_sq'] += e * e
        self.loc['max'] = max(self.loc['max'], e)
        self.loc['errors'].append(e)
        self.loc['nees'].append(nees)
        self.pub.publish(String(data=json.dumps({'samples': self.loc['n'], 'xy_error_m': e,
                                                 'xy_rmse_m': math.sqrt(self.loc['sum_sq'] / self.loc['n']),
                                                 'xy_max_m': self.loc['max'], 'nees_2dof': nees,
                                                 'reported_std_m': float(math.sqrt(max(0., np.linalg.eigvalsh(cov).max()))),
                                                 'alignment': 'initial position; pool axes' if np.allclose(self.alignment, np.eye(3))
                                                 else 'initial pose and heading; no scale fitting'})))

    # ── physical task checks ──────────────────────────────────────────
    def lowest_point_z(self):
        """Lowest point of the vehicle (world z): hull bottom or the electromagnet on its rope."""
        magnet = CLAW_AXIS[2] - self.claw_extension + MAGNET_FACE_IN_STAGE_Z
        return float(self.robot[2] + min(HULL_BOTTOM_Z, magnet))

    def props(self, kind):
        return [p for p in self.layout['props'] if p['kind'] == kind]

    def check_gate(self, t):
        gates = self.props('gate')
        if not gates or self.score['navigation']:
            return
        g = gates[0]
        normal = yaw_matrix(g['yaw'])[:2, 0]
        tangent = np.array([-normal[1], normal[0]])
        rel = self.robot[:2] - np.array([g['x'], g['y']])
        along, lateral = float(rel @ normal), float(rel @ tangent)
        heightwise = g['z'] < self.robot[2] + HULL_BOTTOM_Z and self.robot[2] + HULL_TOP_Z < g['z'] + 1.5
        if abs(along) < .05 and abs(lateral) < GATE_CLEAR_WIDTH / 2 and heightwise:
            self.gate_crossing_lateral = lateral
        if along < -HULL_LENGTH / 2:
            self.gate_side = 'before'
        if self.gate_side == 'before' and along > HULL_LENGTH / 2 and self.gate_crossing_lateral is not None:
            self.score['navigation'] = True
            self.event('gate_passed', lateral_offset_m=self.gate_crossing_lateral, note='whole hull passed between the posts')
            self.referee_pub.publish(String(data=json.dumps({'event': 'navigation_complete', 't': t})))
            self.order_released = self.layout.get('flare_order')

    def check_qualification(self, t):
        gate = self.props('qualification_gate')
        if not gate or self.qual['failed'] or self.score['ended']:
            return
        g = gate[0]
        normal = yaw_matrix(g.get('yaw', 0.))[:2, 0]
        tangent = np.array([-normal[1], normal[0]])
        centre = np.array([g['x'], g['y']])
        corners = footprint_corners(self.robot[:2], self.robot_yaw)
        along = (corners - centre) @ normal
        rel = self.robot[:2] - centre
        lateral, centre_along = float(rel @ tangent), float(rel @ normal)
        top, bottom = self.robot[2] + HULL_TOP_Z, self.lowest_point_z()
        in_opening = abs(lateral) < QUAL_GATE_WIDTH / 2 and top < 0. and bottom > -QUAL_GATE_DEPTH + QUAL_POST
        if abs(centre_along) < .05 and in_opening:
            self.qual['entered'] = 1. if self.qual['passes'] == 0 else -1.
        if self.qual['passes'] == 0 and self.qual['entered'] == 1. and along.min() > 0.:
            self.qual['passes'], self.qual['points'] = 1, 1
            self.qual['pass_times'].append(t)
            self.qual['entered'] = None
            self.event('qualification_pass_1', lateral_offset_m=lateral, note='back-most part crossed the gate line')
        elif self.qual['passes'] == 1 and self.qual['entered'] == -1. and along.max() < 0.:
            self.qual['passes'], self.qual['points'] = 2, 2
            self.qual['pass_times'].append(t)
            self.event('qualification_pass_2', lateral_offset_m=lateral, note='U-turn and second complete pass')
            self.end(t, 'qualification complete (second pass)')
        if self.robot[2] + HULL_TOP_Z >= -.02 and self.run_start is not None and self.submerged_once:
            self.qual_fail(t, 'surfaced (not allowed in qualification)')

    def qual_fail(self, t, reason):
        if self.qual['failed']:
            return
        self.qual['failed'] = reason
        self.score['aborted'] = 'qualification failed: ' + reason
        self.event('qualification_failed', reason=reason)
        self.end(t, 'qualification failed: ' + reason)

    def zone_corners_outside(self):
        zone = self.layout.get('target_zone')
        if zone is None:
            return False
        corners = footprint_corners(self.robot[:2], self.robot_yaw)
        rot = yaw_matrix(-zone['yaw'])[:2, :2]
        local = (corners - np.array(zone['center'])) @ rot.T
        outside = (np.abs(local[:, 0]) > zone['width'] / 2) | (np.abs(local[:, 1]) > zone['length'] / 2)
        # Entire vehicle outside: every corner outside AND the footprint does not straddle the mat.
        if not outside.all():
            return False
        return bool((local[:, 0] > zone['width'] / 2).all() or (local[:, 0] < -zone['width'] / 2).all() or
                    (local[:, 1] > zone['length'] / 2).all() or (local[:, 1] < -zone['length'] / 2).all())

    def check_zone(self, t):
        if self.score['acquisition'] and self.score['acquisition']['points'] > 0 and not self.left_zone_after_drop:
            if self.zone_corners_outside():
                self.left_zone_after_drop = True
                self.event('left_target_zone', note='entire footprint outside the mat after acquisition')

    def check_clearance(self):
        z_top, z_bottom = self.robot[2] + HULL_TOP_Z, self.lowest_point_z()
        corners = footprint_corners(self.robot[:2], self.robot_yaw)
        for p in self.layout['props']:
            kind = p['kind']
            if kind in ('surfacing_square', 'qualification_gate'):
                continue
            centres = []
            if kind == 'gate':
                normal = yaw_matrix(p['yaw'])[:2, 0]
                tangent = np.array([-normal[1], normal[0]])
                if p['z'] < z_top and z_bottom < p['z'] + 1.5:
                    centres = [(np.array([p['x'], p['y']]) + s * GATE_SPAN / 2 * tangent, .021) for s in (-1, 1)]
            elif p['z'] < z_top and z_bottom < p['z'] + p.get('height', 1.):
                centres = [(np.array([p['x'], p['y']]), p.get('radius', .1))]
            for centre, radius in centres:
                rot = yaw_matrix(-self.robot_yaw)[:2, :2]
                local = rot @ (centre - self.robot[:2])
                q = np.abs(local) - np.array([HULL_LENGTH / 2, HULL_WIDTH / 2])
                distance = float(np.linalg.norm(np.maximum(q, 0.)) + min(max(q[0], q[1]), 0.) - radius)
                key = p['name']
                self.min_clearance[key] = min(self.min_clearance.get(key, 9e9), distance)

    def on_world(self, msg):
        if self.layout is None or self.score['ended']:
            return
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        t = float(data.get('t', self.now()))
        models = [c['model'] for c in data.get('contacts', [])]
        others = [c['other'] for c in data.get('contacts', [])]
        selves = [c['self'] for c in data.get('contacts', [])]
        gate_touch = 'gate' in models
        wall_touch = any(m == POOL_MODEL and any(k in o for k in ('wall', 'floor')) for m, o in zip(models, others))
        # Rule 9.9: the actuator may touch the inner drum while deploying/retrieving; the
        # vehicle BODY touching a drum is penalised like the pool floor. (The monitor reports
        # link names, not contact points: claw links count as actuator contacts.)
        body_drum = any('drum' in m and 'claw' not in me for m, me in zip(models, selves))
        wall_touch = wall_touch or body_drum
        for m in set(models):
            if m not in ('payload_ball',):
                self.contact_log.append((t, m))
        if self.qualification and self.run_start is not None:
            if 'qualification_gate' in models:
                self.qual_fail(t, 'touched the qualification gate')
            elif wall_touch:
                self.qual_fail(t, 'touched a wall or the bottom')
            return
        if 'unknown_obstacle' in models and t - self.obstacle_contact_time > .5:
            self.obstacle_contacts += 1
            self.event('obstacle_contact', count=self.obstacle_contacts, note='unmapped stress-test column')
        if 'unknown_obstacle' in models:
            self.obstacle_contact_time = t
        if 'orange_flare' in models and self.score['aborted'] is None:
            self.event('orange_flare_contact', note='immediate abort (rule)')
            self.score['aborted'] = 'orange flare contact'
            self.end(t, 'orange flare contact')
        before = (self.gate_ep.count, self.wall_ep.count)
        self.gate_ep.update(gate_touch, t)
        self.wall_ep.update(wall_touch, t)
        if self.gate_ep.count > before[0]:
            self.event('gate_touch', count=self.gate_ep.count)
        if self.wall_ep.count > before[1]:
            self.event('wall_or_floor_touch', count=self.wall_ep.count)
        if (self.wall_ep.count >= 5 or self.wall_ep.duration(t) > 10.) and self.score['aborted'] is None:
            self.score['aborted'] = 'automatic: wall/floor touches (%d, %.1f s)' % (self.wall_ep.count, self.wall_ep.duration(t))
            self.end(t, self.score['aborted'])
        if 'surfacing_square' in models:
            self.square_contact_time = t
        objects = data.get('objects', {})
        ball = objects.get('payload_ball')
        if ball is not None:
            self.ball_history.append((t, np.array(ball[:3])))
            self.check_ball(t)
        for gb in self.layout.get('golf_balls', []):
            pose = objects.get(gb['name'])
            if pose is not None and gb['flare'] not in [k['flare'] for k in self.score['flares_knocked']]:
                if pose[2] < gb['rest_z'] - .10:
                    self.score['flares_knocked'].append({'flare': gb['flare'], 't': t})
                    self.event('golf_ball_dislodged', flare=gb['flare'])

    def check_ball(self, t):
        if self.first_release is None or self.score['acquisition'] is not None or len(self.ball_history) < 10:
            return
        (t0, p0), (t1, p1) = self.ball_history[-10], self.ball_history[-1]
        speed = float(np.linalg.norm(p1 - p0) / max(t1 - t0, 1e-3))
        if speed > .02:
            self.ball_rest_since = None
            return
        if self.ball_rest_since is None:
            self.ball_rest_since = t
            return
        if t - self.ball_rest_since < 1.0:
            return
        result = {'drum': None, 'points': 0, 'position': p1.round(3).tolist()}
        for d in self.props('red_drum') + self.props('blue_drum'):
            inside = np.linalg.norm(p1[:2] - np.array([d['x'], d['y']])) < DRUM_RADIUS - DRUM_WALL and \
                d['z'] < p1[2] < d['z'] + DRUM_DEPTH
            if inside:
                points = POINTS['blue_drum'] if d['kind'] == 'blue_drum' else (POINTS['pinger_drum'] if d.get('pinger') else POINTS['red_drum'])
                result = {'drum': d['name'], 'pinger': bool(d.get('pinger')), 'points': points, 'position': p1.round(3).tolist()}
        self.score['acquisition'] = result
        self.event('acquisition_scored', **result)

    def on_gripper(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        now = self.now()
        for event in data.get('events', []):
            if event.startswith('released') and self.first_release is None and self.run_start is not None:
                self.first_release = now
                self.event('first_ball_release', note='only the first dropped ball counts')
            if event.startswith('engaged') and self.left_zone_after_drop and not self.picked_after_exit:
                self.picked_after_exit = True
                self.event('ball_picked_after_zone_exit', note='physical grasp constraint engaged')
        self.attached = data.get('attached', '')
        distance = data.get('nearest_object_distance')
        caged = not data.get('magnetic') and bool(data.get('fingers_closed')) and distance is not None and float(distance) < CAGED_DISTANCE
        holding = self.attached == 'payload_ball' or caged
        if holding and not self.holding:
            self.holding_since = now
        self.holding = holding
        if holding and self.left_zone_after_drop and not self.picked_after_exit and now - self.holding_since >= 3.:
            self.picked_after_exit = True
            self.event('ball_picked_after_zone_exit', note='ball enclosed by the closed cage for 3 s')

    def on_fsm(self, msg):
        try:
            record = json.loads(msg.data)
        except ValueError:
            return
        self.claims.append(record)
        if record.get('to') == 'FINISHED' and not self.score['ended']:
            self.end(self.now(), 'mission FSM finished')

    def surfaced(self, t):
        self.score['surfaced'] = True
        square = self.layout.get('surfacing_square')
        bonus = False
        if square is not None and self.score['navigation']:
            corners = footprint_corners(self.robot[:2], self.robot_yaw)
            rot = yaw_matrix(-square['yaw'])[:2, :2]
            local = (corners - np.array([square['x'], square['y']])) @ rot.T
            inside = bool((np.abs(local) < 1.0 - .025).all())
            bonus = inside and t - self.square_contact_time > 10.
            self.event('surfaced', inside_square=inside, touched_square_recently=t - self.square_contact_time <= 10.)
        else:
            self.event('surfaced', inside_square=False)
        self.score['square_bonus'] = bonus
        self.end(t, 'surfaced (attempt ends)')

    def end(self, t, reason):
        if self.score['ended']:
            return
        self.score['ended'] = True
        self.end_time = t
        if self.left_zone_after_drop and self.picked_after_exit and self.holding and t - (self.holding_since or t) >= 2.:
            self.score['reacquisition'] = True
        self.event('attempt_ended', reason=reason)
        self.publish_score()
        self.write_results(reason)

    def totals(self):
        s = self.score
        run_time = None if self.run_start is None else ((self.end_time or self.now()) - self.run_start)
        if self.qualification:
            q_time = (self.qual['pass_times'][1] - self.run_start) if len(self.qual['pass_times']) == 2 else run_time
            return {'qualification_points': self.qual['points']}, q_time, []
        points = {'gate': POINTS['gate'] if s['navigation'] else 0,
                  'acquisition': (s['acquisition'] or {}).get('points', 0) if s['navigation'] else 0,
                  'reacquisition': POINTS['reacquisition'] if s['reacquisition'] and s['navigation'] else 0,
                  'flares': POINTS['flare'] * len(s['flares_knocked']) if s['navigation'] else 0,
                  'flare_order_bonus': 0, 'surfacing': POINTS['surfacing'] if s['surfaced'] else 0,
                  'square_bonus': POINTS['square'] if s['square_bonus'] else 0,
                  'gate_touch_penalty': POINTS['gate_touch'] * self.gate_ep.count,
                  'wall_floor_penalty': POINTS['wall_floor_touch'] * self.wall_ep.count}
        knocked = [k['flare'] for k in sorted(s['flares_knocked'], key=lambda k: k['t'])]
        if self.order_released and len(knocked) == 3:
            wanted = [{'R': 'red_flare', 'Y': 'yellow_flare', 'B': 'blue_flare'}[c] for c in self.order_released.split('-')]
            if knocked == wanted:
                points['flare_order_bonus'] = POINTS['flare_order']
        tasks_done = sum([s['navigation'], bool((s['acquisition'] or {}).get('points')), s['reacquisition'],
                          bool(s['flares_knocked']), s['surfaced']])
        if s['navigation'] and tasks_done >= 2 and run_time is not None:
            points['timing_bonus'] = round(max(0., 900. - run_time) * .03, 2)
        else:
            points['timing_bonus'] = 0.
        return points, run_time, knocked

    def publish_score(self):
        if self.layout is None:
            return
        points, run_time, knocked = self.totals()
        self.score_pub.publish(String(data=json.dumps({'score': self.score, 'points': points, 'total': round(sum(points.values()), 2),
                                                       'qualification': self.qual if self.qualification else None,
                                                       'run_time_s': run_time, 'gate_touches': self.gate_ep.count,
                                                       'wall_floor_touches': self.wall_ep.count,
                                                       'flares_knocked_order': knocked, 'order_released': self.order_released,
                                                       'min_clearance_m': self.min_clearance}, default=str)))

    def write_results(self, reason):
        path = self.get_parameter('results_file').value
        if not path:
            return
        points, run_time, knocked = self.totals()
        errors, nees = np.array(self.loc['errors']), np.array(self.loc['nees'])
        claims = [c for c in self.claims if 'to' in c]
        result = {'seed': self.layout.get('seed'), 'profile': self.layout.get('profile'), 'start_rule': self.start_rule,
                  'flare_order': self.layout.get('flare_order'), 'pinger_drum': self.layout.get('pinger_drum'),
                  'ended': bool(self.score['ended']), 'end_reason': reason, 'score': self.score, 'points': points,
                  'qualification': self.qual if self.qualification else None,
                  'total': round(sum(points.values()), 2), 'run_time_s': run_time, 'gate_touches': self.gate_ep.count,
                  'wall_floor_touches': self.wall_ep.count, 'wall_floor_touch_time_s': self.wall_ep.duration(self.now()),
                  'obstacle_contacts': self.obstacle_contacts,
                  'flares_knocked_order': knocked, 'order_released': self.order_released,
                  'contacts': sorted(set(m for _, m in self.contact_log)), 'min_clearance_m': self.min_clearance,
                  'localization': {'samples': int(len(errors)), 'rmse_m': float(np.sqrt(np.mean(errors ** 2))) if len(errors) else None,
                                   'max_m': float(errors.max()) if len(errors) else None,
                                   'final_m': float(errors[-1]) if len(errors) else None,
                                   'mean_nees_2dof': float(nees.mean()) if len(nees) else None,
                                   'fraction_nees_below_chi2_95': float(np.mean(nees < 5.991)) if len(nees) else None},
                  'events': self.events, 'fsm_transitions': claims}
        Path(path).write_text(json.dumps(result, indent=2, default=str))
        self.get_logger().info('results written to ' + path)


def main():
    run(Evaluation)
