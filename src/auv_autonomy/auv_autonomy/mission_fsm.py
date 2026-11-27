"""Explicit, feedback-driven SAUVC mission state machine (pure Python, no ROS).

Profiles
  full_tasks       navigation, acquisition (ball drop), reacquisition (zone exit +
                   retrieval + retention), flare order over the team's green light
                   (LISTEN_ORDER), flares in the communicated order, Surfacing-Square
                   surfacing. Task order: drums first (default) or flares first
                   (arena 'task_order').
  navigation_demo  same routing but NO physical task actions; every task event is
                   labelled as a navigation demonstration (no points claimed).
  qualification    qualification gate: pass, U-turn, pass back; never surfaces.

Every state has completion EVIDENCE (sensor/feedback conditions), a timeout,
a bounded retry count and an explicit failure transition. Reaching a waypoint
never counts as a deployment, retrieval or flare completion. The FSM sees only
estimated/sensed quantities in the WorldView; it never sees simulator truth.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from .geometry import wrap_angle
from .vehicle import (HULL_LENGTH, HULL_WIDTH, HULL_HEIGHT, HULL_TOP_Z, HULL_BOTTOM_Z, CIRCUMSCRIBED_RADIUS, FINGER_OPEN,
                      FINGER_CLOSED, CLAW_TRAVEL, ClawState, base_xy_for_tool, tool_world_xy, footprint_corners,
                      lowest_point_base_z, tcp_base, CLAW_AXIS, PALM_IN_STAGE_Z, MAGNET_FACE_IN_STAGE_Z, BALL_RADIUS,
                      MAGNET_DIAMETER, DOWN_CAMERA_Z, FRONT_CAMERA_MOUNT, UP_CAMERA_MOUNT, HAS_FINGERS,
                      MAGNETIC_GRIPPER, ROPE_WINCH)

GATE_PASS_MARGIN = .25          # rear of hull past the gate plane [m]
GATE_STANDOFF = 2.2             # ALIGN_GATE point before the gate plane: the whole 1.5 x 1.5 m gate stays in the
                                # front camera (fresh fixes up to the crossing); v3 used 1.6 m [m]
GATE_ALIGN_LATERAL = .18        # lateral alignment tolerance before crossing (opening leaves +-0.5 m) [m]
DRUM_RIM_CLEARANCE = .12        # hull bottom above the drum rim during drop/grasp [m]
DROP_BALL_DEPTH = .15           # ball centre below the rim when released [m]
GRASP_PALM_ABOVE_FLOOR = .075   # palm above the drum floor at grasp: closed finger tips (6.1 cm below the palm, incl. the closing arc) clear the floor by 1.4 cm and close below the ball equator [m]
GRASP_HULL_ABOVE_RIM = .10      # hull bottom above the drum rim while grasping [m]
GRASP_RAISE_STEP, GRASP_RAISE_MAX = .005, 2   # palm raised after a blocked closure (tips meet the drum floor) [m], steps
GRASP_CLOSE_MAX = 4.0           # longest wait for the fingers to finish closing [s]
MAGNET_PICKUP_GAP = .010        # target face-to-ball separation [m]
MAGNET_PICKUP_TIMEOUT = 2.0     # wait for the holder switch after energizing [s]
CLAW_JAM_TIME = 3.0             # RECOVER_CLAW: stage extended and not retracting for this long = jammed [s]
ALIGN_GRASP_UNSEEN = 30.        # ALIGN_GRASP without any ball observation for this long: give up [s]
ROPE_WORK_EXTRA = .25           # rope winch: drop / pickup from the rim-viewing height (lowest point 0.37 m above the rim) [m]
ROPE_SETTLE = 1.5               # rope winch: pendulum settling after the payout before the magnet is switched [s]
SURFACE_REACH_TIME = 30.0       # SURFACE: a surfacing point not reached in this time is given up; ascend in place [s]
DRUM_FOOTPRINT_RADIUS = .288    # drum radius used for planner permissions and backing off a drum [m]
DRUM_FLOOR_BELOW_RIM = .29
# Pickup near the drum wall: the 60 mm electromagnet must stay off the wall, so the tool axis is
# moved inward (the face still covers the ball: offset <= 14 mm < 30 mm face radius).
FOLDED_PICKUP_WALL_GAP = .065 if HAS_FINGERS else .020   # inward pickup when the head could reach the wall
FOLDED_TOOL_RADIUS = .249 if HAS_FINGERS else round(.288 - MAGNET_DIAMETER / 2 - .004, 3)   # tool axis radius [m]
MAGNET_RIM_TRANSIT_CLEARANCE = .05
SQUARE_PRIOR_RADIUS = 3.0       # accepted Surfacing-Square observations around the arena prior [m]
MAT_EXIT_MARGIN = .20           # footprint must clear the mat edge by this + 2 sigma [m]
FRONT_CAMERA_X = FRONT_CAMERA_MOUNT[0]   # front camera ahead of the hull centre (dome) [m]
GOLF_VIEW_RANGE = (.6, 2.5)     # front-camera range at which a golf ball on a rod is detectable [m]
# Navigation gate (v4.0.4). A gate pose needs BOTH posts and the whole 1.5 x 1.5 m gate inside the
# front image (localizer_node drops boxes touching the border) and a view within ~65 deg of the
# gate normal. The search therefore looks at the gate line square-on: a dash straight toward it,
# then an expanding sideways sweep on a look line GATE_LOOK_STANDOFF before the line prior - beyond
# the orange-flare zone (which ends ~4 m before the gate line), where the camera sees +-1.3 m of
# the line around the vehicle. Once measured, the gate is never forgotten (one fused memory, any
# tracker id), the camera stays on it while the vehicle moves onto its centre line, and the
# crossing starts anywhere in GATE_CROSS_WINDOW without stopping first.
GATE_POSE_METHODS = ('gate_structural_keypoints_pnp', 'gate_post_tops', 'gate_sonar_posts', 'sonar_post_pair')
GATE_LOOK_STANDOFF = 3.0        # search line before the gate-line prior [m]
GATE_ORANGE_CLEARANCE = 1.0     # search line at least this far beyond the orange-flare zone [m]
GATE_SWEEP_LEGS = (4., 7., 10., 13.)   # sweep: first side to +4 m, other side to -4 m, then +-7 ... (the camera
                                       # sees +-1.3 m of the line around the vehicle on the look line) [m]
GATE_ASSOCIATION_M = 2.0        # a gate pose this close to the remembered gate is that gate, whatever the track id [m]
GATE_RIVAL_FIXES = 5            # fixes of a gate pose far from the memory before it may replace an unseen memory
GATE_CROSS_WINDOW = (1.4, 3.8)  # distance in front of the gate plane where the crossing may start [m]
GATE_CROSS_LATERAL = .22        # on the centre line to start crossing (the opening leaves +-0.45 m for the hull) [m]
GATE_CROSS_SPEED = .40          # through the gate [m/s]
GATE_FRESH = 3.0                # a gate fix younger than this counts as 'in view' [s]
GATE_REACQUIRE_AFTER = 5.0      # looking at the remembered gate without a fix for this long: reacquire [s]
GATE_REACQUIRE_POINTS = ((3.4, 0.), (3.4, 1.3), (3.4, -1.3))   # (in front, lateral) look points around the memory [m]
GATE_REACQUIRE_DWELL = 4.0      # [s] at each look point
# Cross on the mapped gate after GATE_BLIND_WAIT [s] at the standoff if it was measured (structural PnP)
# >= GATE_BLIND_HITS times. 6 in the first v3.1 build: mission run int22 validated the gate with 5 PnP
# measurements (sigma 0.25 m, better than int21's 10-hit track), was never re-detected at 1.6 m and
# timed out at the standoff. The validation itself already needs 3 confirmed PnP measurements.
GATE_BLIND_WAIT, GATE_BLIND_HITS = 6.0, 4
GOLF_BEFORE_BUMP_FRAMES, GOLF_BEFORE_BUMP_WAIT = 2, 8.0   # golf ball must be seen on top before any contact
GOLF_VIEW_TIME = 2.0            # golf ball viewable but unseen for this long => no longer on top [s]
# A golf ball's size-based range is poor (a few pixels: +-30 % at 1-2 m) but its bearing is
# precise. A ball seen along the bearing of the expected flare top, at the top's height, at
# ANY range, is still on its rod (the flare position estimate is off), never "gone".
GOLF_BEARING_LATERAL, GOLF_BEARING_HEIGHT = .25, .15      # ray-to-rod-axis distance [m], height window [m]
GOLF_RELOCATE_FRAMES = 4        # bearing-only sightings after a stroke => re-locate the flare and bump again
FLARE_REACH = .15               # hull front within this of the rod axis (or stopped by it) => contact was possible [m]
FLARE_VETO_SIGHTINGS = 3        # distinct sightings of another rod colour (and > 2x the target colour) to reject a target
UP_CAMERA_X = UP_CAMERA_MOUNT[0]         # up camera ahead of the hull centre [m]
SQUARE_FIX_TRAVEL = 1.6         # odometry travel after an up-camera marker fix within which the centre is trusted [m]
SQUARE_CENTRE_TOLERANCE = .20   # centred under the square before ascending [m] (0.61 m would still clear the frame)
SQUARE_MARKER_BOTTOM = .36      # Surfacing-Square markers hang 0.30 m below the frame (0.12 m tall) [m depth]
STOWED_LOWEST_Z = lowest_point_base_z(ClawState())   # -0.230 m: electromagnet face, rope wound up
MAGNET_STOWED_LOWEST_Z = lowest_point_base_z(ClawState(holding_ball=True, magnetic=True))


@dataclass
class WorldView:
    now: float
    position: np.ndarray
    yaw: float
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    localization_ok: bool = True
    sigma: float = 0.
    depth: float = None
    altitude: float = None
    targets: list = field(default_factory=list)          # tracked Target objects in odom
    gate: object = None                                  # best validated gate Target (odom) or None
    balls: list = field(default_factory=list)            # dicts: label, context, xy, z, stamp, colour, std
    mat: dict = None
    square: dict = None                                  # {'centre': xy odom, 'yaw', 'std', 'stamp', 'camera'}
    acoustic: dict = field(default_factory=dict)         # {'association': {track_id: p}, 'ambiguous': bool, 'bearing': xy}
    manipulator: dict = None                             # fields of ManipulatorState
    flare_order: list = None                             # labels, only if received
    mission_elapsed: float = 0.
    relative: list = field(default_factory=list)         # fresh base-frame Target measurements (no odometry)
    balls_base: list = field(default_factory=list)       # fresh base-frame ball observations (no odometry)


@dataclass
class Intent:
    state: str
    goal: object = None
    tool_goal: object = None
    yaw: object = None
    depth: object = None
    motion: str = 'cruise'
    max_speed: object = None
    hold_reason: str = ''
    manipulator: object = None
    permissions: list = field(default_factory=list)
    camera: str = 'front'
    direct: bool = False
    event: str = ''
    tool_error_body: object = None    # relative visual servo: target minus tool point, base frame [m]
    face_travel: bool = True          # planner may face the travel direction on long cruise transits


# state: (timeout_s, failure_transition)  — retries are counted per state family.
SPECS = {
    'IDLE': (None, None), 'PREPARE': (90., 'ABORT'), 'DIVE': (45., 'ABORT'),
    'SEARCH_GATE': (300., 'ABORT'), 'ALIGN_GATE': (70., 'SEARCH_GATE'), 'CROSS_GATE': (45., 'ALIGN_GATE'),
    'SELECT_DRUM': (150., 'SELECT_DRUM_FALLBACK'), 'APPROACH_DRUM': (90., 'SELECT_DRUM'),
    'LISTEN_ORDER': (95., 'FLARES'),
    'ALIGN_DROP': (75., 'APPROACH_DRUM'), 'DEPLOY_BALL': (25., 'RECOVER_CLAW'), 'CONFIRM_DROP': (15., 'RETRACT_AFTER_DROP'),
    'RETRACT_AFTER_DROP': (20., 'RECOVER_CLAW'), 'LEAVE_ZONE': (60., 'LEAVE_ZONE'), 'RETURN_TO_DRUM': (90., 'FLARES'),
    'ALIGN_GRASP': (75., 'RETURN_TO_DRUM'), 'GRASP': (30., 'GRASP_RETRY'), 'VERIFY_POSSESSION': (12., 'GRASP_RETRY'),
    'RECOVER_CLAW': (45., 'FLARES'), 'RECOVER_LOST_BALL': (45., 'FLARES'),
    'FLARE_SEARCH': (240., 'FLARE_SKIP'), 'FLARE_APPROACH': (60., 'FLARE_SEARCH'), 'FLARE_BUMP': (25., 'FLARE_CONFIRM'),
    'FLARE_CONFIRM': (16., 'FLARE_RETRY'), 'FLARE_RETREAT': (20., 'FLARES'),
    'GOTO_SQUARE': (150., 'SURFACE'), 'ALIGN_SQUARE': (90., 'SURFACE'), 'ASCEND_SQUARE': (40., 'SURFACE'),
    'SURFACE': (120., 'FINISHED'), 'FINISHED': (None, None), 'ABORT': (60., 'FINISHED'), 'ESTOP': (None, None),
    'Q_SEARCH_GATE': (180., 'ABORT_HOLD'), 'Q_ALIGN': (70., 'Q_SEARCH_GATE'), 'Q_CROSS_1': (45., 'Q_ALIGN'),
    'Q_UTURN': (60., 'Q_REALIGN'), 'Q_REALIGN': (70., 'Q_UTURN'), 'Q_CROSS_2': (45., 'Q_REALIGN'),
    'Q_DONE': (None, None), 'ABORT_HOLD': (None, None),
    'DEMO_DRUM_STANDOFF': (90., 'LEAVE_ZONE'),
}
MAX_RETRIES = {'ALIGN_GATE': 4, 'CROSS_GATE': 2, 'ALIGN_DROP': 2, 'DEPLOY_BALL': 3, 'GRASP': 3, 'FLARE_BUMP': 2,
               'APPROACH_DRUM': 2, 'RETURN_TO_DRUM': 1, 'Q_CROSS': 2,
               'LEAVE_ZONE': 1}


def _unit(v):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else np.array([1., 0.])


class MissionFSM:
    def __init__(self, profile='full_tasks', arena=None, cruise_depth=.65, mission_budget=840., gate_profile=None):
        if profile not in ('full_tasks', 'navigation_demo', 'qualification'):
            raise ValueError('profile must be full_tasks, navigation_demo or qualification')
        self.profile = profile
        self.arena = arena or {}
        self.magnetic_gripper = bool(self.arena.get('magnetic_gripper', MAGNETIC_GRIPPER))
        # XYZ Octagon: electromagnet on a winch rope, no fingers (vehicle.HAS_FINGERS).
        self.has_fingers = bool(self.arena.get('gripper_fingers', HAS_FINGERS))
        # XYZ Octagon: the magnet hangs on a rope (0.80 m payout). The vehicle stays at the height
        # where the down camera sees the whole drum rim and the rope lowers the ball / magnet;
        # a rigid stage (v3) has to bring the vehicle down to the drop height instead.
        self.rope_winch = bool(self.arena.get('rope_winch', ROPE_WINCH and not self.has_fingers)) and self.magnetic_gripper
        self.cruise_depth = cruise_depth
        self.mission_budget = mission_budget
        self.reset()

    # ── bookkeeping ───────────────────────────────────────────────────
    def reset(self):
        self.state, self.entered, self.started = 'IDLE', 0., None
        self.retries, self.log, self.memory = {}, [], {}
        self.nav_complete_time = None
        self.flare_plan, self.flare_index, self.flare_results = None, 0, []
        self.task = {'navigation': False, 'acquisition': 'pending', 'reacquisition': 'pending', 'flares': [],
                     'surfacing': 'pending', 'order_received': None}
        self.drum = None            # persisted target: dict(track_id, xy, z_rim, colour, reason, ball_xy)
        self.gate = None
        self.events = []
        self.magnet_enabled = self.magnetic_gripper

    def start(self, now):
        profile, arena, depth, budget = self.profile, self.arena, self.cruise_depth, self.mission_budget
        self.__init__(profile, arena, depth, budget)
        self._go('PREPARE', now, 'mission start requested')

    def stop(self, now, reason='stop requested'):
        self._go('IDLE', now, reason)

    def estop(self, now):
        self._go('ESTOP', now, 'emergency stop')

    def abort(self, now, reason='abort requested'):
        if self.state not in ('IDLE', 'FINISHED', 'ESTOP'):
            self._go('ABORT_HOLD' if self.profile == 'qualification' else 'ABORT', now, reason)

    def _go(self, state, now, reason, evidence=None):
        record = {'t': round(float(now), 3), 'from': self.state, 'to': state, 'reason': reason}
        if evidence:
            record['evidence'] = evidence
        self.log.append(record)
        self.events.append(record)
        if self.state == 'RECOVER_CLAW':
            self.memory.pop('claw_recovery_next', None)     # belongs to this recovery only (also on timeout)
        self.state, self.entered = state, now
        self.memory.pop('state_local', None)

    def _local(self):
        return self.memory.setdefault('state_local', {})

    def _retry(self, family, now, fallback, reason):
        count = self.retries.get(family, 0) + 1
        self.retries[family] = count
        if count > MAX_RETRIES.get(family, 2):
            return False
        self._go(fallback, now, '%s (retry %d)' % (reason, count))
        return True

    def take_events(self):
        events, self.events = self.events, []
        return events

    def status(self):
        return {'state': self.state, 'profile': self.profile, 'tasks': self.task, 'retries': self.retries,
                'drum': None if self.drum is None else {k: (v.tolist() if isinstance(v, np.ndarray) else v)
                                                        for k, v in self.drum.items()},
                'flare_plan': self.flare_plan, 'flare_index': self.flare_index}

    # ── main step ─────────────────────────────────────────────────────
    def step(self, view: WorldView) -> Intent:
        now = view.now
        if self.state in ('IDLE', 'FINISHED', 'ESTOP', 'Q_DONE', 'ABORT_HOLD'):
            hold = {'IDLE': 'idle', 'FINISHED': 'attempt finished', 'ESTOP': 'emergency stop',
                    'Q_DONE': 'qualification complete (holding submerged)', 'ABORT_HOLD': 'aborted (holding)'}[self.state]
            return Intent(self.state, depth=None if self.state in ('IDLE', 'ESTOP') else view.depth,
                          motion='hold', hold_reason=hold,
                          manipulator=None if self.state == 'ESTOP' else self._claw_hold(view))
        timeout, failure = SPECS.get(self.state, (None, None))
        if self.state == 'LISTEN_ORDER':
            timeout = 2 * float(self.arena.get('listen_time', 30.)) + 60.    # two listening points + transits
        if timeout is not None and now - self.entered > timeout and failure:
            return self._on_timeout(view, failure)
        if self.started is not None and self.profile != 'qualification':
            intent = self._time_management(view)
            if intent is not None:
                return intent
        intent = self._carrying_check(view)        # payload retention after reacquisition
        if intent is not None:
            return intent
        handler = getattr(self, '_s_' + self.state.lower(), None)
        if handler is None:
            return Intent(self.state, motion='hold', hold_reason='no handler for ' + self.state)
        intent = handler(view)
        intent.state = self.state if intent.state is None else intent.state
        return intent

    def _on_timeout(self, view, failure):
        now = view.now
        state = self.state
        if failure == 'SELECT_DRUM_FALLBACK':
            choice = self._fallback_drum(view)
            if choice is not None:
                self._remember_drum(choice, 'acoustic association timed out; ' + choice[1])
                self._go('APPROACH_DRUM', now, 'drum selection fallback: ' + choice[1])
            else:
                self.task['acquisition'] = 'failed: no drum mapped'
                self._go('FLARES', now, 'no drum observed before timeout')
            return Intent(self.state, motion='hold', hold_reason='selecting fallback')
        if failure == 'GRASP_RETRY':
            if self.magnetic_gripper and state == 'VERIFY_POSSESSION' and self._manip(view).get('ball_present'):
                self.task['reacquisition'] = 'failed: held ball could not clear the rim'
                self._go('RECOVER_CLAW', now, 'stowing the winch after a lift timeout')
                return Intent(self.state, motion='hold', hold_reason='winch lift timed out')
            if self.magnetic_gripper:
                self.magnet_enabled = False
            if not self._retry('GRASP', now, 'ALIGN_GRASP', 'grasp not verified within timeout'):
                self.task['reacquisition'] = 'failed: grasp retries exhausted'
                self._go('RECOVER_CLAW', now, 'grasp retries exhausted')
            return Intent(self.state, motion='hold', hold_reason='grasp retry')
        if failure == 'FLARE_RETRY':
            if not self._retry('FLARE_BUMP', now, 'FLARE_APPROACH', 'golf ball still on flare'):
                self._flare_done('failed: ball not dislodged after retries', view)
            return Intent(self.state, motion='hold', hold_reason='flare retry')
        if failure == 'FLARE_SKIP':
            self._flare_done('skipped: flare not found before timeout', view)
            return Intent(self.state, motion='hold', hold_reason='skipping flare')
        if state == 'LISTEN_ORDER':
            self.memory['listened'] = True
            self.events.append({'t': now, 'event': 'no flare order decoded from the green light: nearest-first, '
                                'no order bonus'})
            self._go('FLARES', now, 'LISTEN_ORDER timed out (no valid order frames)')
            return Intent(self.state, motion='hold', hold_reason='timeout')
        if failure == 'FLARES':
            self._go('FLARES', now, state + ' timed out')
            return Intent(self.state, motion='hold', hold_reason='timeout')
        if state == 'LEAVE_ZONE':
            # Restart the exit once (fresh mat model / exit line); then give up the
            # reacquisition rather than loop: the flares and surfacing still score.
            if not self._retry('LEAVE_ZONE', now, 'LEAVE_ZONE', 'zone exit not confirmed within timeout'):
                self.task['reacquisition'] = 'skipped: zone exit not confirmed'
                self._go('FLARES', now, 'zone exit retries exhausted')
            return Intent(self.state, motion='hold', hold_reason='timeout in LEAVE_ZONE')
        if state == 'ALIGN_GATE' and self.gate is not None:
            # The remembered gate was not confirmed within the timeout: search again AROUND it
            # (not from the start), accepting any new gate pose.
            self.memory['gate_lost'] = self.gate
            self.gate = None
            self.memory.pop('gate_rival', None)
        family = {'CROSS_GATE': 'CROSS_GATE', 'ALIGN_GATE': 'ALIGN_GATE', 'APPROACH_DRUM': 'APPROACH_DRUM',
                  'ALIGN_DROP': 'ALIGN_DROP', 'Q_CROSS_1': 'Q_CROSS', 'Q_CROSS_2': 'Q_CROSS'}.get(state)
        if family and not self._retry(family, now, failure, state + ' timed out'):
            self._go('ABORT_HOLD' if self.profile == 'qualification' else ('FLARES' if 'DRUM' in state or 'DROP' in state
                     else 'ABORT'), now, state + ' retries exhausted')
        elif not family:
            self._go(failure, now, state + ' timed out')
        return Intent(self.state, motion='hold', hold_reason='timeout in ' + state)

    def _time_management(self, view):
        if self.state in ('SURFACE', 'ASCEND_SQUARE', 'ALIGN_SQUARE', 'GOTO_SQUARE', 'ABORT'):
            remaining = self.mission_budget - view.mission_elapsed
            if remaining < 25. and self.state != 'SURFACE':
                self._go('SURFACE', view.now, 'time management: %.0f s left, surfacing now' % remaining)
                return Intent(self.state, depth=0., motion='hold', hold_reason='surfacing (time)')
            return None
        remaining = self.mission_budget - view.mission_elapsed
        square = self._square_prior()
        distance = float(np.linalg.norm(square - view.position[:2])) if square is not None else 0.
        # Transit at ~75 % of the cruise speed (detours, holds) plus the square alignment.
        reserve = distance / max(.2, .75 * float(self.arena.get('cruise_speed', .40))) + 60.
        if remaining < reserve and self.state not in ('PREPARE', 'DIVE', 'IDLE'):
            self._go('GOTO_SQUARE', view.now, 'time management: %.0f s left < %.0f s reserve' % (remaining, reserve))
            return Intent(self.state, motion='hold', hold_reason='replanning for surfacing (time)')
        return None

    # ── helpers ───────────────────────────────────────────────────────
    def _claw_hold(self, view):
        if self.profile == 'navigation_demo':
            return None
        holding = self.task['reacquisition'].startswith('holding')
        finger = self._pickup_finger() if self.magnetic_gripper and holding else FINGER_CLOSED
        return {'extension': 0., 'finger': finger}

    def _tracks(self, view, label, min_hits=2, max_age=None):
        out = [t for t in view.targets if t.label == label and t.hits >= min_hits]
        if max_age is not None:
            out = [t for t in out if view.now - t.stamp <= max_age]
        return out

    def _square_prior(self):
        prior = self.arena.get('surfacing_square_xy')
        return None if prior is None else np.asarray(prior, float)

    def _gate_geometry(self, gate):
        normal = _unit(gate.normal[:2]) if gate.normal is not None else np.array([1., 0.])
        # Rule 9.1: the gate stands on a line parallel to the pool side, so its normal is
        # along the pool axis (odometry is pool-aligned). A monocular post-keypoint fit at
        # range or from an oblique view can be tens of degrees off: beyond the tolerance the
        # axis is used instead (configurable: gate_normal_axis / gate_normal_tolerance_deg).
        axis = self.arena.get('gate_normal_axis', [1., 0.])
        if axis is not None:
            axis = _unit(np.asarray(axis, float))
            if normal @ axis < 0:
                axis = -axis
            tolerance = math.radians(self.arena.get('gate_normal_tolerance_deg', 15.))
            if math.acos(float(np.clip(normal @ axis, -1., 1.))) > tolerance:
                normal = axis
        if self.memory.get('gate_direction') is not None and normal @ self.memory['gate_direction'] < 0:
            normal = -normal
        return np.asarray(gate.position[:2], float), normal

    def _rim_z(self, drum):
        return float(drum.position[2] + drum.height / 2) if drum is not None else None

    def _drum_depth(self, rim_z, extra=0.):
        # Base depth that puts the LOWEST vehicle point (stowed claw finger tips, 8.4 cm
        # below the hull bottom) DRUM_RIM_CLEARANCE (+extra) above the rim. The planner
        # uses the same lowest point for its vertical-overlap test.
        lowest = MAGNET_STOWED_LOWEST_Z if self.magnetic_gripper else STOWED_LOWEST_Z
        base_z = rim_z + DRUM_RIM_CLEARANCE + extra - lowest
        return float(np.clip(-base_z, .25, 1.6))

    def _work_depth(self, rim_z=None):
        """Vehicle depth over the drum while the ball is dropped or picked up: rope winch at the
        rim-viewing height (the overhead rim fix stays valid during the whole payout), rigid
        stage at the drop height."""
        rim_z = self.drum['rim_z'] if rim_z is None else rim_z
        return self._drum_depth(rim_z, extra=ROPE_WORK_EXTRA if self.rope_winch else 0.)

    def _manip(self, view):
        return view.manipulator or {}

    def _fingers_open(self, manip):
        """Release / pickup readiness. An electromagnet head has no fingers to open."""
        return bool(manip.get('fingers_open')) or not self.has_fingers

    def _fingers_closed(self, manip):
        return bool(manip.get('fingers_closed')) or not self.has_fingers

    # ── common states ─────────────────────────────────────────────────
    def _s_prepare(self, view):
        local = self._local()
        manip = self._manip(view)
        missing = []
        if not view.localization_ok:
            missing.append('localization not tracking')
        if view.depth is None:
            missing.append('no depth')
        if self.profile == 'full_tasks':
            if not manip:
                missing.append('no manipulator feedback')
            elif manip.get('state') == 'FAULT':
                missing.append('manipulator fault: ' + manip.get('last_event', ''))
            elif not manip.get('ball_present'):
                missing.append('payload ball not detected in claw')
        if missing:
            local['missing'] = missing
            return Intent('PREPARE', depth=view.depth, motion='hold', hold_reason='preflight: ' + '; '.join(missing),
                          manipulator={'extension': 0., 'finger': FINGER_CLOSED} if self.profile == 'full_tasks' else None)
        self.started = view.now
        self._go('DIVE', view.now, 'preflight checks passed', {'ball_present': bool(manip.get('ball_present'))})
        return Intent('DIVE', depth=self.cruise_depth, motion='hold', hold_reason='diving')

    def _s_dive(self, view):
        local = self._local()
        target = self.memory.get('qual_depth', .5) if self.profile == 'qualification' else self.cruise_depth
        if view.depth is not None and abs(view.depth - target) < .06:
            local.setdefault('since', view.now)
            if view.now - local['since'] > 1.0:
                nxt = 'Q_SEARCH_GATE' if self.profile == 'qualification' else 'SEARCH_GATE'
                self._go(nxt, view.now, 'submerged at %.2f m (rule: submerge before leaving start zone)' % view.depth)
        else:
            local.pop('since', None)
        return Intent('DIVE', depth=target, motion='hold', hold_reason='diving to %.2f m' % target,
                      manipulator={'extension': 0., 'finger': FINGER_CLOSED} if self.profile == 'full_tasks' else None)

    def _search_pattern(self, view, x_range, y_amplitude, period=24.):
        """Repeatable lawnmower over a prior band (start frame); never uses hidden coordinates."""
        local = self._local()
        t = view.now - self.entered
        lane = int(t // period)
        progress = (t % period) / period
        x0, x1 = x_range
        x = x0 + (x1 - x0) * min(1., lane * .25 + progress * .25)
        y = y_amplitude * (1 if lane % 2 == 0 else -1) * (2 * progress - 1)
        local['pattern_lane'] = lane
        return np.array([x, y])

    def _gate_poses(self, view):
        """Validated gate poses (structural PnP / sonar posts, >= 3 hits, < 30 s), freshest first."""
        poses = [t for t in view.targets if t.label == 'gate' and t.normal is not None and t.hits >= 3 and
                 t.method in GATE_POSE_METHODS and view.now - t.stamp < 30.]
        if view.gate is not None and all(view.gate is not t for t in poses):
            poses.append(view.gate)
        return sorted(poses, key=lambda t: -t.stamp)

    def _remember_gate(self, view):
        """One remembered navigation gate, never dropped before the crossing. Every new validated
        pose within GATE_ASSOCIATION_M of it refines it, whatever its tracker id (the tracker may
        split one gate into several tracks after a gap; v4.0.3 ignored a new id more than 0.5 m
        away, so a long-range estimate was never corrected). A pose far from the memory is a
        rival: it replaces the memory only after GATE_RIVAL_FIXES fixes while the memory itself
        goes unseen (a single false detection never steals the gate)."""
        poses = self._gate_poses(view)
        if not poses:
            return
        if self.gate is None:
            t = poses[0]
            centre, normal = self._gate_geometry(t)
            if normal @ (centre - view.position[:2]) < 0:
                normal = -normal
            self.memory['gate_direction'] = normal
            self.gate = {'centre': centre, 'normal': normal, 'track_id': t.track_id, 'z': float(t.position[2]),
                         'method': t.method, 'hits': int(t.hits), 'stamp': t.stamp, 'seen': view.now, 'fixes': 1,
                         'range': float(np.linalg.norm(centre - view.position[:2]))}
            self.events.append({'t': view.now, 'event': 'gate measured %.1f m away (%s)' % (self.gate['range'], t.method)})
            return
        for t in poses:
            if t.stamp <= self.gate.get('stamp', -1e9) + 1e-6:
                break                                   # freshest first: nothing newer
            centre, normal = self._gate_geometry(t)
            if float(np.linalg.norm(centre - self.gate['centre'])) <= GATE_ASSOCIATION_M:
                hits = int(t.hits) if t.track_id == self.gate.get('track_id') else self.gate.get('hits', 0) + 1
                self.gate.update({'centre': centre, 'normal': normal, 'track_id': t.track_id, 'z': float(t.position[2]),
                                  'method': t.method, 'hits': max(self.gate.get('hits', 0), hits), 'stamp': t.stamp,
                                  'seen': view.now, 'fixes': self.gate.get('fixes', 0) + 1,
                                  'range': float(np.linalg.norm(centre - view.position[:2]))})
                return
            rival = self.memory.get('gate_rival')
            if rival is not None and float(np.linalg.norm(centre - rival['centre'])) < 1.0:
                if t.stamp > rival['stamp']:
                    rival.update(centre=centre, stamp=t.stamp, fixes=rival['fixes'] + 1, track=t)
            else:
                self.memory['gate_rival'] = {'centre': centre, 'stamp': t.stamp, 'fixes': 1, 'track': t}
            rival = self.memory['gate_rival']
            unseen = view.now - self.gate.get('seen', self.gate.get('stamp', -1e9))
            if rival['fixes'] >= GATE_RIVAL_FIXES and unseen > 6. and view.now - rival['stamp'] < 2.:
                self.events.append({'t': view.now, 'event': 'gate memory replaced: the remembered gate unseen for '
                                    '%.0f s, another gate measured %d times' % (unseen, rival['fixes'])})
                self.memory['gate_lost'] = self.gate
                self.gate = None
                self.memory.pop('gate_rival', None)
                self._remember_gate(view)
            return

    def _gate_axis_yaw(self):
        axis = self.arena.get('gate_normal_axis') or [1., 0.]
        return math.atan2(float(axis[1]), float(axis[0]))

    def _gate_look_x(self):
        """Search line: GATE_LOOK_STANDOFF before the gate-line prior, at least
        GATE_ORANGE_CLEARANCE beyond the orange-flare zone, never closer than 1.8 m to the line."""
        line = float(self.arena.get('gate_line_x', 11.7))
        look = line - GATE_LOOK_STANDOFF
        orange = self.arena.get('orange_zone_x')
        if orange is not None:
            look = max(look, float(orange[1]) + GATE_ORANGE_CLEARANCE)
        return min(look, line - 1.8)

    def _gate_box_hint(self, view):
        """Lateral position of a gate seen but not validated yet (a detector box without a
        structural pose, or a fitted track with fewer than 3 sightings), seen within 4 s: the
        search parks square in front of it, where the 4-point fit works best."""
        line = float(self.arena.get('gate_line_x', 11.7))
        # near the gate line only: the coloured flares stand >= 2.4 m beyond it (a red + another rod
        # mistaken for a gate box must not pull the search away)
        # any gate seen but not yet validated: a detector box, or a fitted track with < 3 sightings
        boxes = [t for t in view.targets if t.label == 'gate' and view.now - t.stamp < 4.
                 and abs(float(t.position[0]) - line) < 2.
                 and (t.normal is None or t.hits < 3 or t.method not in GATE_POSE_METHODS)]
        if not boxes:
            return None
        return float(max(boxes, key=lambda t: t.stamp).position[1])

    def _s_search_gate(self, view):
        self._remember_gate(view)
        if self.gate is not None:
            self._go('ALIGN_GATE', view.now, 'gate pose validated (%s), %.1f m away' % (
                self.gate['method'], float(np.linalg.norm(self.gate['centre'] - view.position[:2]))),
                {'distance_m': float(np.linalg.norm(self.gate['centre'] - view.position[:2]))})
            return self._s_align_gate(view)
        local = self._local()
        look_x = self._gate_look_x()
        lost = self.memory.get('gate_lost')
        centre_y = float(lost['centre'][1]) if lost is not None else float(self.arena.get('gate_hint_y', 0.) or 0.)
        bounds = self.arena.get('pool_bounds')
        y_min, y_max = (bounds[2] + 1.2, bounds[3] - 1.2) if bounds is not None else (-1e9, 1e9)
        if 'legs' not in local:
            # dash straight toward the gate line (the camera sees +-3.6 m of it from 6 m), then an
            # expanding sideways sweep on the look line, toward the drawn / hinted side first
            first = 1. if float(self.arena.get('gate_search_first_side', 1.)) >= 0 else -1.
            legs = [centre_y]
            for reach in GATE_SWEEP_LEGS:
                for side in (first, -first):
                    y = float(np.clip(centre_y + side * reach, y_min, y_max))
                    if all(abs(y - q) > .5 for q in legs):
                        legs.append(y)
            local['legs'], local['leg'] = legs, 0
        hint = self._gate_box_hint(view)
        if hint is not None and y_min <= hint <= y_max:
            goal = np.array([look_x, hint])             # an unvalidated gate box: go and look square-on
            reason = 'gate box seen: moving in front of it'
        else:
            goal = np.array([look_x, local['legs'][local['leg'] % len(local['legs'])]])
            reason = 'searching the gate line (leg %d)' % local['leg']
            if float(np.linalg.norm(goal - view.position[:2])) < .5:
                local['leg'] += 1
        event = '' if local.get('announced') else 'searching the gate: dash to the look line %.1f m, then sweep' % look_x
        local['announced'] = True
        return Intent('SEARCH_GATE', goal=goal, yaw=self._gate_axis_yaw(), depth=self.cruise_depth, camera='front',
                      face_travel=False, hold_reason=reason, event=event)

    def _gate_depth(self, gate_z):
        # Centre the hull vertically in the 1.5 m opening, limited to the pool.
        return float(np.clip(-(gate_z), .45, 1.05))

    def _gate_frame(self, view):
        g = self.gate
        centre, normal = np.asarray(g['centre'], float), np.asarray(g['normal'], float)
        tangent = np.array([-normal[1], normal[0]])
        offset = view.position[:2] - centre
        return centre, normal, tangent, -float(offset @ normal), float(offset @ tangent)

    def _s_align_gate(self, view):
        """Lock on the remembered gate: keep it in the camera, move onto its centre line inside
        the crossing window and cross from there without stopping. Without a fix for
        GATE_REACQUIRE_AFTER while looking at it: look again from 3.4 m and +-1.3 m to the side.
        Never a global search restart while the gate is remembered."""
        self._remember_gate(view)
        local = self._local()
        centre, normal, tangent, ahead, lateral = self._gate_frame(view)
        axis_yaw = math.atan2(normal[1], normal[0])
        depth = self._gate_depth(self.gate['z'])
        seen = self.gate.get('seen', self.gate.get('stamp', -1e9))
        fresh = view.now - seen < GATE_FRESH
        to_gate = centre - view.position[:2]
        look_yaw = math.atan2(to_gate[1], to_gate[0])
        heading_err = abs(wrap_angle(axis_yaw - view.yaw))
        depth_ok = view.depth is not None and abs(view.depth - depth) < .10
        in_window = GATE_CROSS_WINDOW[0] <= ahead <= GATE_CROSS_WINDOW[1]
        aligned = in_window and abs(lateral) < GATE_CROSS_LATERAL and heading_err < .15 and depth_ok
        if aligned and fresh:
            self._go('CROSS_GATE', view.now, 'on the gate centre line %.1f m in front (lateral %.2f m)' % (ahead, lateral),
                     {'lateral_m': lateral, 'ahead_m': ahead, 'heading_err_rad': heading_err})
            return self._s_cross_gate(view)
        waited = False
        if aligned:
            # Close up the detector may stop reporting the gate (turbid / colour-shifted water). A
            # gate measured >= GATE_BLIND_HITS times is crossed on its remembered geometry after a
            # short wait; completion is still measured by odometry.
            local.setdefault('aligned_since', view.now)
            waited = view.now - local['aligned_since'] > GATE_BLIND_WAIT
            if waited and self.gate.get('hits', 0) >= GATE_BLIND_HITS:
                self._go('CROSS_GATE', view.now, 'aligned; gate not re-detected: crossing on the remembered gate '
                         '(%d hits)' % self.gate.get('hits', 0), {'lateral_m': lateral, 'blind': True})
                return self._s_cross_gate(view)
        else:
            local.pop('aligned_since', None)
        # Reacquire: looking where the gate should be, close enough to see all of it, no fix.
        looking = abs(wrap_angle(look_yaw - view.yaw)) < .35 and 1.2 < ahead < 5.
        if fresh or not looking or aligned:
            local.pop('blind_since', None)
            if fresh:
                local.pop('reacquire', None)
        else:
            local.setdefault('blind_since', view.now)
            if 'reacquire' not in local and view.now - local['blind_since'] > GATE_REACQUIRE_AFTER:
                local['reacquire'] = {'k': 0, 't': None}
                self.events.append({'t': view.now, 'event': 'gate not in view where remembered: looking again'})
        if 'reacquire' in local and not fresh and (not aligned or waited):
            # (v4.0.5: aligned at a look point, stay for the blind-crossing wait - the look points
            # used to move on after 4 s, before the 6 s wait, so the vehicle went left and right)
            rq = local['reacquire']
            k = rq['k'] % len(GATE_REACQUIRE_POINTS)
            front, side = GATE_REACQUIRE_POINTS[k]
            goal = centre - normal * front + tangent * side
            if float(np.linalg.norm(goal - view.position[:2])) < .4:
                rq['t'] = rq['t'] if rq['t'] is not None else view.now
                if view.now - rq['t'] > GATE_REACQUIRE_DWELL:
                    rq['k'], rq['t'] = rq['k'] + 1, None
            to_gate = centre - goal
            return Intent('ALIGN_GATE', goal=goal, yaw=math.atan2(to_gate[1], to_gate[0]), depth=depth, camera='front',
                          motion='cruise', face_travel=False, hold_reason='looking for the remembered gate')
        # Move onto the centre line at the current distance (2.2-3.4 m), facing the gate; no
        # closer than 3 m before the opening depth is reached (from cruise depth the gate's feet
        # leave the image inside ~2.4 m and the 4-point fit fails).
        target_ahead = float(np.clip(ahead, GATE_STANDOFF if depth_ok else 3.0, 3.4))
        goal = centre - normal * target_ahead
        if abs(lateral) < .35 and ahead < 4.:
            yaw = axis_yaw                       # nearly on the line: the gate is centred anyway
        else:
            yaw = look_yaw                       # keep the whole gate in the image
        near = float(np.linalg.norm(goal - view.position[:2])) < .8
        return Intent('ALIGN_GATE', goal=goal, yaw=yaw, depth=depth, motion='precision' if near else 'cruise',
                      camera='front', face_travel=False,
                      hold_reason='' if fresh or not aligned else 'waiting for a fresh gate fix')

    def _s_cross_gate(self, view):
        self._remember_gate(view)              # close-range fixes refine the centre line on the way through
        centre, normal = self.gate['centre'], self.gate['normal']
        yaw = math.atan2(normal[1], normal[0])
        depth = self._gate_depth(self.gate['z'])
        exit_point = centre + normal * (HULL_LENGTH / 2 + GATE_PASS_MARGIN + .45)
        along = float((view.position[:2] - centre) @ normal)
        if view.depth is not None and abs(view.depth - depth) > .12:
            return Intent('CROSS_GATE', goal=None, yaw=yaw, depth=depth, motion='hold',
                          hold_reason='waiting for gate opening depth (%.2f m)' % depth)
        if along > HULL_LENGTH / 2 + GATE_PASS_MARGIN:
            # Evidence: estimated rear-of-hull position past the plane while the gate was
            # measured within the last seconds (relative geometry, not absolute pose).
            self.task['navigation'] = True
            self.nav_complete_time = view.now
            nxt = 'Q_UTURN' if self.profile == 'qualification' else self._after_navigation()
            self._go(nxt, view.now, 'gate passed: rear of hull %.2f m beyond the gate plane' % (along - HULL_LENGTH / 2),
                     {'along_m': along})
            return Intent(self.state, goal=exit_point, yaw=yaw, depth=depth, motion='gate', direct=True,
                          event='navigation task complete (estimated full-hull passage)')
        return Intent('CROSS_GATE', goal=exit_point, yaw=yaw, depth=depth, motion='gate', direct=True, camera='front',
                      max_speed=GATE_CROSS_SPEED)

    def _after_navigation(self):
        if self.arena.get('task_order', 'drums_first') == 'flares_first':
            return 'LISTEN_ORDER'
        return 'SELECT_DRUM'

    # ── communication: flare order over the team's green light ────────
    def _s_listen_order(self, view):
        """Face the team's lamp in the starting zone and wait for a decoded order (the
        green_light_receiver forwards validated frames; the planner hands the order to the
        FSM only after Navigation). Listening point: in place if the lamp is within
        `listen_range`, else on the line toward the lamp at that range (kept inside the pool
        prior). If nothing arrives within `listen_time`, move to `listen_range_close` and wait
        again; then continue without the order (nearest-first, no order bonus)."""
        local = self._local()
        if view.flare_order:
            self.memory['listened'] = True
            self._go('FLARES', view.now, 'flare order received over the green light',
                     {'order': '-'.join(l[0].upper() for l in view.flare_order)})
            return Intent('FLARES', motion='hold', hold_reason='order received')
        lamp = np.asarray(self.arena.get('topside_xy', [-.5, .45]), float)
        phase = local.setdefault('phase', 0)
        ranges = (float(self.arena.get('listen_range', 16.)), float(self.arena.get('listen_range_close', 9.)))
        if 'goal' not in local:
            to_lamp = lamp - view.position[:2]
            distance = float(np.linalg.norm(to_lamp))
            limit = ranges[min(phase, 1)]
            goal = view.position[:2].copy() if distance <= limit else lamp - _unit(to_lamp) * limit
            bounds = self.arena.get('pool_bounds')
            if bounds is not None:
                goal = np.clip(goal, [bounds[0] + 1.2, bounds[2] + 1.2], [bounds[1] - 1.2, bounds[3] - 1.2])
            local['goal'], local['since'] = goal, None
        goal = local['goal']
        toward = lamp - view.position[:2]
        yaw = math.atan2(toward[1], toward[0])
        at_goal = float(np.linalg.norm(goal - view.position[:2])) < .5
        if at_goal and abs(wrap_angle(yaw - view.yaw)) < .2:
            local['since'] = local.get('since') or view.now
        wait = float(self.arena.get('listen_time', 30.))
        if local.get('since') is not None and view.now - local['since'] > wait:
            if phase == 0:
                local.clear()
                local['phase'] = 1
                self.events.append({'t': view.now, 'event': 'no order frames at %.0f m: moving closer to the lamp' % ranges[0]})
            else:
                self.memory['listened'] = True
                self.events.append({'t': view.now, 'event': 'no flare order decoded from the green light: '
                                    'nearest-first, no order bonus'})
                self._go('FLARES', view.now, 'no flare order received')
                return Intent('FLARES', motion='hold')
        event = '' if local.get('said') else 'listening for the flare order (green light, %.0f m)' % ranges[min(phase, 1)]
        local['said'] = True
        return Intent('LISTEN_ORDER', goal=goal, yaw=yaw, depth=self.cruise_depth, camera='front',
                      motion='precision' if at_goal else 'cruise', manipulator=self._claw_hold(view),
                      hold_reason='' if not at_goal else 'listening for the green light', event=event)

    # ── acquisition ───────────────────────────────────────────────────
    def _drum_candidates(self, view):
        """Confirmed drum tracks that are physically plausible: inside the target-zone
        prior (all drums stand on the mat; 2 m margin for the prior) and with the rim
        0.6-2.0 m below the surface."""
        out = []
        zone = self.arena.get('target_zone_xy')
        half_w = self.arena.get('target_zone_width', 2.) / 2 + 2.
        half_l = self.arena.get('target_zone_length', 8.) / 2 + 2.
        for t in view.targets:
            if t.label not in ('red_drum', 'blue_drum') or t.hits < 3:
                continue
            rim_depth = -(t.position[2] + t.height / 2)
            if not .6 <= rim_depth <= 2.0:
                continue
            if zone is not None and (abs(t.position[0] - zone[0]) > half_w or abs(t.position[1] - zone[1]) > half_l):
                continue
            out.append(t)
        return out

    def _fallback_drum(self, view):
        drums = self._drum_candidates(view)
        blue = [d for d in drums if d.label == 'blue_drum']
        if blue:
            return min(blue, key=lambda d: np.linalg.norm(d.position[:2] - view.position[:2])), 'blue drum (30 pts, visually unique)'
        red = [d for d in drums if d.label == 'red_drum']
        if red:
            return min(red, key=lambda d: np.linalg.norm(d.position[:2] - view.position[:2])), 'nearest red drum (10 pts unless pinger)'
        return None

    def _remember_drum(self, choice, reason):
        drum = choice[0] if isinstance(choice, tuple) else choice
        self.drum = {'track_id': int(drum.track_id), 'xy': np.asarray(drum.position[:2], float), 'z': float(drum.position[2]),
                     'rim_z': float(drum.position[2] + drum.height / 2), 'label': drum.label, 'reason': reason,
                     'stamp': float(drum.stamp)}

    def _refresh_drum(self, view, max_jump=.6):
        if self.drum is None:
            return None
        best = None
        for t in view.targets:
            if t.label not in ('red_drum', 'blue_drum'):
                continue
            d = float(np.linalg.norm(t.position[:2] - self.drum['xy']))
            if (t.track_id == self.drum['track_id'] or d < max_jump) and (best is None or d < best[0]):
                best = (d, t)
        if best is not None and best[1].label == self.drum['label']:
            t = best[1]
            rim = float(t.position[2] + t.height / 2)
            self.drum.update({'track_id': int(t.track_id), 'xy': np.asarray(t.position[:2], float), 'stamp': float(t.stamp)})
            # The rim height measured from fresh relative overhead fixes (ALIGN_DROP) is kept
            # unless a track agrees with it: a single bad fit fused into the map must not
            # lower the overflight height onto the rim.
            if not self.drum.get('rim_measured') or (not self.magnetic_gripper and abs(rim - self.drum['rim_z']) < .08):
                self.drum.update({'z': float(t.position[2]), 'rim_z': rim})
            return t
        return None

    def _s_select_drum(self, view):
        local = self._local()
        drums = self._drum_candidates(view)
        association = view.acoustic.get('association') or {}
        ranked = sorted(((p, tid) for tid, p in association.items()), reverse=True)
        red_ids = {d.track_id: d for d in drums if d.label == 'red_drum'}
        if ranked and ranked[0][1] in red_ids:
            p0 = ranked[0][0]
            p1 = ranked[1][0] if len(ranked) > 1 else 0.
            if p0 >= .80 and p0 - p1 >= .35 and not view.acoustic.get('ambiguous', False):
                drum = red_ids[ranked[0][1]]
                self._remember_drum(drum, 'acoustic/visual association p=%.2f (margin %.2f)' % (p0, p0 - p1))
                self._go('APPROACH_DRUM', view.now, 'pinger drum selected', {'posterior': p0, 'margin': p0 - p1,
                                                                             'track_id': int(drum.track_id)})
                return self._s_approach_drum(view)
        # Survey the target-zone prior while bearings accumulate (baseline for association).
        zone = self.arena.get('target_zone_xy', [21.7, 0.])
        length = self.arena.get('target_zone_length', 8.)
        t = view.now - self.entered
        sweep = math.sin(t * 2 * math.pi / 40.) * (length / 2 + .5)
        standoff = np.asarray(zone, float) + np.array([-2.6, sweep])
        bearing = view.acoustic.get('bearing')
        yaw = math.atan2(bearing[1], bearing[0]) if bearing is not None else 0.
        local['drums_seen'] = len(drums)
        return Intent('SELECT_DRUM', goal=standoff, yaw=yaw, depth=self.cruise_depth, camera='front', face_travel=False,
                      event='' if local.get('said') else 'surveying drums and accumulating pinger bearings')

    def _s_approach_drum(self, view):
        drum_track = self._refresh_drum(view)
        if self.drum is None:
            self._go('SELECT_DRUM', view.now, 'no remembered drum')
            return Intent('SELECT_DRUM', motion='hold')
        rim = self.drum['rim_z']
        tool_goal = self.drum['xy']
        yaw = view.yaw if 'approach_yaw' not in self.memory else self.memory['approach_yaw']
        self.memory.setdefault('approach_yaw', view.yaw)
        base_goal = base_xy_for_tool(tool_goal, yaw)
        distance = float(np.linalg.norm(base_goal - view.position[:2]))
        # overflight 10 cm higher than the drop height; rope winch: straight to the rim-viewing
        # (work) height, which is higher still
        depth = self._work_depth(rim) if self.rope_winch else self._drum_depth(rim, extra=.10)
        if distance > 2.0:
            # Long transit (through the flare band) at cruise depth or deeper: the obstacle
            # sonar slice then crosses the 80 cm flare rods; climb to overflight height only
            # near the mat.
            depth = max(depth, self.cruise_depth)
        if view.depth is not None and abs(view.depth - depth) > .08 and distance < 1.3:
            # Do not cross the rim before the hull and claw are high enough.
            stage = self.drum['xy'] - _unit(self.drum['xy'] - view.position[:2]) * 1.3
            return Intent('APPROACH_DRUM', goal=stage, yaw=yaw, depth=depth, motion='precision',
                          hold_reason='', event='adjusting height before drum overflight')
        if distance < .25:
            self._go('ALIGN_DROP' if self.profile == 'full_tasks' else 'DEMO_DRUM_STANDOFF', view.now,
                     'above selected drum', {'distance_m': distance})
        return Intent('APPROACH_DRUM', goal=base_goal, yaw=yaw, depth=depth, motion='precision' if distance < 1.2 else 'cruise',
                      camera='down' if distance < 1.5 else 'front',
                      permissions=self._drum_permission('over_drum'))

    def _s_demo_drum_standoff(self, view):
        local = self._local()
        local.setdefault('since', view.now)
        if view.now - local['since'] > 2.0:
            self.task['acquisition'] = 'navigation demo: reached selected drum; no ball deployed'
            self._go('LEAVE_ZONE', view.now, 'navigation demo standoff complete (no physical action)')
        return Intent('DEMO_DRUM_STANDOFF', goal=base_xy_for_tool(self.drum['xy'], self.memory['approach_yaw']),
                      yaw=self.memory['approach_yaw'], depth=self._drum_depth(self.drum['rim_z'], .10), motion='precision',
                      camera='down', event='navigation demo: no ball deployment is claimed')

    def _visual_drum(self, view):
        """Freshest down-camera drum measurement for the remembered drum (odom)."""
        track = self._refresh_drum(view, max_jump=.4)
        if track is not None and track.camera == 'down' and view.now - track.stamp < 1.0:
            return track
        return None

    def _overhead_drum(self, view, max_age=.6):
        """Freshest base-frame overhead measurement of the selected drum (relative; no odometry).
        With valid localization it must agree with the remembered drum position."""
        if self.drum is None:
            return None
        c, s_ = math.cos(view.yaw), math.sin(view.yaw)
        best = None
        for t in view.relative:
            if t.camera != 'down' or t.method != 'overhead_colour_disc' or t.label != self.drum['label'] or \
                    view.now - t.stamp > max_age:
                continue
            world = view.position[:2] + np.array([c * t.position[0] - s_ * t.position[1], s_ * t.position[0] + c * t.position[1]])
            if view.localization_ok and np.linalg.norm(world - self.drum['xy']) > .6:
                continue
            tool = tcp_base(0.)[:2]
            score = float(np.linalg.norm(t.position[:2] - tool))
            if best is None or score < best[0]:
                best = (score, t, world)
        if best is None:
            return None
        _, t, world = best
        return {'xy_base': np.asarray(t.position[:2], float), 'z_base': float(t.position[2]), 'world_xy': world,
                'stamp': float(t.stamp), 'std': math.sqrt(max(0., float(np.linalg.eigvalsh(t.covariance[:2, :2]).max())))}

    def _servo_error(self, local, target_base_xy, extension, now):
        """Tool-to-target error (base frame) and its rate from successive relative fixes."""
        error = np.asarray(target_base_xy, float) - tcp_base(extension)[:2]
        previous = local.get('servo_prev')
        rate = None
        if previous is not None and now - previous[0] > .05:
            rate = float(np.linalg.norm(error - previous[1]) / (now - previous[0]))
        if previous is None or now - previous[0] > .25:
            local['servo_prev'] = (now, error.copy())
            local['servo_rate'] = rate if rate is not None else local.get('servo_rate')
        return error, local.get('servo_rate')

    def _s_align_drop(self, view):
        """Two-stage visual servo: view the whole rim from higher up, then descend to the
        drop height while servoing on the overhead rim fit (base frame, no odometry)."""
        local = self._local()
        yaw = self.memory.get('approach_yaw', view.yaw)
        stage = local.setdefault('stage', 'view')
        rel = self._overhead_drum(view)
        if rel is not None:
            local['seen'] = view.now
            if view.depth is not None:
                # Rim height in the pool frame from the relative fix (pressure depth + offset).
                rim = -view.depth + rel['z_base'] + .15
                self.drum['rim_z'] = .8 * self.drum['rim_z'] + .2 * rim
                local['rim_fixes'] = local.get('rim_fixes', 0) + 1
                if local['rim_fixes'] >= 5:
                    self.drum['rim_measured'] = True
            if view.localization_ok:
                self.drum['xy'] = .7 * self.drum['xy'] + .3 * rel['world_xy']
        drop_depth = self._work_depth()
        view_depth = self._drum_depth(self.drum['rim_z'], extra=.25)
        error, rate = (None, None)
        if rel is not None:
            error, rate = self._servo_error(local, rel['xy_base'], 0., view.now)
        if stage == 'view':
            depth = view_depth
            if error is not None and np.linalg.norm(error) < .10 and view.depth is not None and abs(view.depth - depth) < .06:
                local['stage'] = 'descend'
        else:
            depth = drop_depth
            if view.now - local.get('seen', -1e9) > 2.5:
                local['stage'] = 'view'           # lost the rim: go back up to see all of it
        settled = (stage == 'descend' and error is not None and np.linalg.norm(error) < .045 and rate is not None and
                   rate < .04 and view.depth is not None and abs(view.depth - drop_depth) < .05 and
                   abs(wrap_angle(yaw - view.yaw)) < .1)
        if settled:
            local.setdefault('since', view.now)
            if view.now - local['since'] > 1.0:
                self._go('DEPLOY_BALL', view.now, 'claw aligned over drum opening (overhead rim fit)',
                         {'tool_error_m': float(np.linalg.norm(error)), 'error_rate_m_s': rate,
                          'measurement': 'overhead_colour_disc', 'rim_z': self.drum['rim_z']})
        else:
            local.pop('since', None)
        if error is None and view.now - self.entered > 12. and view.now - local.get('seen', -1e9) > 12.:
            # Not visible from the remembered position: small square search at viewing height.
            k = int((view.now - self.entered) // 6.) % 4
            offset = .35 * np.array([[1, 0], [0, 1], [-1, 0], [0, -1]][k])
            tool_goal = self.drum['xy'] + offset
        else:
            tool_goal = self.drum['xy']
        return Intent('ALIGN_DROP', tool_goal=tool_goal, yaw=yaw, depth=depth, motion='manipulation', camera='down',
                      max_speed=.08, tool_error_body=error,
                      hold_reason='' if error is not None else 'searching for the drum rim in the down camera',
                      permissions=self._drum_permission('over_drum'),
                      manipulator={'extension': 0., 'finger': FINGER_CLOSED})

    def _drum_permission(self, kind):
        """Planner permission for the selected drum: track id, centre (covers duplicate
        tracks of the same drum) and the measured rim height."""
        return [{'kind': kind, 'track_id': self.drum['track_id'], 'centre': np.asarray(self.drum['xy'], float).tolist(),
                 'radius': DRUM_FOOTPRINT_RADIUS, 'rim_z': float(self.drum['rim_z'])}]

    def _hold_over(self, view, xy_tool, depth, state, extension, finger, camera='down', reason='', target='drum'):
        intent = Intent(state, tool_goal=xy_tool, yaw=self.memory.get('approach_yaw', view.yaw), depth=depth,
                        motion='manipulation', camera=camera, max_speed=.06, hold_reason=reason,
                        manipulator={'extension': float(np.clip(extension, 0., CLAW_TRAVEL)), 'finger': finger},
                        permissions=self._drum_permission('tool_in_drum'))
        if max(extension, self._manip(view).get('extension', 0.)) > .03:
            # Claw lowered into the drum: never chase the odometry goal (a re-anchoring
            # correction would drag the claw sideways). Hold still, or make small
            # corrections on a fresh RELATIVE fix of the target (drum rim or ball).
            error = None
            if target == 'drum':
                rel = self._overhead_drum(view)
                if rel is not None:
                    error = rel['xy_base'] - tcp_base(0.)[:2]
            elif not (self.magnetic_gripper and self._manip(view).get('ball_present')):
                ball = self._ball_in_drum(view, max_age=.6)
                position = self._pickup_position_base(view, ball)
                if position is not None:
                    error = position - tcp_base(0.)[:2]
            if error is None or np.linalg.norm(error) > .08:
                error = np.zeros(2)
            intent.tool_error_body = error
        return intent

    def _drop_extension(self, view):
        base_z = -view.depth if view.depth is not None else -self._work_depth()
        tcp_offset = tcp_base(0., self.magnetic_gripper)[2]
        return float(base_z + tcp_offset - (self.drum['rim_z'] - DROP_BALL_DEPTH))

    def _s_deploy_ball(self, view):
        local = self._local()
        manip = self._manip(view)
        depth = self._work_depth()
        q = local.setdefault('q', self._drop_extension(view))
        if manip.get('stalled'):
            # Stow first (RECOVER_CLAW holds position: no lateral motion with the claw
            # lowered), then re-align over the opening and try again while retries remain.
            if self._retry('DEPLOY_BALL', view.now, 'RECOVER_CLAW', 'claw extension obstructed'):
                self.memory['claw_recovery_next'] = 'ALIGN_DROP'
            else:
                self.task['acquisition'] = 'failed: extension obstructed'
                self.memory['claw_recovery_next'] = 'FLARES'
                self._go('RECOVER_CLAW', view.now, 'claw extension obstructed; drop retries exhausted')
            return self._hold_over(view, self.drum['xy'], depth, self.state, 0., FINGER_CLOSED, reason='claw stalled')
        reached = abs(manip.get('extension', 0.) - q) < .015
        if not reached:
            return self._hold_over(view, self.drum['xy'], depth, 'DEPLOY_BALL', q, FINGER_CLOSED,
                                   reason='extending claw to %.2f m' % q)
        if self.rope_winch and view.now - local.setdefault('reached_at', view.now) < ROPE_SETTLE:
            # the ball hangs on the rope: let the pendulum settle over the opening first
            return self._hold_over(view, self.drum['xy'], depth, 'DEPLOY_BALL', q, FINGER_CLOSED,
                                   reason='rope paid out to %.2f m: settling' % q)
        local.setdefault('opened_at', view.now)
        if self.magnetic_gripper and self._fingers_open(manip):
            self.magnet_enabled = False
        if self._fingers_open(manip) and not manip.get('ball_present'):
            self.memory['carrying'] = False
            self._go('CONFIRM_DROP', view.now, 'release confirmed by feedback',
                     {'fingers_open': True, 'ball_present': False, 'extension_m': manip.get('extension')})
        elif view.now - local['opened_at'] > 3.0 and manip.get('ball_present'):
            # Ball stuck in the cage: close/open again (bounded).
            local['shakes'] = local.get('shakes', 0) + 1
            local['opened_at'] = view.now + 1.0
            if local['shakes'] > 3:
                self.task['acquisition'] = 'failed: ball did not leave claw'
                self._go('RECOVER_CLAW', view.now, 'ball remained in claw after 3 release attempts')
            return self._hold_over(view, self.drum['xy'], depth, 'DEPLOY_BALL', q, FINGER_CLOSED, reason='re-cycling fingers')
        return self._hold_over(view, self.drum['xy'], depth, 'DEPLOY_BALL', q, FINGER_OPEN, reason='opening claw')

    def _ball_in_drum(self, view, max_age=1.5):
        """Payload ball resting inside the selected drum. Preferred evidence is RELATIVE:
        the ball and the drum rim seen in the same down-camera frame (base frame), which
        does not depend on odometry; otherwise the mapped (odom) positions."""
        drum_rel = self._overhead_drum(view, max_age=1.0)
        centre_limit = DRUM_FOOTPRINT_RADIUS - BALL_RADIUS + .006 if self.magnetic_gripper else .26
        for ball in view.balls_base:
            if ball['label'] != 'payload_ball' or view.now - ball['stamp'] > max_age or ball.get('context') == 'in_claw' \
                    or ball.get('camera') != 'down' or drum_rel is None:
                continue
            rel = np.asarray(ball['base'][:2], float) - drum_rel['xy_base']
            paired = not self.magnetic_gripper or abs(ball['stamp'] - drum_rel['stamp']) < .12
            if paired and np.linalg.norm(rel) < centre_limit and ball['base'][2] < drum_rel['z_base'] + .15:
                c, s_ = math.cos(view.yaw), math.sin(view.yaw)
                world = view.position[:2] + np.array([c * ball['base'][0] - s_ * ball['base'][1],
                                                      s_ * ball['base'][0] + c * ball['base'][1]])
                return dict(ball, xy=world.tolist(), z=float(-(view.depth or 0.) + ball['base'][2]),
                            offset_from_rim_centre=rel.tolist(), evidence='relative')
        for ball in view.balls:
            if ball['label'] != 'payload_ball' or view.now - ball['stamp'] > max_age or ball.get('context') == 'in_claw':
                continue
            if np.linalg.norm(np.asarray(ball['xy']) - self.drum['xy']) < centre_limit and ball['z'] < self.drum['rim_z']:
                return dict(ball, evidence='mapped')
        return None

    def _s_confirm_drop(self, view):
        local = self._local()
        depth = self._work_depth()
        ball = self._ball_in_drum(view)
        if ball is not None:
            stamps = local.setdefault('seen_stamps', set())
            stamps.add(ball['stamp'])
            if len(stamps) >= 3:
                self.drum['ball_xy'] = np.asarray(ball['xy'], float)
                self.drum['ball_z'] = float(ball['z'])
                self.task['acquisition'] = 'deposited (visual: ball inside %s)' % self.drum['label']
                self._go('RETRACT_AFTER_DROP', view.now, 'deposit confirmed visually inside drum',
                         {'ball_xy': self.drum['ball_xy'].tolist(), 'offset_from_centre_m':
                          float(np.linalg.norm(self.drum['ball_xy'] - self.drum['xy']))})
        # Retract partially so the down camera sees the drum interior past the claw.
        q = 0.06 if view.now - self.entered > 2. else self._drop_extension(view)
        if view.now - self.entered > 12. and ball is None:
            self.task['acquisition'] = 'released; deposit NOT visually confirmed'
            self._go('RETRACT_AFTER_DROP', view.now, 'ball released but not observed inside drum')
        return self._hold_over(view, self.drum['xy'], depth, 'CONFIRM_DROP', q, FINGER_OPEN,
                               reason='looking for ball inside drum')

    def _s_retract_after_drop(self, view):
        manip = self._manip(view)
        depth = self._work_depth()
        if manip.get('extension', 1.) < .01 and self._fingers_closed(manip):
            confirmed = self.task['acquisition'].startswith('deposited')
            released = confirmed or self.task['acquisition'].startswith('released')
            # Rule order (Target Reacquisition): leave the target zone, come back, pick the ball
            # up. The release over the opening was measured (hall sensor), so the ball is in the
            # drum even when the down camera did not see it: still leave and look again.
            nxt = 'LEAVE_ZONE' if released else 'FLARES'
            if not released:
                self.task['reacquisition'] = 'skipped: ball not released'
            self._go(nxt, view.now, 'claw stowed after deployment' + ('' if confirmed else
                                                                      ' (deposit not seen: will look again)'))
        return self._hold_over(view, self.drum['xy'], depth, 'RETRACT_AFTER_DROP', 0., FINGER_CLOSED, reason='stowing claw')

    def _s_recover_claw(self, view):
        """Stow the claw after a failed manipulation step, holding position (no lateral
        motion while the claw is lowered), then continue with memory['claw_recovery_next']:
        ALIGN_DROP to retry an obstructed drop while the ball is still held, else FLARES.

        A stage that stays extended without retracting for CLAW_JAM_TIME is JAMMED: the
        vehicle rises straight up until the claw's lowest point clears the drum rim, backs
        off the drum along the approach direction at that depth and continues the mission
        with the claw extended (the planner already uses the measured extension for its
        vertical clearance). Mission run int24: a stage locked inside the drum, RECOVER_CLAW
        timed out, and the vehicle stayed over the drum for the rest of the run because
        every lateral motion was blocked by the lowered claw."""
        manip = self._manip(view)
        local = self._local()
        extension = manip.get('extension')
        hold = Intent('RECOVER_CLAW', goal=view.position[:2], yaw=view.yaw, depth=view.depth, motion='precision',
                      manipulator={'extension': 0., 'finger': FINGER_CLOSED}, hold_reason='stowing claw')
        if extension is None:
            return hold
        if extension < .01 and not local.get('jammed'):
            nxt = self.memory.pop('claw_recovery_next', 'FLARES')
            if nxt == 'ALIGN_DROP' and not manip.get('ball_present'):
                self.task['acquisition'] = 'failed: ball no longer in the claw after an obstructed extension'
                nxt = 'FLARES'
            self._go(nxt, view.now, 'claw stowed after a failed manipulation step' +
                     ('; retrying the drop' if nxt == 'ALIGN_DROP' else ''))
            return hold
        progress = local.get('progress')
        if progress is None or abs(extension - progress[1]) > .005:
            local['progress'] = progress = (view.now, extension)
        if not local.get('jammed') and (extension < .03 or view.now - progress[0] < CLAW_JAM_TIME):
            return hold
        if not local.get('jammed'):
            local['jammed'] = round(float(extension), 3)
            self.memory.pop('claw_recovery_next', None)
            for task in ('acquisition', 'reacquisition'):
                if self.task[task] == 'pending':
                    self.task[task] = 'failed: claw jammed at %.2f m' % extension
        # 1) Pure heave until the jammed claw's lowest point is DRUM_RIM_CLEARANCE above the rim
        #    (depth clipped at 0.25 m: the hull stays submerged).
        lowest = lowest_point_base_z(ClawState(extension=float(extension), holding_ball=bool(manip.get('ball_present')),
                                               magnetic=self.magnetic_gripper))
        if self.drum is not None and self.drum.get('rim_z') is not None:
            rim = float(self.drum['rim_z'])
            lift_depth = self._drum_depth(rim, extra=float(extension))
            centre = np.asarray(self.drum['xy'], float)
            permissions = self._drum_permission('tool_in_drum')
        else:
            rim, centre, permissions = None, np.asarray(view.position[:2], float), []
            lift_depth = float(np.clip((view.depth or .5) - extension, .25, 1.6))
        if not local.get('lifted'):
            if view.depth is None or view.depth > lift_depth + .03:
                return Intent('RECOVER_CLAW', goal=view.position[:2], yaw=view.yaw, depth=lift_depth, motion='precision',
                              manipulator={'extension': 0., 'finger': FINGER_CLOSED},
                              hold_reason='claw jammed at %.2f m: rising clear of the drum' % local['jammed'])
            clearance = None if rim is None else (-view.depth + lowest) - rim
            if clearance is not None and clearance < .02:
                # Cannot get the claw out over the rim without surfacing: never drag it sideways.
                return Intent('RECOVER_CLAW', goal=view.position[:2], yaw=view.yaw, depth=lift_depth, motion='precision',
                              manipulator={'extension': 0., 'finger': FINGER_CLOSED},
                              hold_reason='claw jammed at %.2f m: cannot rise clear of the drum rim (%.2f m short)'
                              % (local['jammed'], .02 - clearance))
            local['lifted'] = True
        # 2) Back off the drum along the approach direction (the side the vehicle came from), at
        #    the lifted depth. The claw is now above the rim, so the drum is passed to the planner
        #    as 'tool_in_drum' (hull-bottom reference, as when the claw is lowered on purpose).
        yaw = self.memory.get('approach_yaw', view.yaw)
        clear = DRUM_FOOTPRINT_RADIUS + CIRCUMSCRIBED_RADIUS + .15
        if float(np.linalg.norm(np.asarray(view.position[:2], float) - centre)) > clear:
            self._go('FLARES', view.now, 'claw jammed at %.2f m: rose clear of the drum and backed off it' % local['jammed'],
                     {'claw_extension_m': local['jammed'], 'depth_m': view.depth})
            return hold
        goal = centre - np.array([math.cos(yaw), math.sin(yaw)]) * (clear + .15)
        return Intent('RECOVER_CLAW', goal=goal, yaw=yaw, depth=lift_depth, motion='precision', direct=True,
                      manipulator={'extension': 0., 'finger': FINGER_CLOSED}, permissions=permissions,
                      hold_reason='claw jammed at %.2f m: backing off the drum' % local['jammed'])

    # ── target-zone departure ─────────────────────────────────────────
    def _mat_estimate(self, view):
        """Mat rectangle in odom from the drum row (all drums stand on the mat) + prior size."""
        drums = self._drum_candidates(view)
        prior = self.arena.get('target_zone_xy', [21.7, 0.])
        length, width = self.arena.get('target_zone_length', 8.), self.arena.get('target_zone_width', 2.)
        if len(drums) >= 2:
            pts = np.array([d.position[:2] for d in drums])
            centre = pts.mean(axis=0)
            _, _, vt = np.linalg.svd(pts - centre)
            axis = vt[0]
            # Drums stand within +-0.35 m of the mat centre line (arena layout); widen the
            # width by that spread so the estimate still CONTAINS the true mat.
            across = np.abs((pts - centre) @ np.array([-axis[1], axis[0]])).max()
            half_w = width / 2 + across + .35
            half_l = max(length / 2, np.abs((pts - centre) @ axis).max() + .5)
            # Relative uncertainty of the drum-row model w.r.t. the current pose estimate
            # (drum track covariances; the drums are re-observed while leaving the mat).
            track_sigma = max(math.sqrt(max(0., float(np.linalg.eigvalsh(d.covariance[:2, :2]).max()))) for d in drums)
            sigma = max(track_sigma, .1)
            return centre, axis, half_l, half_w, sigma, 'drum row (%d drums)' % len(drums)
        if self.drum is not None:
            return self.drum['xy'], np.array([0., 1.]), length / 2 + 1., width / 2 + .7, max(view.sigma, .3), 'remembered drum + prior'
        return np.asarray(prior, float), np.array([0., 1.]), length / 2 + 1.5, width / 2 + 1., max(view.sigma, .5), 'arena prior'

    def _s_leave_zone(self, view):
        local = self._local()
        centre, axis, half_l, half_w, sigma, source = self._mat_estimate(view)
        # Relative uncertainty vehicle <-> mat model: the drum-track sigma plus the growth
        # of the vehicle's own position uncertainty since this state began (the drums were
        # in view then; odometry drift over the uniform mat accumulates afterwards).
        local.setdefault('sigma0', view.sigma)
        if source.startswith('drum row'):
            sigma = math.sqrt(sigma ** 2 + max(0., view.sigma ** 2 - local['sigma0'] ** 2))
        margin = MAT_EXIT_MARGIN + 2 * sigma
        normal = np.array([-axis[1], axis[0]])
        # Distance from the mat centre line that puts the whole inflated hull rectangle
        # (any yaw) outside the mat: half width + the inflated rectangle's half diagonal.
        clearance_needed = half_w + math.hypot(HULL_LENGTH / 2 + margin, HULL_WIDTH / 2 + margin)
        if 'exit_dir' not in local:
            # Exit across the mat toward the gate/flare side (smaller x in the start frame),
            # where the next task is. If the mat's long axis points along the pool, exit
            # through the nearer long edge. The exit line is fixed at entry so the goal
            # does not wander as drum tracks are refined.
            if abs(normal[0]) >= .3:
                side = -1. if normal[0] > 0 else 1.
            else:
                side = float(np.sign((view.position[:2] - centre) @ normal)) or 1.
            along = float((view.position[:2] - centre) @ axis)
            local['exit_dir'] = normal * side
            local['exit_goal'], local['exit_choice'] = self._clear_exit_point(
                view, centre, axis, normal, side, clearance_needed + .25, along, half_l)
            local['extra'] = 0.
        side = float(np.sign(local['exit_dir'] @ normal)) or 1.
        goal = local['exit_goal'] + local['exit_dir'] * local['extra']
        if np.linalg.norm(goal - view.position[:2]) < .15 and local['extra'] < 2.:
            # Reached the exit point but the exit is not yet confirmed (visual mat coverage
            # or the inflated footprint): move further out, bounded.
            local['extra'] += .4
        corners = footprint_corners(view.position[:2], view.yaw, margin=margin)
        offsets = (corners - centre) @ normal
        geometric = bool(np.all(side * offsets > half_w)) or bool(np.all(np.abs((corners - centre) @ axis) > half_l))
        mat = view.mat or {}
        coverage = mat.get('coverage')
        visual_ok = coverage is not None and coverage < .03 and view.now - mat.get('stamp', -1e9) < 1.
        visual_unavailable = coverage is None or view.now - mat.get('stamp', -1e9) > 1.
        if geometric and (visual_ok or visual_unavailable):
            local['count'] = local.get('count', 0) + 1
            if local['count'] >= 5:
                self.task['zone_exit'] = {'t': view.now, 'source': source, 'margin_m': margin, 'sigma_rel_m': sigma,
                                          'visual_coverage': coverage}
                nxt = 'RETURN_TO_DRUM'
                self._go(nxt, view.now, 'entire vehicle outside target zone',
                         {'mat_model': source, 'sigma_m': sigma, 'visual_coverage': coverage,
                          'visual_check': 'used' if not visual_unavailable else 'unavailable (geometric margin only)'})
        else:
            local['count'] = 0
        return Intent('LEAVE_ZONE', goal=goal, yaw=view.yaw, depth=self.cruise_depth if self.profile != 'full_tasks'
                      else self._drum_depth(self.drum['rim_z'] if self.drum else -1.2, .15), motion='cruise',
                      camera='down', max_speed=.30, face_travel=False, manipulator={'extension': 0., 'finger': FINGER_CLOSED}
                      if self.profile == 'full_tasks' else None)

    def _clear_exit_point(self, view, centre, axis, normal, side, offset, along, half_l, step=.3):
        """Exit point beyond the mat edge that the whole hull can occupy: clear of every
        confirmed prop track (its radius + 2 sigma + hull half diagonal + 0.35 m; flares
        stand in the band next to the mat) and >= 0.5 m inside the pool prior. Prefers the
        point abreast of the vehicle on the forward side; the far side costs 6 m extra.
        Falls back to the abreast point (the planner then holds and reports) if none is clear."""
        bounds = self.arena.get('pool_bounds', [-.65, 24.05, -7.85, 7.85])
        reach = math.hypot(HULL_LENGTH / 2, HULL_WIDTH / 2)
        props = [t for t in view.targets if t.hits >= 3 and t.label != 'gate']
        default = centre + axis * along + normal * side * offset
        best = None
        for s_ in (side, -side):
            for d in np.arange(-half_l, half_l + 1e-6, step):
                q = centre + axis * d + normal * s_ * offset
                wall = min(q[0] - bounds[0], bounds[1] - q[0], q[1] - bounds[2], bounds[3] - q[1]) - reach
                if wall < .5:
                    continue
                gaps = [float(np.linalg.norm(q - t.position[:2])) - t.radius - reach - 2 * math.sqrt(
                    max(0., float(np.linalg.eigvalsh(t.covariance[:2, :2]).max()))) for t in props]
                gap = min(gaps) if gaps else float('inf')
                if gap < .35:
                    continue
                cost = abs(d - along) + (0. if s_ == side else 6.)
                if best is None or cost < best[0]:
                    best = (cost, q, d, s_, gap)
        if best is None:
            return default, {'clear': False}
        return best[1], {'clear': True, 'along_m': round(float(best[2]), 2), 'forward_side': bool(best[3] == side),
                         'prop_gap_m': None if not math.isfinite(best[4]) else round(best[4], 2)}

    # ── reacquisition ─────────────────────────────────────────────────
    def _s_return_to_drum(self, view):
        if self.drum is None:
            self._go('FLARES', view.now, 'no remembered drum to return to')
            return Intent('FLARES', motion='hold')
        track = self._refresh_drum(view, max_jump=.8)
        # rope winch: return at the work height - the down camera sees the whole rim from there
        depth = self._work_depth() if self.rope_winch else self._drum_depth(self.drum['rim_z'], .10)
        yaw = self.memory.get('approach_yaw', view.yaw)
        # Reacquire the rim from above its opening before moving toward the wall.
        target = self.drum['xy'] if self.magnetic_gripper else self.drum.get('ball_xy', self.drum['xy'])
        base_goal = base_xy_for_tool(target, yaw)
        distance = float(np.linalg.norm(base_goal - view.position[:2]))
        if self.profile == 'navigation_demo':
            if distance < .3:
                self.task['reacquisition'] = 'navigation demo: returned above drum; no pickup claimed'
                self._go('FLARES', view.now, 'navigation demo reacquisition standoff reached')
            return Intent('RETURN_TO_DRUM', goal=base_goal, yaw=yaw, depth=depth, motion='precision', camera='down')
        down_seen = track is not None and track.camera == 'down'
        if self.magnetic_gripper and distance < .25:
            down_seen = down_seen or self._overhead_drum(view) is not None
        if distance < .25 and down_seen:
            self._go('ALIGN_GRASP', view.now, 'drum re-acquired by down camera', {'distance_m': distance})
        return Intent('RETURN_TO_DRUM', goal=base_goal, yaw=yaw, depth=depth, motion='precision' if distance < 1.2 else 'cruise',
                      camera='down' if distance < 1.5 else 'front', manipulator={'extension': 0., 'finger': FINGER_CLOSED},
                      permissions=self._drum_permission('over_drum'))

    def _pickup_finger(self):
        return FINGER_CLOSED if self.memory.get('folded_pickup') else FINGER_OPEN

    def _pickup_offset(self, radial):
        """Move the pickup axis inward only as far as the palm needs to clear the wall."""
        radial = np.asarray(radial, float)
        radius = float(np.linalg.norm(radial))
        if self.memory.get('folded_pickup') and radius > FOLDED_TOOL_RADIUS:
            return radial * (FOLDED_TOOL_RADIUS / radius - 1.)
        return np.zeros(2)

    def _pickup_goal(self):
        ball = self.drum.get('ball_xy', self.drum['xy'])
        return ball + self._pickup_offset(ball - self.drum['xy'])

    def _pickup_position_base(self, view, ball):
        if ball is None:
            return None
        position = np.asarray(ball['base'], float) if ball.get('base') is not None else None
        if position is None:
            return None
        folded = bool(self.memory.get('folded_pickup'))
        if folded and view.depth is not None and ball.get('camera_base') is not None:
            # Pixel bearing is steadier than a few-pixel diameter at the drum wall.
            # Intersect it with the floor height inferred from the measured rim.
            camera = np.asarray(ball['camera_base'], float)
            ray = position - camera
            ball_z = self.drum['rim_z'] - DRUM_FLOOR_BELOW_RIM + BALL_RADIUS + view.depth
            if ray[2] < -.1:
                scale = (ball_z - camera[2]) / ray[2]
                if .8 <= scale <= 1.2:
                    position = camera + scale * ray
        if ball.get('evidence') == 'relative':
            return position[:2] + self._pickup_offset(ball['offset_from_rim_centre'])
        if folded and ball.get('camera') == 'down':
            # At grasp depth the rim may be cropped. The tracked ball still supplies the
            # local position, with the radial offset determined before lowering.
            correction = self.memory['folded_pickup_offset']
            c, s = math.cos(view.yaw), math.sin(view.yaw)
            return position[:2] + np.array([[c, s], [-s, c]]) @ correction
        return None

    def _s_align_grasp(self, view):
        local = self._local()
        manip = self._manip(view)
        if view.now - self.entered > ALIGN_GRASP_UNSEEN and 'last_seen' not in local:
            self.task['reacquisition'] = 'failed: ball not seen inside the drum'
            self._go('FLARES', view.now, 'ball not found in the drum after %.0f s' % ALIGN_GRASP_UNSEEN)
            return Intent('FLARES', motion='hold')
        if self.magnetic_gripper and manip.get('extension', 0.) > .03:
            intent = self._hold_over(view, self._pickup_goal(), view.depth, 'ALIGN_GRASP', 0.,
                                     self._pickup_finger(), reason='stowing the winch before realignment')
            intent.tool_error_body = np.zeros(2)
            return intent
        ball = self._ball_in_drum(view, max_age=1.0)
        error = rate = None
        if ball is not None:
            ball_xy = np.asarray(ball['xy'], float)
            self.drum['ball_xy'] = .5 * self.drum.get('ball_xy', ball_xy) + .5 * ball_xy
            local['last_seen'] = view.now
            radial = ball.get('offset_from_rim_centre', ball_xy - self.drum['xy'])
            wall_gap = DRUM_FOOTPRINT_RADIUS - float(np.linalg.norm(radial)) - BALL_RADIUS
            if self.magnetic_gripper and (self.memory.get('folded_pickup') or wall_gap < FOLDED_PICKUP_WALL_GAP):
                self.memory['folded_pickup'] = True
                if ball.get('evidence') == 'relative':
                    c, s = math.cos(view.yaw), math.sin(view.yaw)
                    radial = np.array([[c, -s], [s, c]]) @ radial
                self.memory['folded_pickup_offset'] = self._pickup_offset(radial)
            position = self._pickup_position_base(view, ball)
            if position is not None:
                error, rate = self._servo_error(local, position, 0., view.now)
            if not self.magnetic_gripper and wall_gap < .045:
                local['wall'] = local.get('wall', 0) + 1
                if local['wall'] > 20:
                    self.task['reacquisition'] = 'failed: ball against drum wall (claw cannot cage it)'
                    self._go('FLARES', view.now, 'ball against drum wall', {'wall_gap_m': wall_gap})
        depth = self._work_depth()
        target = self._pickup_goal()
        folded = bool(self.memory.get('folded_pickup'))
        fingers_ready = not folded or self._fingers_closed(manip)
        if error is None:
            error_norm = float(np.linalg.norm(tool_world_xy(view.position, view.yaw) - target))
            rate = float(np.linalg.norm(view.velocity)) if view.localization_ok else None
        else:
            error_norm = float(np.linalg.norm(error))
        fresh = view.now - local.get('last_seen', -1e9) < 1.0
        if fresh and fingers_ready and error_norm < (.012 if folded else .02) and rate is not None and rate < .03 and view.depth is not None and \
                abs(view.depth - depth) < .04:
            local.setdefault('since', view.now)
            if view.now - local['since'] > .8:
                self._go('GRASP', view.now, 'claw aligned over ball (visual)',
                         {'tool_error_m': error_norm, 'evidence': ball.get('evidence') if ball else None,
                          'folded_pickup': folded})
        else:
            local.pop('since', None)
        intent = self._hold_over(view, target, depth, 'ALIGN_GRASP', 0., self._pickup_finger(),
                                 reason='' if fresh else 'waiting for down-camera ball observation')
        intent.tool_error_body = error
        return intent

    def _grasp_extension(self, view):
        base_z = -view.depth if view.depth is not None else -self._grasp_depth()
        floor = self.drum['rim_z'] - DRUM_FLOOR_BELOW_RIM
        if view.altitude is not None and self.arena.get('altitude_measures_drum_floor', True):
            # Only a bottom sonar measures the drum's inner floor; a floor PRIOR (depth + pool
            # survey, low-cost suite) gives the pool floor under the drum's base.
            measured_floor = base_z + DOWN_CAMERA_Z - view.altitude    # altitude from the down camera
            if abs(measured_floor - floor) < .08:
                floor = measured_floor     # measured inner floor (bottom sonar inside the drum)
        palm_z_at_zero = base_z + CLAW_AXIS[2] + PALM_IN_STAGE_Z
        height = GRASP_PALM_ABOVE_FLOOR
        if self.magnetic_gripper:
            height = 2 * BALL_RADIUS + MAGNET_PICKUP_GAP + PALM_IN_STAGE_Z - MAGNET_FACE_IN_STAGE_Z
        return float(palm_z_at_zero - (floor + height))

    def _grasp_depth(self):
        """Vehicle depth for the grasp. Rigid stage: hull bottom GRASP_HULL_ABOVE_RIM above the
        rim, so the stage reaches the drum floor well inside its travel. Rope winch: the
        rim-viewing height (the ball and the rim stay in the down-camera view while the magnet
        goes down), lower only if the magnet would otherwise need more than the rope travel."""
        if self.rope_winch:
            depth = self._work_depth()
            floor = self.drum['rim_z'] - DRUM_FLOOR_BELOW_RIM
            # payout needed at base height z: z + CLAW_Z + FACE - (floor + 2 R + gap)
            needed = -depth + CLAW_AXIS[2] + MAGNET_FACE_IN_STAGE_Z - (floor + 2 * BALL_RADIUS + MAGNET_PICKUP_GAP)
            excess = needed - (CLAW_TRAVEL - .06)
            return float(np.clip(depth + max(0., excess), .25, 1.6))
        base_z = self.drum['rim_z'] + GRASP_HULL_ABOVE_RIM - HULL_BOTTOM_Z
        return float(np.clip(-base_z, .25, 1.6))

    def _s_grasp(self, view):
        local = self._local()
        manip = self._manip(view)
        target = self._pickup_goal()
        finger = self._pickup_finger()
        folded = bool(self.memory.get('folded_pickup'))
        phase = local.setdefault('phase', 'descend')
        depth = self._grasp_depth()
        if self.magnetic_gripper and 'zone_exit' not in self.task:
            self.magnet_enabled = False
            self._go('RECOVER_CLAW', view.now, 'pickup blocked until the full vehicle has left the target zone')
            return self._hold_over(view, target, depth, self.state, 0., finger, target='ball')
        if phase == 'descend':
            # Keep the winch stowed while descending and servo on the relative ball fix.
            ball = self._ball_in_drum(view, max_age=.6)
            position = self._pickup_position_base(view, ball)
            if view.depth is not None and abs(view.depth - depth) < .03 and (not folded or self._fingers_closed(manip)):
                local['phase'] = 'lower'
            intent = self._hold_over(view, target, depth, 'GRASP', 0., finger, reason='descending to grasp depth',
                                     target='ball')
            if position is not None:
                intent.tool_error_body = position - tcp_base(0.)[:2]
            return intent
        if phase == 'lower' or 'q' not in local:
            # The palm target is a HEIGHT above the drum floor: the extension follows the vehicle's
            # current depth while lowering (mission run int21: q fixed at the start of the lowering,
            # the vehicle then sank 2 cm and the closing finger tips met the drum floor - "fingers
            # blocked" three times). Frozen once the fingers close. After a blocked closure the palm
            # is raised by GRASP_RAISE_STEP (finger tips still below the ball equator).
            raised = GRASP_RAISE_STEP * min(self.memory.get('grasp_raise', 0), GRASP_RAISE_MAX)
            local['q'] = float(np.clip(self._grasp_extension(view) - raised, 0., CLAW_TRAVEL - .01))
        q = local['q']
        if manip.get('stalled') and phase == 'lower':
            if not self._retry('GRASP', view.now, 'ALIGN_GRASP', 'claw obstructed while lowering'):
                self.task['reacquisition'] = 'failed: obstruction'
                self._go('RECOVER_CLAW', view.now, 'grasp obstructed repeatedly')
            return self._hold_over(view, target, depth, self.state, 0., finger, reason='retracting after stall', target='ball')
        if phase == 'lower':
            tolerance = .005 if folded else (.009 if self.magnetic_gripper else .012)
            at_tool_depth = abs(manip.get('extension', 0.) - q) < tolerance
            fingers_ready = self._fingers_closed(manip) if folded else self._fingers_open(manip)
            if at_tool_depth and (not self.magnetic_gripper or fingers_ready):
                local['phase'], local['closed_at'] = 'close', view.now
            return self._hold_over(view, target, depth, 'GRASP', q, finger, reason='lowering pickup head to %.2f m' % q,
                                   target='ball')
        closing = view.now - local['closed_at']
        if self.magnetic_gripper:
            self.magnet_enabled = True
            if manip.get('ball_present') and closing >= .15:
                self._go('VERIFY_POSSESSION', view.now, 'magnetic pickup confirmed by holder switch',
                         {'ball_present': True, 'cable_payout_m': manip.get('extension')})
            elif closing >= MAGNET_PICKUP_TIMEOUT:
                self.magnet_enabled = False
                if not self._retry('GRASP', view.now, 'ALIGN_GRASP', 'magnet did not capture the ball'):
                    self.task['reacquisition'] = 'failed: magnetic pickup retries exhausted'
                    self._go('RECOVER_CLAW', view.now, 'magnetic pickup failed repeatedly')
                return self._hold_over(view, target, depth, self.state, 0., finger, target='ball')
            return self._hold_over(view, target, depth, self.state, q, finger,
                                   reason='waiting for magnetic pickup', target='ball')
        # Judge the cage only when the claw has finished moving (servo travel takes ~1.5 s; in
        # int21 the fingers reported closed 0.05 s after a fixed 1.6 s window), at most GRASP_CLOSE_MAX.
        if closing < 1.6 or (manip.get('state') == 'MOVING' and not manip.get('fingers_closed') and
                             closing < GRASP_CLOSE_MAX):
            return self._hold_over(view, target, depth, 'GRASP', q, FINGER_CLOSED, reason='closing fingers', target='ball')
        if manip.get('fingers_closed') and manip.get('ball_present'):
            self._go('VERIFY_POSSESSION', view.now, 'cage closed with ball present',
                     {'finger_positions': manip.get('finger_positions'), 'ball_present': True,
                      'closing_s': round(closing, 2), 'palm_raise_m': GRASP_RAISE_STEP * self.memory.get('grasp_raise', 0)})
            return self._hold_over(view, target, depth, 'VERIFY_POSSESSION', q, FINGER_CLOSED, target='ball')
        reason = 'fingers blocked (partial cage)' if manip.get('ball_present') else 'no ball in cage'
        if manip.get('ball_present'):
            self.memory['grasp_raise'] = self.memory.get('grasp_raise', 0) + 1
        if not self._retry('GRASP', view.now, 'ALIGN_GRASP', reason):
            self.task['reacquisition'] = 'failed: ' + reason
            self._go('RECOVER_CLAW', view.now, 'grasp retries exhausted: ' + reason)
        return self._hold_over(view, target, depth, self.state, q, FINGER_OPEN, reason=reason, target='ball')

    def _s_verify_possession(self, view):
        local = self._local()
        manip = self._manip(view)
        depth = self._grasp_depth() if self.rope_winch else self._drum_depth(self.drum['rim_z'])
        target = self._pickup_goal()
        q_check = .10                                  # tool point visible to the down camera here
        finger = self._pickup_finger() if self.magnetic_gripper else FINGER_CLOSED
        if self.magnetic_gripper and local.get('evidence') and manip.get('ball_present'):
            # The carried ball hangs below the stowed head. Clear the rim before
            # any horizontal move to the next task.
            extension = manip.get('extension', 1.)
            bottom = lowest_point_base_z(ClawState(extension=extension, holding_ball=True, magnetic=True))
            if extension < .015 and view.depth is not None and +                    bottom - view.depth >= self.drum['rim_z'] + MAGNET_RIM_TRANSIT_CLEARANCE:
                self._complete_pickup(view, local['evidence'])
            intent = self._hold_over(view, target, depth, self.state, 0., finger,
                                     reason='lifting the recovered ball clear of the drum rim', target='ball')
            intent.tool_error_body = np.zeros(2)
            return intent
        if manip.get('extension', 1.) > q_check + .015:
            return self._hold_over(view, target, depth, 'VERIFY_POSSESSION', q_check, finger, reason='lifting ball', target='ball')
        if not manip.get('ball_present'):
            self.magnet_enabled = False
            if not self._retry('GRASP', view.now, 'ALIGN_GRASP', 'ball lost while lifting'):
                self.task['reacquisition'] = 'failed: ball slipped'
                self._go('RECOVER_CLAW', view.now, 'ball lost repeatedly')
            return self._hold_over(view, target, depth, self.state, 0., finger if self.magnetic_gripper else FINGER_OPEN,
                                   target='ball')
        local['presence'] = local.get('presence', 0) + 1
        if manip.get('visual_possession'):
            local['visual'] = local.get('visual', 0) + 1
        if local['presence'] > 15 and (local.get('visual', 0) >= 3 or view.now - self.entered > 8.):
            evidence = 'presence switch + down-camera view' if local.get('visual', 0) >= 3 else 'presence switch (visual check inconclusive)'
            if self.magnetic_gripper:
                local['evidence'] = evidence
            else:
                self._complete_pickup(view, evidence)
        return self._hold_over(view, target, depth, 'VERIFY_POSSESSION', q_check, finger, reason='verifying possession', target='ball')

    def _complete_pickup(self, view, evidence):
        self.task['reacquisition'] = 'holding (%s)' % evidence
        self.memory['carrying'] = True
        self._go('FLARES', view.now, 'possession verified', {'evidence': evidence})

    def _carrying_check(self, view):
        """Retention monitor after reacquisition: a lost ball triggers bounded recovery."""
        if self.profile != 'full_tasks' or not self.task['reacquisition'].startswith('holding'):
            return None
        manip = self._manip(view)
        local = self.memory.setdefault('retention', {})
        if manip and not manip.get('ball_present', True):
            local['missing'] = local.get('missing', 0) + 1
            if local['missing'] > 10 and self.state not in ('RECOVER_LOST_BALL', 'SURFACE', 'ASCEND_SQUARE'):
                self.task['reacquisition'] = 'lost during transport'
                self.magnet_enabled = False
                self.memory['lost_at'] = view.position[:2].copy()
                self._go('RECOVER_LOST_BALL', view.now, 'presence switch lost the ball during transport')
                return Intent('RECOVER_LOST_BALL', motion='hold', hold_reason='ball lost')
        else:
            local['missing'] = 0
        return None

    def _s_recover_lost_ball(self, view):
        # Bounded: look below for the ball; re-grasp only if it rests on a surface in view.
        for ball in view.balls:
            if ball['label'] == 'payload_ball' and ball.get('context') != 'in_claw' and view.now - ball['stamp'] < 1.0:
                self.drum = dict(self.drum or {}, xy=np.asarray(ball['xy'], float), ball_xy=np.asarray(ball['xy'], float),
                                 rim_z=float(ball['z'] + .27), track_id=-1)
                self._go('ALIGN_GRASP', view.now, 'lost ball observed below; attempting bounded re-grasp')
                return Intent('ALIGN_GRASP', motion='hold')
        return Intent('RECOVER_LOST_BALL', goal=self.memory.get('lost_at', view.position[:2]), yaw=view.yaw,
                      depth=self.cruise_depth, motion='precision', camera='down', manipulator={'extension': 0., 'finger': FINGER_OPEN})

    # ── flares ────────────────────────────────────────────────────────
    def _s_flares(self, view):
        if self.flare_plan is None and not view.flare_order and self.profile == 'full_tasks' and \
                not self.memory.get('listened') and self.arena.get('listen_for_order', True):
            self._go('LISTEN_ORDER', view.now, 'flare order not yet received: listening for the green light')
            return Intent('LISTEN_ORDER', motion='hold')
        if self.flare_plan is None:
            if view.flare_order:
                self.flare_plan = list(view.flare_order)
                self.task['order_received'] = '-'.join(l[0].upper() for l in self.flare_plan)
                note = 'communicated order'
            else:
                remaining = ['red_flare', 'yellow_flare', 'blue_flare']
                seen = {t.label: t for t in view.targets if t.label in remaining}
                remaining.sort(key=lambda l: np.linalg.norm(seen[l].position[:2] - view.position[:2]) if l in seen else 99.)
                self.flare_plan = remaining
                self.task['order_received'] = None
                note = 'no order received: nearest-first (ordered bonus impossible)'
            self.flare_index = 0
            self.events.append({'t': view.now, 'event': 'flare plan ' + ' > '.join(self.flare_plan) + ' (' + note + ')'})
        if self.profile == 'navigation_demo':
            pass
        if self.flare_index >= len(self.flare_plan):
            if self.arena.get('task_order', 'drums_first') == 'flares_first' and self.task['acquisition'] == 'pending' \
                    and self.profile == 'full_tasks':
                self._go('SELECT_DRUM', view.now, 'flare sequence finished: target acquisition next')
                return Intent('SELECT_DRUM', motion='hold')
            self._go('GOTO_SQUARE', view.now, 'flare sequence finished')
            return Intent('GOTO_SQUARE', motion='hold')
        self._go('FLARE_SEARCH', view.now, 'next flare: ' + self.flare_plan[self.flare_index])
        return Intent('FLARE_SEARCH', motion='hold')

    def _flare_done(self, result, view):
        label = self.flare_plan[self.flare_index] if self.flare_plan and self.flare_index < len(self.flare_plan) else '?'
        self.task['flares'].append({'flare': label, 'result': result, 't': round(view.now, 2)})
        if self.memory.get('flare_xy') is not None and not result.startswith('skipped'):
            # A flare already dealt with: its (now uncoloured) track is no search candidate.
            self.memory.setdefault('flare_done_xy', []).append(np.asarray(self.memory['flare_xy'], float).copy())
        self.flare_index += 1
        self.retries.pop('FLARE_BUMP', None)
        for key in ('golf_seen_stamps', 'flare_result', 'flare_track_id', 'flare_reach', 'flare_stalled', 'flare_bearing_fix'):
            self.memory.pop(key, None)
        self._go('FLARES', view.now, '%s: %s' % (label, result))

    def _beyond_gate(self, xy, margin=.5):
        """Task flares stand between the gate and the target zone (arena diagram); the
        orange flare stands BEFORE the gate and touching it aborts the attempt. Water shifts
        colours (an orange rod can read red), so a flare track short of the gate plane is
        never a task-flare target. Configurable (`task_flares_beyond_gate`) because the
        rule text alone says "anywhere within the main arena"."""
        if not self.arena.get('task_flares_beyond_gate', True):
            return True
        xy = np.asarray(xy, float)
        if self.gate is not None:
            centre, normal = np.asarray(self.gate['centre'], float), np.asarray(self.gate['normal'], float)
            along = float((xy - centre) @ normal)
            if along > margin:
                return True
            # Level with the gate line but well to the side of the gate: not a gate post, and
            # the orange-flare zone ends ~4 m before the gate line (Figure 5), so a rod there
            # is a task flare (they may stand "anywhere within the main arena").
            lateral = abs(float((xy - centre) @ np.array([-normal[1], normal[0]])))
            return along > -.5 and lateral > .75 + 1.5
        return float(xy[0]) > self.arena.get('gate_line_x', 11.7) + margin

    def _current_flare(self, view):
        label = self.flare_plan[self.flare_index]
        excluded = self.memory.get('flare_excluded', {}).get(label, [])
        tracks = [t for t in self._tracks(view, label, min_hits=2)
                  if not any(np.linalg.norm(t.position[:2] - x) < .6 for x in excluded) and self._beyond_gate(t.position[:2])]
        # A 4.27 cm golf ball spans only a few pixels beyond ~1.5 m: its size-based range is
        # then far too uncertain to place the flare (it identifies the flare, it does not
        # locate it). Golf-ball positions are used for geometry only at close range.
        golf = [b for b in view.balls if b['label'] == 'golf_ball' and b.get('colour') == label.split('_')[0]
                and view.now - b['stamp'] < 2. and np.linalg.norm(np.asarray(b['xy']) - view.position[:2]) < 1.5]
        if not tracks and self.memory.get('flare_track_id') is not None:
            # The flare is an UNCOLOURED rod track identified by its golf ball: follow that track.
            tracks = [t for t in self._tracks(view, 'flare', min_hits=2) if t.track_id == self.memory['flare_track_id']]
        return label, (min(tracks, key=lambda t: np.linalg.norm(t.position[:2] - view.position[:2])) if tracks else None), golf

    def _flare_track_for_balls(self, view, label, balls):
        """The mapped rod (generic 'flare' or this colour) on which these golf-ball sightings
        sit, or None. Up close the 1.6 cm rod is ranged from its floor contact / known height
        to a few cm, the few-pixel ball only to tens of %; the ball's BEARING is precise. A
        track matches a sighting when the horizontal camera ray passes within max(0.2 m,
        10 % of the range) of its axis and the sighting's range is 0.5-2x the track's; at
        least 60 % of the sightings must match. Smallest mean miss wins."""
        rays = []
        for b in balls:
            if b.get('camera_xyz') is None or b.get('xy') is None:
                continue
            camera = np.asarray(b['camera_xyz'], float)[:2]
            ray = np.asarray(b['xy'], float) - camera
            measured = float(np.linalg.norm(ray))
            if measured > 1e-6:
                rays.append((camera, ray / measured, measured))
        if not rays:
            return None
        excluded = self.memory.get('flare_excluded', {}).get(label, [])
        done = self.memory.get('flare_done_xy', [])
        best, best_score = None, None
        for t in view.targets:
            if t.label not in ('flare', label) or t.hits < 3 or not self._beyond_gate(t.position[:2]):
                continue
            axis = np.asarray(t.position[:2], float)
            if any(np.linalg.norm(axis - x) < .6 for x in list(excluded) + list(done)):
                continue
            misses = []
            for camera, ray, measured in rays:
                expected = axis - camera
                along = float(ray @ expected)
                miss = abs(float(ray[0] * expected[1] - ray[1] * expected[0]))
                if along > .3 and miss < max(.2, .1 * along) and .5 * along <= measured <= 2. * along:
                    misses.append(miss)
            if len(misses) < max(1, .6 * len(rays)):
                continue
            score = (-len(misses), float(np.mean(misses)))
            if best is None or score < best_score:
                best, best_score = t, score
        return best

    def _locate_flare_from_golf(self, view, label, balls):
        """Flare position from golf-ball sightings: the mapped rod they sit on when there is
        one, else the MEDIAN of the sightings (never one sighting: its range error is large
        and a range-gated selection is biased short). Returns (xy, ball_z, track_id, how)."""
        track = self._flare_track_for_balls(view, label, balls)
        ball_z = float(np.median([float(b['z']) for b in balls]))
        if track is not None:
            return np.asarray(track.position[:2], float), ball_z, track.track_id, \
                'golf ball on mapped rod track %d' % track.track_id
        xy = np.median(np.array([np.asarray(b['xy'], float) for b in balls]), axis=0)
        return xy, ball_z, None, 'golf ball, median of %d sightings' % len(balls)

    def _s_flare_search(self, view):
        self.memory.pop('golf_seen_stamps', None)      # sightings belong to one approach target
        if self.flare_plan is None or self.flare_index >= len(self.flare_plan):
            self._go('FLARES', view.now, 'no flare pending')
            return Intent('FLARES', motion='hold')
        self.memory.pop('flare_track_id', None)
        label, track, golf = self._current_flare(view)
        if track is not None:
            self.memory['flare_xy'] = np.asarray(track.position[:2], float)
            self.memory['flare_ball_z'] = float(np.median([float(b['z']) for b in golf])) if golf else \
                float(track.position[2] + track.height / 2 + .02)
            self._go('FLARE_APPROACH', view.now, '%s located (track)' % label)
            return Intent('FLARE_APPROACH', motion='hold')
        if golf:
            colour = label.split('_')[0]
            sightings = [b for b in view.balls if b['label'] == 'golf_ball' and b.get('colour') == colour and
                         view.now - b['stamp'] < 2.]
            xy, ball_z, track_id, how = self._locate_flare_from_golf(view, label, sightings)
            self.memory['flare_xy'], self.memory['flare_ball_z'] = xy, ball_z
            if track_id is not None:
                self.memory['flare_track_id'] = track_id
            self._go('FLARE_APPROACH', view.now, '%s located (%s)' % (label, how))
            return Intent('FLARE_APPROACH', motion='hold')
        intent = self._verify_flare_candidate(view, label)
        if intent is not None:
            return intent
        goal, yaw = self._coverage_search(view)
        return Intent('FLARE_SEARCH', goal=goal, yaw=yaw, depth=self.cruise_depth, camera='front',
                      manipulator=self._claw_hold(view))

    def _verify_flare_candidate(self, view, label, standoff=1.3, dwell=10.):
        """Thin task flares are often mapped without a colour (generic 'flare': at a few
        metres the 1.6 cm rod spans about a pixel). Visit the nearest unexplained generic
        flare, face it from 1.3 m and wait for colour evidence: a track of the wanted colour
        or a golf ball sitting on a rod of that colour (task perception). A candidate shown
        to be another colour, or still undecided after the dwell, is not revisited."""
        local = self._local()
        checked = self.memory.setdefault('flare_checked', {}).setdefault(label, [])
        identified = self.memory.setdefault('flare_identified', {})
        colour = label.split('_')[0]
        if colour in identified:
            # Identified earlier (golf ball on a rod of this colour) while checking another flare.
            self.memory['flare_xy'], self.memory['flare_ball_z'] = identified.pop(colour)
            rods = [t for t in view.targets if t.label in ('flare', label) and
                    np.linalg.norm(t.position[:2] - self.memory['flare_xy']) < .5]
            if rods:
                rod = min(rods, key=lambda t: np.linalg.norm(t.position[:2] - self.memory['flare_xy']))
                self.memory['flare_xy'], self.memory['flare_track_id'] = np.asarray(rod.position[:2], float), rod.track_id
            self._go('FLARE_APPROACH', view.now, '%s located (identified earlier by its golf ball)' % label)
            return Intent('FLARE_APPROACH', motion='hold')
        excluded = self.memory.get('flare_excluded', {})
        coloured = [t for t in view.targets if t.label.endswith('_flare') and t.label != 'orange_flare' and t.hits >= 3
                    and not any(np.linalg.norm(t.position[:2] - x) < .6 for x in excluded.get(t.label, []))]
        if 'candidate' not in local:
            # Uncoloured flare tracks first, then tracks labelled with ANOTHER colour (a thin
            # rod's colour can be misread from a few pixels); nearest first within each group.
            # Not candidates: poorly localized tracks (sigma > 0.5 m: a far-range ghost cannot
            # be visited), tracks near a flare already dealt with, uncoloured tracks next to a
            # coloured track (the same rod), positions checked before (within 2 sigma), and
            # tracks more than 6 m away (the coverage tour comes closer first).
            done = self.memory.get('flare_done_xy', [])
            # Tracks of ANOTHER colour (possibly a misread rod) only after one full coverage tour.
            tour_done = ('viewpoints' in local and local.get('vp', 0) >= len(local['viewpoints'])) or \
                ('pass' in local and local.get('pass_i', 0) >= len(local['pass']))      # or the band pass
            candidates = []
            for t in view.targets:
                sigma = math.sqrt(max(0., float(np.linalg.eigvalsh(t.covariance[:2, :2]).max())))
                if t.hits < 3 or sigma > .5 or np.linalg.norm(t.position[:2] - view.position[:2]) > 6. or \
                        not self._beyond_gate(t.position[:2]) or \
                        any(np.linalg.norm(t.position[:2] - c) < max(.6, 2 * sigma) for c in checked) or \
                        any(np.linalg.norm(t.position[:2] - d) < .6 for d in done):
                    continue
                if t.label == 'flare':
                    if any(np.linalg.norm(t.position[:2] - o.position[:2]) < .6 for o in coloured):
                        continue
                    candidates.append((0, t))
                elif tour_done and t.label != label and any(t is c for c in coloured):    # identity comparison
                    candidates.append((2, t))
            if not candidates:
                return None
            _, best = min(candidates, key=lambda c: (c[0], np.linalg.norm(c[1].position[:2] - view.position[:2])))
            local['candidate'], local['candidate_since'] = np.asarray(best.position[:2], float), None
            local['candidate_id'] = best.track_id
        xy = local['candidate']
        balls = [b for b in view.balls if b['label'] == 'golf_ball' and view.now - b['stamp'] < 1.5 and
                 np.linalg.norm(np.asarray(b['xy']) - xy) < .5]
        if any(b.get('colour') == colour for b in balls):
            ball = next(b for b in balls if b.get('colour') == colour)
            # The candidate rod track's CURRENT position (it is refined while approaching).
            current = [t for t in view.targets if t.track_id == local.get('candidate_id') and t.label in ('flare', label)]
            self.memory['flare_xy'] = np.asarray(current[0].position[:2], float) if current else xy.copy()
            self.memory['flare_ball_z'] = float(np.median([float(b['z']) for b in balls if b.get('colour') == colour]))
            if current:
                self.memory['flare_track_id'] = current[0].track_id
            local.pop('candidate')
            self._go('FLARE_APPROACH', view.now, '%s identified at an uncoloured flare track (golf ball on a %s rod)'
                     % (label, colour))
            return Intent('FLARE_APPROACH', motion='hold')
        for b in balls:
            if b.get('colour') in ('red', 'yellow', 'blue') and b.get('colour') != colour:
                identified[b['colour']] = (xy.copy(), float(b['z']))
        other = any(b.get('colour') in ('red', 'yellow', 'blue') and b.get('colour') != colour for b in balls)
        toward = xy - view.position[:2]
        distance = float(np.linalg.norm(toward))
        viewpoint = xy - _unit(toward) * standoff if distance > 1e-3 else view.position[:2]
        if distance < standoff + .35:
            local['candidate_since'] = local.get('candidate_since') or view.now
        if other or (local.get('candidate_since') is not None and view.now - local['candidate_since'] > dwell):
            checked.append(xy.copy())
            local.pop('candidate')
            self.events.append({'t': view.now, 'event': 'uncoloured flare at (%.1f, %.1f) is not %s (%s)' %
                                (xy[0], xy[1], label, 'other colour' if other else 'no colour evidence')})
            return None
        return Intent('FLARE_SEARCH', goal=viewpoint, yaw=math.atan2(toward[1], toward[0]), depth=self.cruise_depth,
                      motion='precision' if distance < standoff + .8 else 'cruise', camera='front',
                      manipulator=self._claw_hold(view), hold_reason='')

    def _coverage_search(self, view, dwell=10., spin_rate=.33):
        """Viewpoint coverage of the flare band (arena prior, start frame): a greedy tour
        over a 2 x 4 grid spanning the full pool width; at each viewpoint the vehicle
        turns in place (front + back cameras cover the horizon in ~half a turn). The
        rulebook places the task flares anywhere in the main arena, so the lateral
        extent is the pool width, not the straight route."""
        local = self._local()
        band = self.arena.get('flare_band_x', [13.5, 19.3])
        lateral = self.arena.get('flare_band_y', [-6.2, 6.2])
        if band[1] - band[0] <= 6.:
            # v4.0.4: first ONE continuous pass along the band centre line, nose first: the front
            # camera looks along the band and maps every rod 1-6 m ahead across its width - the
            # whole band in about a minute (the viewpoint tour below takes ~2.5 min). To the
            # nearer end first, then to the far end; the viewpoint tour only if that missed it.
            if 'pass' not in local:
                xc = (band[0] + band[1]) / 2
                ends = [np.array([xc, lateral[0] + .8]), np.array([xc, lateral[1] - .8])]
                ends.sort(key=lambda q: float(np.linalg.norm(q - view.position[:2])))
                local['pass'], local['pass_i'] = ends, 0
            if local['pass_i'] < len(local['pass']):
                goal = local['pass'][local['pass_i']]
                toward = goal - view.position[:2]
                if float(np.linalg.norm(toward)) < .6:
                    local['pass_i'] += 1
                return goal, math.atan2(toward[1], toward[0])
        if 'viewpoints' not in local:
            lateral = self.arena.get('flare_band_y', [-6.2, 6.2])
            # One row along the band centre when the band is <= 6 m deep (the front camera
            # sees a flare's golf ball to ~5-6 m while turning), two rows otherwise; viewpoints
            # every <= 4.2 m across the arena width.
            xs = ((band[0] + band[1]) / 2,) if band[1] - band[0] <= 6. else (band[0] + .8, band[1] - .8)
            n = max(2, int(math.ceil((lateral[1] - lateral[0] - 2.) / 4.2)) + 1)
            ys = np.linspace(lateral[0] + 1., lateral[1] - 1., n)
            points = [np.array([x, y]) for x in xs for y in ys]
            tour, current = [], view.position[:2].copy()
            while points:
                k = int(np.argmin([np.linalg.norm(q - current) for q in points]))
                tour.append(points.pop(k))
                current = tour[-1]
            local['viewpoints'], local['vp'], local['arrived'] = tour, 0, None
        tour = local['viewpoints']
        vp = tour[local['vp'] % len(tour)]
        if np.linalg.norm(vp - view.position[:2]) < .45:
            if local['arrived'] is None:
                local['arrived'] = (view.now, view.yaw)
            since, yaw0 = local['arrived']
            if view.now - since > dwell:
                local['vp'] += 1
                local['arrived'] = None
            return vp, wrap_angle(yaw0 + spin_rate * (view.now - since))
        local['arrived'] = None
        toward = vp - view.position[:2]
        return vp, math.atan2(toward[1], toward[0])

    def _flare_geometry(self, view):
        xy = self.memory['flare_xy']
        approach_dir = _unit(xy - view.position[:2]) if 'flare_dir' not in self.memory else self.memory['flare_dir']
        self.memory.setdefault('flare_dir', approach_dir)
        yaw = math.atan2(approach_dir[1], approach_dir[0])
        # Hull centre a few cm above the golf ball so the front face strikes the ball.
        depth = float(np.clip(-(self.memory['flare_ball_z'] + .04), .3, 1.3))
        return xy, approach_dir, yaw, depth

    def _s_flare_approach(self, view):
        label, track, golf = self._current_flare(view)
        local = self._local()
        colour = label.split('_')[0]
        # Colour veto: golf balls on a rod of ANOTHER colour at the target mean the track's colour
        # was wrong (thin rods are a few pixels wide); never bump the wrong flare. The rod colour
        # under a few-pixel ball is itself noisy, so the veto counts DISTINCT sightings per colour
        # at the target (mission run int21: ONE 'blue' sighting of the red flare's ball, held for
        # three planner ticks, vetoed the correct red flare and the red flare was never knocked).
        votes = local.setdefault('rod_colours', {})
        for b in self._golf_balls_at_flare(view):
            if b.get('colour') in ('red', 'yellow', 'blue'):
                votes.setdefault(b['colour'], {})[round(b['stamp'], 3)] = float(b['z'])
        others = [c for c in votes if c != colour]
        wrong = max(others, key=lambda c: len(votes[c])) if others else None
        if wrong is not None and len(votes[wrong]) >= FLARE_VETO_SIGHTINGS and \
                len(votes[wrong]) > 2 * len(votes.get(colour, {})):
            excluded = self.memory.setdefault('flare_excluded', {}).setdefault(label, [])
            excluded.append(np.asarray(self.memory['flare_xy'], float).copy())
            self.memory.setdefault('flare_identified', {})[wrong] = (
                np.asarray(self.memory['flare_xy'], float).copy(), float(np.median(list(votes[wrong].values()))))
            self._go('FLARE_SEARCH', view.now, 'target is a %s flare (golf-ball rod colour, %d vs %d sightings), not %s'
                     % (wrong, len(votes[wrong]), len(votes.get(colour, {})), label))
            return Intent('FLARE_SEARCH', motion='hold')
        if track is not None and view.now - self.memory.get('flare_bearing_fix', -1e9) > 2.:
            self.memory['flare_xy'] = .7 * self.memory['flare_xy'] + .3 * track.position[:2]
        if golf:
            self.memory['flare_ball_z'] = .7 * self.memory['flare_ball_z'] + .3 * float(golf[0]['z'])
        on_top = self._golf_ball_on_top(view, label)
        if on_top is None:
            # A ball OF THIS COLOUR next to the expected top (bearing within 0.25 m, top height):
            # its bearing is precise to a few mm while a rod track can be off sideways by tens of
            # cm (mission run int20, blue flare: 0.24 m, the ball was seen in every frame at the
            # standoff and the flare was skipped). Put the flare on the ball's ray, keep the range.
            near = self._golf_ball_on_bearing(view, label, colour_only=True)
            if near is not None:
                camera = np.asarray(near['camera_xyz'], float)[:2]
                ray = np.asarray(near['xy'], float) - camera
                ray /= max(float(np.linalg.norm(ray)), 1e-9)
                along = float(ray @ (np.asarray(self.memory['flare_xy'], float) - camera))
                self.memory['flare_xy'] = camera + ray * along
                self.memory['flare_bearing_fix'] = view.now
                on_top = self._golf_ball_on_top(view, label)
        xy, direction, yaw, depth = self._flare_geometry(view)
        if on_top is not None and self._golf_viewable(view):
            self.memory.setdefault('golf_seen_stamps', set()).add(round(on_top['stamp'], 3))
        standoff = xy - direction * (HULL_LENGTH / 2 + .65)
        distance = float(np.linalg.norm(standoff - view.position[:2]))
        aligned = distance < .15 and abs(wrap_angle(yaw - view.yaw)) < .12 and view.depth is not None and abs(view.depth - depth) < .05
        if aligned:
            if self.profile == 'navigation_demo':
                self._flare_done('navigation demo: standoff reached; no contact claimed', view)
                return Intent('FLARES', motion='hold')
            # Never touch a flare whose golf ball has not been seen on its top: the target may
            # be the orange flare (abort on contact) or a flare already dropped.
            seen = len(self.memory.get('golf_seen_stamps', ()))
            if seen < GOLF_BEFORE_BUMP_FRAMES:
                local.setdefault('standoff_since', view.now)
                if view.now - local['standoff_since'] > GOLF_BEFORE_BUMP_WAIT:
                    self._flare_done('skipped: no golf ball seen on top at the standoff (no contact)', view)
                    return Intent('FLARES', motion='hold')
                return Intent('FLARE_APPROACH', goal=standoff, yaw=yaw, depth=depth, motion='precision', camera='front',
                              manipulator=self._claw_hold(view), hold_reason='looking for the golf ball before contact')
            self.memory['bump_start'] = view.position[:2].copy()
            self.memory['flare_reach'], self.memory['flare_stalled'] = float('inf'), False
            self._go('FLARE_BUMP', view.now, 'aligned at %s standoff' % label,
                     {'golf_ball_frames_before_bump': len(self.memory.get('golf_seen_stamps', ()))})
        return Intent('FLARE_APPROACH', goal=standoff, yaw=yaw, depth=depth, motion='precision' if distance < 1.0 else 'cruise',
                      camera='front', manipulator=self._claw_hold(view))

    def _golf_ball_on_top(self, view, label):
        """The freshest golf-ball observation at the flare top (colour matching or
        unknown), or None. A 4.3 cm ball spans a few pixels, so its size-based range is
        poor (tens of % at 1-2 m) while its bearing is precise: the observation matches
        if the camera ray passes within max(0.12 m, 8 % of the range) of the expected
        top and the size-based range is within 0.5-2x of the expected range."""
        colour = label.split('_')[0]
        top = np.r_[np.asarray(self.memory['flare_xy'], float), float(self.memory['flare_ball_z'])]
        best = None
        for ball in view.balls:
            if ball['label'] != 'golf_ball' or view.now - ball['stamp'] >= .6 or ball.get('colour') not in (colour, 'unknown'):
                continue
            point = np.r_[np.asarray(ball['xy'], float), float(ball['z'])]
            if ball.get('camera_xyz') is not None:
                camera = np.asarray(ball['camera_xyz'], float)
                ray = point - camera
                measured = float(np.linalg.norm(ray))
                if measured < 1e-6:
                    continue
                ray /= measured
                expected = top - camera
                along = float(ray @ expected)
                miss = float(np.linalg.norm(expected - along * ray))
                match = along > .3 and miss < max(.12, .08 * along) and .5 * along <= measured <= 2. * along
            else:
                match = np.linalg.norm(point[:2] - top[:2]) < .25 and abs(point[2] - top[2]) < .08
            if match and (best is None or ball['stamp'] > best['stamp']):
                best = ball
        return best

    def _golf_ball_on_bearing(self, view, label, colour_only=False):
        """The freshest golf ball (colour matching or unknown) seen along the camera bearing of
        the expected flare top at ANY range: the horizontal ray passes within
        GOLF_BEARING_LATERAL of the rod axis (beyond 0.3 m) and the ball is within
        GOLF_BEARING_HEIGHT of the top's height (a dislodged ball lies on the floor, ~0.8 m
        lower). Such a ball is still on its rod even if the flare position estimate is off;
        its absence, not its range, is evidence of dislodgement."""
        colour = label.split('_')[0]
        axis = np.asarray(self.memory['flare_xy'], float)
        ball_z = float(self.memory['flare_ball_z'])
        accepted = (colour,) if colour_only else (colour, 'unknown')
        best = None
        for ball in view.balls:
            if ball['label'] != 'golf_ball' or view.now - ball['stamp'] >= .6 or \
                    ball.get('colour') not in accepted or ball.get('camera_xyz') is None:
                continue
            camera = np.asarray(ball['camera_xyz'], float)[:2]
            ray = np.asarray(ball['xy'], float) - camera
            norm = float(np.linalg.norm(ray))
            if norm < 1e-6:
                continue
            ray /= norm
            expected = axis - camera
            along = float(ray @ expected)
            miss = abs(float(ray[0] * expected[1] - ray[1] * expected[0]))
            if along > .3 and miss < max(GOLF_BEARING_LATERAL, .1 * along) and \
                    abs(float(ball['z']) - ball_z) < GOLF_BEARING_HEIGHT:
                if best is None or ball['stamp'] > best['stamp']:
                    best = ball
        return best

    def _golf_balls_at_flare(self, view, max_age=1.):
        """Fresh golf balls (any colour) at the expected flare top: camera ray within
        max(GOLF_BEARING_LATERAL, 10 % of the range) of the rod axis, size-based range 0.5-2x
        the expected, height within GOLF_BEARING_HEIGHT of the top (without a camera ray:
        within 0.4 m of the axis)."""
        axis = np.asarray(self.memory['flare_xy'], float)
        ball_z = float(self.memory['flare_ball_z'])
        out = []
        for ball in view.balls:
            if ball['label'] != 'golf_ball' or view.now - ball['stamp'] >= max_age or ball.get('xy') is None:
                continue
            if ball.get('camera_xyz') is None:
                if np.linalg.norm(np.asarray(ball['xy'], float) - axis) < .4:
                    out.append(ball)
                continue
            camera = np.asarray(ball['camera_xyz'], float)[:2]
            ray = np.asarray(ball['xy'], float) - camera
            measured = float(np.linalg.norm(ray))
            if measured < 1e-6:
                continue
            ray /= measured
            expected = axis - camera
            along = float(ray @ expected)
            miss = abs(float(ray[0] * expected[1] - ray[1] * expected[0]))
            if along > .3 and miss < max(GOLF_BEARING_LATERAL, .1 * along) and .5 * along <= measured <= 2. * along \
                    and abs(float(ball['z']) - ball_z) < GOLF_BEARING_HEIGHT:
                out.append(ball)
        return out

    def _golf_viewable(self, view):
        """Is the expected golf-ball position (flare top) inside the front camera's view at
        a range where a 4.3 cm ball is detectable? Only then is NOT seeing it evidence."""
        xy, ball_z = self.memory['flare_xy'], self.memory['flare_ball_z']
        heading = np.array([math.cos(view.yaw), math.sin(view.yaw)])
        relative = np.asarray(xy, float) - (view.position[:2] + heading * self.arena.get('front_camera_x', FRONT_CAMERA_X))
        distance = float(np.linalg.norm(relative))
        if not GOLF_VIEW_RANGE[0] <= distance <= GOLF_VIEW_RANGE[1]:
            return False
        bearing = wrap_angle(math.atan2(relative[1], relative[0]) - view.yaw)
        camera_z = float(view.position[2]) if len(view.position) > 2 else -(view.depth or 0.)
        elevation = math.atan2(ball_z - camera_z, distance)
        return abs(bearing) < .35 and abs(elevation) < .30

    def _flare_sigma_along(self, view, label, direction):
        """Relative flare-position sigma along the approach: the track's own sigma plus
        the vehicle drift since its last update (the thin rod is often last ranged from
        metres away; up close only the golf ball is detected)."""
        tracks = self._tracks(view, label, min_hits=1)
        if not tracks:
            return .15
        track = min(tracks, key=lambda t: np.linalg.norm(t.position[:2] - self.memory['flare_xy']))
        own = float(direction @ track.covariance[:2, :2] @ direction)
        drift = .03 + .004 * min(max(0., view.now - track.stamp), 60.)
        return math.sqrt(max(0., own) + drift ** 2)

    def _s_flare_bump(self, view):
        local = self._local()
        label = self.flare_plan[self.flare_index]
        xy, direction, yaw, depth = self._flare_geometry(view)
        viewable = self._golf_viewable(view)
        last = local.get('tick')
        local['tick'] = view.now
        if self._golf_ball_on_top(view, label) is not None:
            local['seen_on_top'], local['unseen'] = view.now, 0.
        elif self._golf_ball_on_bearing(view, label) is not None:
            local['unseen'] = 0.            # still on its rod; only the range estimate disagrees
        elif viewable and last is not None and 'seen_on_top' in local:
            local['unseen'] = local.get('unseen', 0.) + min(view.now - last, .3)
        # The stroke continues past the estimated rod axis by 6 cm plus 2 sigma of the
        # flare position along the approach (bounded): a flare estimated 10 cm short
        # must still be reached. Task-flare contact is permitted; the rod may stop the hull.
        if 'overshoot' not in local:
            local['overshoot'] = .06 + min(.25, 2 * self._flare_sigma_along(view, label, direction))
        overshoot = local['overshoot']
        travelled = float((view.position[:2] - self.memory['bump_start']) @ direction)
        front_to_axis = float((xy - view.position[:2]) @ direction) - HULL_LENGTH / 2
        # Stall: the hull pressed against the rod (static or weighted) and stopped - less
        # than 3 cm of progress over the last 2.5 s (displacement, not the noisy velocity).
        history = local.setdefault('history', [])
        history.append((view.now, view.position[:2].copy()))
        while len(history) > 2 and view.now - history[1][0] >= 2.5:
            history.pop(0)
        stalled = travelled > .45 and view.now - history[0][0] >= 2.5 and \
            float(np.linalg.norm(view.position[:2] - history[0][1])) < .03
        # How close the hull front came to the (estimated) rod: a ball cannot be knocked off
        # by a stroke that ended short of the rod.
        self.memory['flare_reach'] = min(self.memory.get('flare_reach', float('inf')), front_to_axis)
        self.memory['flare_stalled'] = bool(self.memory.get('flare_stalled') or stalled)
        if front_to_axis < -overshoot or travelled > .65 + overshoot + .10 or stalled:
            self._go('FLARE_CONFIRM', view.now, 'bump stroke completed' + (' (hull stopped by the rod)' if stalled else ''),
                     {'front_to_axis_m': front_to_axis, 'overshoot_m': overshoot, 'travelled_m': travelled})
            return self._s_flare_confirm(view)
        if local.get('unseen', 0.) > 1.5 and travelled > .3 and front_to_axis < FLARE_REACH:
            # The ball was on top during this stroke, the hull front has reached the rod and the
            # ball has not been seen for 1.5 s although it was in view (beyond 0.6 m) and not on
            # the flare bearing at any range: check (FLARE_CONFIRM decides from viewable frames).
            self._go('FLARE_CONFIRM', view.now, 'golf ball no longer seen during the stroke', {'front_to_axis_m': front_to_axis})
            return self._s_flare_confirm(view)
        goal = xy - direction * (HULL_LENGTH / 2 - overshoot - .05)
        return Intent('FLARE_BUMP', goal=goal, yaw=yaw, depth=depth, motion='bump', max_speed=.10, camera='front', direct=True,
                      permissions=self._flare_permission(view, label, xy), manipulator=self._claw_hold(view))

    def _flare_permission(self, view, label, xy):
        """Contact permission for THIS coloured task flare (never orange): during the
        stroke and while backing straight off it after the stroke. Without it the vehicle,
        still touching the rod, would 'escape' sideways out of the rod's inflated
        footprint and lose the camera view needed to confirm the result."""
        if label == 'orange_flare':
            return []
        # The track being bumped: the coloured track, or the uncoloured rod track the golf ball
        # identified (the planner exempts exactly this track id, never other rods).
        rods = self._tracks(view, label, min_hits=1)
        if self.memory.get('flare_track_id') is not None:
            rods += [t for t in self._tracks(view, 'flare', min_hits=1) if t.track_id == self.memory['flare_track_id']]
        rods = [t for t in rods if np.linalg.norm(t.position[:2] - np.asarray(xy, float)[:2]) < .6]
        track_id = min(rods, key=lambda t: np.linalg.norm(t.position[:2] - np.asarray(xy, float)[:2])).track_id if rods else -1
        return [{'kind': 'flare_contact', 'label': label, 'track_id': int(track_id), 'xy': np.asarray(xy, float).tolist(),
                 'radius': .06}]

    def _s_flare_confirm(self, view):
        """Back off to a viewing distance, then decide from frames in which the golf ball
        would be visible: seen on top 4 times => bump again (bounded); viewable but not
        seen for GOLF_VIEW_TIME => no longer on top. Absence counts only if the ball had
        been seen on this flare top before the bump (otherwise it is no evidence)."""
        local = self._local()
        label = self.flare_plan[self.flare_index]
        xy, direction, yaw, depth = self._flare_geometry(view)
        retreat = xy - direction * (HULL_LENGTH / 2 + .9)
        viewable = self._golf_viewable(view)
        ball = self._golf_ball_on_top(view, label)
        bearing = None if ball is not None else self._golf_ball_on_bearing(view, label)
        last = local.get('tick')
        local['tick'] = view.now
        if ball is not None or bearing is not None:
            # Seen on top, or along the flare bearing at a range that does not match the estimate
            # (the ball is still on its rod; the flare is not exactly where it was assumed).
            sighting = ball if ball is not None else bearing
            local.setdefault('sightings', {})[round(sighting['stamp'], 3)] = sighting
            if ball is not None:
                local.setdefault('on_top', set()).add(round(ball['stamp'], 3))
            local['unseen'] = 0.
        elif viewable and last is not None:
            local['unseen'] = local.get('unseen', 0.) + min(view.now - last, .3)
        seen_before = len(self.memory.get('golf_seen_stamps', ()))
        reach = float(self.memory.get('flare_reach', float('inf')))
        contact_possible = reach < FLARE_REACH or bool(self.memory.get('flare_stalled'))
        if len(local.get('sightings', ())) >= GOLF_RELOCATE_FRAMES:
            # Still there: re-locate the flare from these sightings (the mapped rod they sit on,
            # else their median) and bump again (bounded).
            sightings = list(local['sightings'].values())
            new_xy, ball_z, track_id, how = self._locate_flare_from_golf(view, label, sightings)
            moved = float(np.linalg.norm(new_xy - np.asarray(xy, float)))
            self.memory['flare_xy'], self.memory['flare_ball_z'] = new_xy, ball_z
            if track_id is not None:
                self.memory['flare_track_id'] = track_id
            self.memory.pop('flare_dir', None)          # re-approach along the new bearing
            if not self._retry('FLARE_BUMP', view.now, 'FLARE_APPROACH',
                               'golf ball still on top (flare re-located %.2f m: %s)' % (moved, how)):
                self._flare_done('failed: golf ball still on top after retries', view)
        elif local.get('unseen', 0.) >= GOLF_VIEW_TIME:
            evidence = {'unseen_viewable_s': round(local['unseen'], 2), 'seen_before_bump': seen_before,
                        'stroke_reach_m': round(reach, 3) if math.isfinite(reach) else None,
                        'hull_stopped_by_rod': bool(self.memory.get('flare_stalled'))}
            if seen_before >= 3 and contact_possible:
                self.memory['flare_result'] = 'golf ball no longer observed on flare top'
                self._go('FLARE_RETREAT', view.now, '%s: golf ball dislodged (visual)' % label, evidence)
            elif seen_before >= 3:
                self.memory['flare_result'] = 'golf ball not seen after a stroke that ended %.2f m short of the rod; ' \
                    'dislodgement unverified' % reach
                self._go('FLARE_RETREAT', view.now, '%s: outcome unverified (no contact possible)' % label, evidence)
            else:
                self.memory['flare_result'] = 'contact stroke made; dislodgement unverified (golf ball never observed on top)'
                self._go('FLARE_RETREAT', view.now, '%s: outcome unverified' % label, evidence)
        return Intent('FLARE_CONFIRM', goal=retreat, yaw=yaw, depth=depth, motion='retreat', max_speed=.12, camera='front',
                      direct=True, permissions=self._flare_permission(view, label, xy), manipulator=self._claw_hold(view))

    def _s_flare_retreat(self, view):
        xy, direction, yaw, depth = self._flare_geometry(view)
        retreat = xy - direction * (HULL_LENGTH / 2 + .9)
        if np.linalg.norm(retreat - view.position[:2]) < .2:
            self.memory.pop('flare_dir', None)
            result = self.memory.get('flare_result', 'dislodged')
            # only an observed disappearance of the golf ball is claimed as completed
            self._flare_done(('unverified: ' if 'unverified' in result else 'completed: ') + result, view)
            return Intent('FLARES', motion='hold')
        return Intent('FLARE_RETREAT', goal=retreat, yaw=yaw, depth=depth, motion='retreat', camera='back', direct=True,
                      permissions=self._flare_permission(view, self.flare_plan[self.flare_index], xy),
                      manipulator=self._claw_hold(view))

    # ── surfacing ─────────────────────────────────────────────────────
    def _square_plausible(self, square):
        """A square observation must lie near the arena prior (it floats 'next to the
        qualification gates'); blue props elsewhere can mimic a few markers."""
        prior = self._square_prior()
        return prior is None or np.linalg.norm(np.asarray(square['centre'], float) - prior) < SQUARE_PRIOR_RADIUS

    def _s_goto_square(self, view):
        square = view.square
        if square is not None and view.now - square['stamp'] < 1.5 and square.get('std', 1.) < .4 and \
                self._square_plausible(square):
            self.memory['square'] = square
            self._go('ALIGN_SQUARE', view.now, 'Surfacing Square observed (%s camera)' % square.get('camera'))
        prior = self._square_prior()
        if prior is None:
            self._go('SURFACE', view.now, 'no Surfacing Square prior configured')
            return Intent('SURFACE', motion='hold')
        t = view.now - self.entered
        offset = np.array([math.cos(t * .15), math.sin(t * .15)]) * min(1.5, .05 * t) if t > 25 else np.zeros(2)
        goal = prior + offset
        toward = goal - view.position[:2]
        return Intent('GOTO_SQUARE', goal=goal, yaw=math.atan2(toward[1], toward[0]) if np.linalg.norm(toward) > 1. else None,
                      depth=self.cruise_depth, camera='front', manipulator=self._claw_hold(view))

    def _robust_square(self, local, square, keep=8):
        """Median of the last `keep` template fits (front/back camera): one wrong fit
        must not move the alignment target (a single fit can be off by a marker pitch)."""
        fits = local.setdefault('fits', [])
        fits.append(square)
        del fits[:-keep]
        centres = np.array([f['centre'] for f in fits], float)
        median = np.median(centres, axis=0)
        nearest = min(fits, key=lambda f: float(np.linalg.norm(np.asarray(f['centre'], float) - median)))
        spread = float(np.median(np.linalg.norm(centres - median, axis=1))) if len(fits) > 2 else float(square.get('std', .3))
        return dict(nearest, centre=median.tolist(), std=max(float(nearest.get('std', .3)), spread),
                    method='median of %d template fits' % len(fits))

    def _square_depth(self, view):
        """Below cruise depth (wider up-camera footprint on the markers), keeping the
        stowed claw >= 0.20 m above the measured floor and the hull top >= 0.11 m below
        the hanging markers."""
        depth = self.cruise_depth + .15
        if view.depth is not None and view.altitude is not None:
            floor_depth = view.depth - DOWN_CAMERA_Z + view.altitude      # altitude is measured from the down camera
            depth = min(depth, floor_depth + MAGNET_STOWED_LOWEST_Z - .20)
        return max(depth, SQUARE_MARKER_BOTTOM + HULL_TOP_Z + .11)

    def _s_align_square(self, view):
        """Centre under the Surfacing Square. In the shallow end the up camera sees no
        marker from below the centre (the nearest markers are 1 m away, ~0.35 m above
        the camera), so: (1) put the up camera under the nearest mid-side marker of the
        current estimate until a marker correction arrives ('up' estimate); (2) move to
        the corrected centre on odometry and ascend only within SQUARE_FIX_TRAVEL of
        that fix. Front-camera fits no longer replace an up-camera fix."""
        local = self._local()
        sq = view.square
        if sq is not None and view.now - sq['stamp'] < 1.0 and self._square_plausible(sq) and \
                (local.get('fix') is None or sq.get('camera') == 'up'):
            if sq.get('camera') == 'up':
                self.memory['square'] = sq
                local['fix'], local['fix_t'] = view.position[:2].copy(), view.now
            elif sq['stamp'] != local.get('last_fit_stamp'):
                local['last_fit_stamp'] = sq['stamp']
                self.memory['square'] = self._robust_square(local, sq)
        square = self.memory['square']
        centre = np.asarray(square['centre'], float)
        depth = self._square_depth(view)
        fix = local.get('fix')
        travel = None if fix is None else float(np.linalg.norm(view.position[:2] - fix))
        if fix is None or travel > SQUARE_FIX_TRAVEL:
            if 'marker_offset' not in local:
                # The nearest mid-side marker, kept as a fixed offset from the (refined)
                # centre so the target does not hop between markers as estimates update.
                yaw_sq = float(square.get('yaw', 0.))
                offsets = [np.array([math.cos(yaw_sq + k * math.pi / 2), math.sin(yaw_sq + k * math.pi / 2)])
                           for k in range(4)]
                local['marker_offset'] = min(offsets, key=lambda o: float(np.linalg.norm(centre + o - view.position[:2])))
            heading_vec = np.array([math.cos(view.yaw), math.sin(view.yaw)])
            # Probe points around the marker estimate along the edge normal: the front-camera
            # fit tends to place the square slightly too near (range from the marker plane),
            # so after the nominal point try 0.25 m further in, then 0.25 m out.
            probes = (0., .25, -.25)
            inward = -_unit(local['marker_offset'])
            probe = probes[local.get('probe', 0) % len(probes)]
            goal = centre + local['marker_offset'] + inward * probe - heading_vec * UP_CAMERA_X
            if np.linalg.norm(goal - view.position[:2]) < .12:
                local.setdefault('at_marker', view.now)
                if view.now - local['at_marker'] > 4.:
                    local['probe'] = local.get('probe', 0) + 1
                    local.pop('at_marker')
                    if local['probe'] % len(probes) == 0:
                        # no marker overhead at any probe point: try the next mid-side marker
                        o = local['marker_offset']
                        local['marker_offset'] = np.array([-o[1], o[0]])
            else:
                local.pop('at_marker', None)
            # The square is usually first seen by the front camera 5-8 m away: cruise there
            # (v4.0.3 covered that distance at precision speed, ~60 s), precision for the last metre.
            far = float(np.linalg.norm(goal - view.position[:2])) > 1.2
            return Intent('ALIGN_SQUARE', goal=goal, yaw=view.yaw, depth=depth, motion='cruise' if far else 'precision',
                          camera='up', max_speed=None if far else .15, manipulator=self._claw_hold(view),
                          hold_reason='' if fix is None else 'up-camera fix too old (%.1f m travelled)' % travel)
        error = float(np.linalg.norm(centre - view.position[:2]))
        # Inner clear width 1.95 m, hull half-diagonal 0.36 m: 0.61 m of centre error still clears
        # the frame at any yaw; 0.20 m leaves room for the fix error and drift while ascending.
        if error < SQUARE_CENTRE_TOLERANCE and np.linalg.norm(view.velocity) < .08:
            local.setdefault('since', view.now)
            if view.now - local['since'] > .6:
                self._go('ASCEND_SQUARE', view.now, 'vehicle centred under Surfacing Square (up-camera marker fix)',
                         {'centre_error_m': error, 'travel_since_up_fix_m': travel, 'square_estimate': square.get('method'),
                          'square_std_m': square.get('std')})
        else:
            local.pop('since', None)
        return Intent('ALIGN_SQUARE', goal=centre, yaw=view.yaw, depth=depth, motion='cruise' if error > .45 else 'precision',
                      camera='up', max_speed=.25 if error > .45 else .12, face_travel=False, manipulator=self._claw_hold(view))

    def _s_ascend_square(self, view):
        local = self._local()
        if view.square is not None and view.now - view.square['stamp'] < 1.0 and self._square_plausible(view.square) \
                and view.square.get('camera') == 'up':
            self.memory['square'] = view.square
        centre = np.asarray(self.memory['square']['centre'], float)
        error = float(np.linalg.norm(centre - view.position[:2]))
        # Inner clear width 1.95 m; hull diagonal 0.72 m: keep >=0.5 m margin to the frame.
        if error > .5:
            self._go('ALIGN_SQUARE', view.now, 'drifted %.2f m from square centre while ascending' % error)
            return Intent('ALIGN_SQUARE', motion='hold')
        if view.depth is not None and view.depth < .04:
            self.task['surfacing'] = 'surfaced inside Surfacing Square (estimated)'
            self._go('FINISHED', view.now, 'surfaced: attempt ends', {'centre_error_m': error})
        target = max(0., (view.depth or .6) - .10)
        return Intent('ASCEND_SQUARE', goal=centre, yaw=view.yaw, depth=target if view.depth and view.depth > .15 else 0.,
                      motion='precision', camera='up', max_speed=.08, manipulator=self._claw_hold(view))

    def _safe_surface_point(self, view):
        """Where to ascend without meeting the floating Surfacing-Square frame: in place
        if the hull (circumscribed radius + 0.20 m + 2 sigma of the square estimate) is
        clear of the frame; the square centre if the vehicle is inside the frame;
        otherwise just outside it. Without a square observation: in place."""
        position = view.position[:2].copy()
        square = self.memory.get('square')
        if square is None:
            return position, 'in place (square never observed)'
        centre = np.asarray(square['centre'], float)
        c, s = math.cos(square.get('yaw', 0.)), math.sin(square.get('yaw', 0.))
        rot = np.array([[c, -s], [s, c]])
        local = rot.T @ (position - centre)
        half = square.get('size', 2.) / 2
        clear = CIRCUMSCRIBED_RADIUS + .20 + 2 * float(square.get('std', .3))
        ax, ay = abs(local[0]), abs(local[1])
        inside = max(ax, ay) < half
        gap = half - max(ax, ay) if inside else math.hypot(max(ax - half, 0.), max(ay - half, 0.))
        if gap >= clear:
            return position, 'in place (%.2f m from the square frame)' % gap
        if inside:
            return centre, 'square centre (vehicle was inside the frame, %.2f m from it)' % gap
        out = local.copy()
        k = 0 if ax >= ay else 1
        out[k] = math.copysign(half + clear, local[k])
        return centre + rot @ out, 'outside the square frame (was %.2f m from it)' % gap

    def _s_surface(self, view):
        """Ascend at a point clear of the square frame. Ascent progress is monitored: no
        0.03 m of rise for 8 s at the surfacing point means something is overhead (frame
        tube, prop): side-step 1.2 m (away from the square if known) and retry, 3 times.
        A surfacing point not reached within SURFACE_REACH_TIME is given up and the vehicle
        ascends where it is (the overhead check still applies). Mission run int25: the point
        just outside the square lay toward the side wall, whose prior was inflated by 1.5 m
        of odometry drift; the vehicle crept toward it for 120 s and never surfaced."""
        local = self._local()
        if view.depth is not None and view.depth < .04:
            self.task['surfacing'] = self.task['surfacing'] if self.task['surfacing'] != 'pending' else 'surfaced (outside square)'
            self._go('FINISHED', view.now, 'surfaced: attempt ends')
        if 'goal' not in local:
            local['goal'], why = self._safe_surface_point(view)
            local['goal_since'] = view.now
            self.events.append({'t': view.now, 'event': 'surfacing point: ' + why})
        goal = local['goal']
        at_goal = float(np.linalg.norm(goal - view.position[:2])) < .30
        if not at_goal and view.now - local.get('goal_since', view.now) > SURFACE_REACH_TIME:
            local['goal'], local['goal_since'] = view.position[:2].copy(), view.now
            self.events.append({'t': view.now, 'event': 'surfacing point not reached in %.0f s: ascending in place'
                                % SURFACE_REACH_TIME})
            goal, at_goal = local['goal'], True
        if view.depth is not None and at_goal:
            if view.depth < local.get('best_depth', 1e9) - .03 or 'progress_t' not in local:
                local['best_depth'], local['progress_t'] = view.depth, view.now
            elif view.now - local['progress_t'] > 8. and local.get('sidesteps', 0) < 3:
                local['sidesteps'] = local.get('sidesteps', 0) + 1
                square = self.memory.get('square')
                away = view.position[:2] - np.asarray(square['centre'], float) if square is not None else None
                if away is None or np.linalg.norm(away) < 1e-3:
                    angle = view.yaw + math.pi / 2 * local['sidesteps']
                    away = np.array([math.cos(angle), math.sin(angle)])
                local['goal'], local['goal_since'] = view.position[:2] + _unit(away) * 1.2, view.now
                local.pop('progress_t', None)
                local.pop('best_depth', None)
                self.events.append({'t': view.now, 'event': 'ascent blocked at %.2f m depth: side-step %d' % (
                    view.depth, local['sidesteps'])})
                goal, at_goal = local['goal'], False
        hold_depth = view.depth if view.depth is not None else self.cruise_depth
        return Intent('SURFACE', goal=goal, yaw=view.yaw, depth=0. if at_goal else hold_depth, motion='precision',
                      manipulator=self._claw_hold(view), hold_reason='' if at_goal else 'moving to a surfacing point clear of the square frame')

    def _s_abort(self, view):
        if view.depth is not None and view.depth < .04:
            self._go('FINISHED', view.now, 'aborted and surfaced')
        return Intent('ABORT', goal=view.position[:2], yaw=view.yaw, depth=0., motion='hold', hold_reason='abort: surfacing',
                      manipulator=self._claw_hold(view))

    # ── qualification ─────────────────────────────────────────────────
    def _s_q_search_gate(self, view):
        gate = view.gate
        if gate is not None:
            centre, normal = self._gate_geometry(gate)
            if normal @ (centre - view.position[:2]) < 0:
                normal = -normal
            self.memory['gate_direction'] = normal
            self.gate = {'centre': centre, 'normal': normal, 'track_id': gate.track_id, 'z': float(gate.position[2]),
                         'method': gate.method, 'stamp': gate.stamp}
            self._go('Q_ALIGN', view.now, 'qualification gate validated (%s)' % gate.method)
            return Intent('Q_ALIGN', motion='hold')
        goal = self._search_pattern(view, (view.position[0] + 1., self.arena.get('qual_gate_x', 10.) - 1.5), 2.0)
        return Intent('Q_SEARCH_GATE', goal=goal, yaw=0., depth=.5, camera='front')

    def _q_depth(self):
        # Hanging gate: posts from the surface to 1.0 m; centre the 0.3 m hull at 0.5 m.
        return .5

    def _q_align(self, view, state, nxt):
        gate = view.gate
        if gate is not None and np.linalg.norm(gate.position[:2] - self.gate['centre']) < .6:
            centre, normal = self._gate_geometry(gate)
            if normal @ self.gate['normal'] < 0:
                normal = -normal
            self.gate.update({'centre': centre, 'normal': normal, 'stamp': gate.stamp})
        direction = self.gate['normal'] if state == 'Q_ALIGN' else -self.gate['normal']
        approach = self.gate['centre'] - direction * 1.6
        yaw = math.atan2(direction[1], direction[0])
        lateral = abs(float((view.position[:2] - self.gate['centre']) @ np.array([-direction[1], direction[0]])))
        distance = float(np.linalg.norm(approach - view.position[:2]))
        fresh = view.now - self.gate.get('stamp', -1e9) < 3.
        if distance < .3 and lateral < .12 and abs(wrap_angle(yaw - view.yaw)) < .15 and fresh:
            self._go(nxt, view.now, 'aligned with qualification gate')
        return Intent(state, goal=approach, yaw=yaw, depth=self._q_depth(), motion='precision' if distance < .8 else 'cruise',
                      camera='front', hold_reason='' if fresh or distance > .3 else 'waiting for fresh gate measurement')

    def _s_q_align(self, view):
        return self._q_align(view, 'Q_ALIGN', 'Q_CROSS_1')

    def _s_q_realign(self, view):
        return self._q_align(view, 'Q_REALIGN', 'Q_CROSS_2')

    def _q_cross(self, view, state, sign, nxt):
        direction = self.gate['normal'] * sign
        yaw = math.atan2(direction[1], direction[0])
        along = float((view.position[:2] - self.gate['centre']) @ direction)
        exit_point = self.gate['centre'] + direction * (HULL_LENGTH / 2 + GATE_PASS_MARGIN + .45)
        if along > HULL_LENGTH / 2 + GATE_PASS_MARGIN:
            self._go(nxt, view.now, 'qualification pass %s complete (rear of hull past gate plane)' % ('1' if sign > 0 else '2'))
        return Intent(state, goal=exit_point, yaw=yaw, depth=self._q_depth(), motion='gate', direct=True, max_speed=.25,
                      camera='front')

    def _s_q_cross_1(self, view):
        return self._q_cross(view, 'Q_CROSS_1', 1., 'Q_UTURN')

    def _s_q_cross_2(self, view):
        return self._q_cross(view, 'Q_CROSS_2', -1., 'Q_DONE')

    def _s_q_uturn(self, view):
        # Omnidirectional U-turn: back away 2 m beyond the gate while yawing 180 degrees.
        direction = self.gate['normal']
        target = self.gate['centre'] + direction * 2.4
        yaw = math.atan2(-direction[1], -direction[0])
        if np.linalg.norm(target - view.position[:2]) < .3 and abs(wrap_angle(yaw - view.yaw)) < .2:
            self._go('Q_REALIGN', view.now, 'U-turn complete')
        return Intent('Q_UTURN', goal=target, yaw=yaw, depth=self._q_depth(), motion='precision', camera='back')


HULL_HEIGHT_HALF = HULL_HEIGHT / 2      # legacy name (v3 tests); the hull is not symmetric: use HULL_TOP_Z / HULL_BOTTOM_Z
