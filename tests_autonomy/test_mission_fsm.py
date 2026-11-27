"""Mission FSM: entry conditions, completion evidence, timeouts, retries and failure paths.

Pure-Python tests on synthetic WorldViews (no ROS, no simulator truth): every
transition below must be triggered by SENSED evidence, never by reaching a
waypoint or by elapsed time alone (except explicit timeouts).

The FSM supports three manipulators with the XYZ Octagon geometry (vehicle.py):
  OCTAGON  electromagnet on the winch rope, no fingers (the vehicle default)
  V3       caging claw with fingers, no magnet (gripper_fingers=True, magnetic_gripper=False)
  HYBRID   magnet + fingers (v3.1)
FsmTests keeps the claw-logic tests of V3 / HYBRID; OctagonTests (test_octagon_mission.py)
covers the Octagon path, the green-lamp listening and the task order.
"""
from pathlib import Path
import math
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/auv_autonomy'))
from auv_autonomy.mission_fsm import (MissionFSM, WorldView, SPECS, MAX_RETRIES, HULL_HEIGHT_HALF, DRUM_RIM_CLEARANCE,
                                     FOLDED_TOOL_RADIUS, MAGNET_STOWED_LOWEST_Z, SQUARE_MARKER_BOTTOM, GATE_STANDOFF)
from auv_autonomy.models import Target
from auv_autonomy.vehicle import (BALL_RADIUS, CLAW_AXIS, MAGNET_FACE_IN_STAGE_Z, base_xy_for_tool,
                                  HULL_LENGTH, FINGER_OPEN, FINGER_CLOSED, DOWN_CAMERA_Z, tcp_base, UP_CAMERA_MOUNT,
                                  HULL_TOP_Z)

ARENA = {'gate_line_x': 11.7, 'flare_band_x': [13.5, 19.3], 'target_zone_xy': [21.7, 0.], 'target_zone_length': 8.,
         'target_zone_width': 2., 'surfacing_square_xy': [1.95, 4.4], 'qual_gate_x': 9.7}
V3_ARENA = dict(ARENA, magnetic_gripper=False, gripper_fingers=True)      # caging claw
HYBRID_ARENA = dict(ARENA, magnetic_gripper=True, gripper_fingers=True)   # magnet + fingers
HOLDING = {'extension': 0., 'finger_positions': [0.] * 4, 'fingers_closed': True, 'fingers_open': False,
           'ball_present': True, 'visual_possession': False, 'visual_check_available': False, 'stalled': False,
           'state': 'HOLDING_BALL', 'last_event': ''}


def drum(label, xy, tid, camera='front', stamp=0., rim=-.94, sigma=.05, hits=5):
    return Target(label, [xy[0], xy[1], rim - .15], np.eye(3) * sigma ** 2, stamp, radius=.3, height=.3,
                  camera=camera, track_id=tid, hits=hits, method='floor_contact')


def view(now, xy=(0., 0.), yaw=0., depth=.65, **kw):
    kw.setdefault('manipulator', dict(HOLDING))
    return WorldView(now=now, position=np.array([xy[0], xy[1], -depth]), yaw=yaw, depth=depth, **kw)


class FsmTests(unittest.TestCase):
    def fsm(self, profile='full_tasks', arena=None):
        f = MissionFSM(profile, V3_ARENA if arena is None else arena)
        f.start(0.)
        return f

    # ── start / preflight ────────────────────────────────────────────
    def test_full_tasks_preflight_requires_ball_in_claw(self):
        f = self.fsm()
        empty = dict(HOLDING, ball_present=False, state='EMPTY')
        intent = f.step(view(1., manipulator=empty))
        self.assertEqual(f.state, 'PREPARE')
        self.assertIn('payload ball not detected', intent.hold_reason)
        f.step(view(2.))
        self.assertEqual(f.state, 'DIVE')

    def test_navigation_demo_needs_no_manipulator_and_qualification_has_own_states(self):
        demo = self.fsm('navigation_demo')
        demo.step(view(1., manipulator=None))
        self.assertEqual(demo.state, 'DIVE')
        q = self.fsm('qualification')
        q.step(view(1., manipulator=None))
        self.assertEqual(q.state, 'DIVE')
        for t in (2., 3.5):
            q.step(view(t, depth=.5, manipulator=None))
        self.assertEqual(q.state, 'Q_SEARCH_GATE')

    def test_every_timed_state_has_a_failure_transition(self):
        for state, (timeout, failure) in SPECS.items():
            if timeout is not None:
                self.assertIsNotNone(failure, state)

    # ── navigation ───────────────────────────────────────────────────
    def test_gate_pass_requires_rear_of_hull_beyond_plane(self):
        f = self.fsm()
        f.state, f.entered = 'CROSS_GATE', 0.
        f.gate = {'centre': np.array([12., 0.]), 'normal': np.array([1., 0.]), 'z': -.75, 'track_id': 1, 'method': 'pnp'}
        f.step(view(1., (12.4, 0.), depth=.75))
        self.assertEqual(f.state, 'CROSS_GATE')            # centre past, rear of hull not yet
        f.step(view(2., (12. + HULL_LENGTH / 2 + .26, 0.), depth=.75))
        self.assertEqual(f.state, 'SELECT_DRUM')
        self.assertTrue(f.task['navigation'])

    def test_aligned_without_fresh_fix_crosses_a_well_mapped_gate_after_a_wait(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_GATE', 0.
        f.gate = {'centre': np.array([12., 0.]), 'normal': np.array([1., 0.]), 'z': -.75, 'track_id': 1,
                  'method': 'pnp', 'stamp': -10., 'hits': 12}
        for t in np.arange(1., 6.5, .5):
            f.step(view(t, (12. - GATE_STANDOFF, 0.), depth=.75))
        self.assertEqual(f.state, 'ALIGN_GATE')                     # waits for a fresh fix first
        for t in np.arange(6.5, 8.5, .5):
            f.step(view(t, (12. - GATE_STANDOFF, 0.), depth=.75))
        self.assertEqual(f.state, 'CROSS_GATE')
        g = self.fsm()
        g.state, g.entered = 'ALIGN_GATE', 0.
        g.gate = dict(f.gate, hits=3)                               # barely mapped: keep waiting
        for t in np.arange(1., 9., .5):
            g.step(view(t, (12. - GATE_STANDOFF, 0.), depth=.75))
        self.assertEqual(g.state, 'ALIGN_GATE')
        h = self.fsm()                                              # mission run int22: validated from 5
        h.state, h.entered = 'ALIGN_GATE', 0.                       # PnP measurements, lost at the standoff
        h.gate = dict(f.gate, hits=5)
        for t in np.arange(1., 8.5, .5):
            h.step(view(t, (12. - GATE_STANDOFF, 0.), depth=.75))
        self.assertEqual(h.state, 'CROSS_GATE')

    # v4.0.4 gate strategy -------------------------------------------------------------
    def gate_pose(self, xy, tid=7, stamp=1., hits=6, z=-1.25):
        return Target('gate', [xy[0], xy[1], z], np.eye(3) * .1 ** 2, stamp, radius=.8, height=1.5, track_id=tid,
                      hits=hits, normal=[1., 0., 0.], method='gate_structural_keypoints_pnp')

    def test_gate_search_dashes_then_sweeps_beyond_the_orange_zone_facing_the_line(self):
        f = self.fsm(arena=dict(V3_ARENA, orange_zone_x=[3., 7.], pool_bounds=[-1., 24., -18.5, 31.5]))
        f.state, f.entered = 'SEARCH_GATE', 0.
        intent = f.step(view(1., (0., 0.)))
        self.assertGreaterEqual(intent.goal[0], 7. + 1.)                  # never inside the orange-flare zone
        self.assertLessEqual(intent.goal[0], 11.7 - 1.8)
        self.assertEqual(intent.goal[1], 0.)                              # dash straight toward the line
        self.assertEqual(intent.yaw, 0.)                                  # camera square to the gate line
        self.assertFalse(intent.face_travel)
        legs = [0.]
        for t in range(2, 16):
            intent = f.step(view(float(t), tuple(intent.goal)))
            if round(float(intent.goal[1]), 1) != legs[-1]:
                legs.append(round(float(intent.goal[1]), 1))
        self.assertEqual(legs[:5], [0., 4., -4., 7., -7.])                # drawn side first, then the other
        h = self.fsm(arena=dict(V3_ARENA, orange_zone_x=[3., 7.], gate_hint_y=3.5))
        h.state, h.entered = 'SEARCH_GATE', 0.
        self.assertEqual(h.step(view(1., (0., 0.))).goal[1], 3.5)        # gate seen from the deck: dash there
        box = Target('gate', [12., -5., -1.2], np.eye(3) * .5, 1., track_id=3, hits=2, method='gate_bbox_approx')
        self.assertEqual(h.step(view(1.5, (0., 0.), targets=[box])).goal[1], -5.)   # unvalidated box: go look

    def test_gate_memory_survives_new_track_ids_and_ignores_a_single_far_detection(self):
        f = self.fsm()
        f.state, f.entered = 'SEARCH_GATE', 0.
        f.step(view(1., (6., 0.), gate=self.gate_pose((11.9, 1.0), tid=7, stamp=1.)))
        self.assertEqual(f.state, 'ALIGN_GATE')
        # the tracker re-initialised the gate: new id, 0.9 m from the long-range estimate
        f.step(view(2., (8., .5), targets=[self.gate_pose((11.6, .2), tid=12, stamp=2.)]))
        np.testing.assert_allclose(f.gate['centre'], [11.6, .2])
        self.assertEqual(f.gate['fixes'], 2)
        # one gate-like detection 6 m away does not steal the remembered gate
        f.step(view(3., (8., .5), targets=[self.gate_pose((11.5, 6.), tid=13, stamp=3.)]))
        np.testing.assert_allclose(f.gate['centre'], [11.6, .2])
        self.assertEqual(f.state, 'ALIGN_GATE')

    def test_align_keeps_the_gate_in_view_and_crosses_from_the_window_without_stopping(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_GATE', 0.
        f.gate = {'centre': np.array([12., 0.]), 'normal': np.array([1., 0.]), 'z': -1.25, 'track_id': 1,
                  'method': 'gate_structural_keypoints_pnp', 'stamp': 1., 'seen': 1., 'hits': 6, 'fixes': 3}
        intent = f.step(view(1.5, (8., 2.5), depth=1.05))
        self.assertAlmostEqual(intent.yaw, math.atan2(-2.5, 4.), places=6)   # camera locked on the gate centre
        self.assertFalse(intent.face_travel)
        np.testing.assert_allclose(intent.goal, [12. - 3.4, 0.])             # onto the centre line, not forward
        # on the centre line 3.3 m in front, facing it, at depth, fresh fix: cross at once
        intent = f.step(view(2., (8.7, .1), depth=1.05))
        self.assertEqual(f.state, 'CROSS_GATE')
        self.assertGreater(intent.max_speed, .3)

    def test_gate_unseen_where_remembered_is_looked_for_locally_never_a_restart(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_GATE', 0.
        f.gate = {'centre': np.array([12., 0.]), 'normal': np.array([1., 0.]), 'z': -1.25, 'track_id': 1,
                  'method': 'gate_structural_keypoints_pnp', 'stamp': 0., 'seen': 0., 'hits': 3, 'fixes': 1}
        goals = []
        for t in np.arange(1., 40., .5):
            intent = f.step(view(t, (9., 1.), yaw=math.atan2(-1., 3.), depth=1.05))
            goals.append(np.round(intent.goal, 1).tolist())
        self.assertEqual(f.state, 'ALIGN_GATE')                              # no global search restart
        self.assertIn([12. - 3.4, 0.], goals)                                # look points around the memory
        f2 = self.fsm()
        f2.state, f2.entered = 'ALIGN_GATE', 0.
        f2.gate = dict(f.gate)
        f2.step(view(80., (9., 1.), depth=1.05))                            # 70 s timeout
        self.assertEqual(f2.state, 'SEARCH_GATE')
        self.assertIsNone(f2.gate)
        intent = f2.step(view(80.5, (9., 1.)))
        self.assertEqual(intent.goal[1], 0.)                                 # search around the lost gate

    def test_search_parks_in_front_of_a_fitted_but_unconfirmed_gate(self):
        # v4.0.5: one or two fits make a tentative track that also absorbs the detector boxes;
        # the search used to sweep on past it
        f = self.fsm(arena=dict(V3_ARENA, orange_zone_x=[3., 7.]))
        f.state, f.entered = 'SEARCH_GATE', 0.
        tentative = self.gate_pose((11.6, -3.2), hits=2, stamp=4.)
        intent = f.step(view(4.5, (8., 2.), targets=[tentative]))
        self.assertEqual(f.state, 'SEARCH_GATE')
        self.assertEqual(intent.goal[1], -3.2)
        self.assertEqual(intent.yaw, 0.)

    def test_aligned_without_a_fresh_fix_waits_there_and_crosses_instead_of_looking_left_and_right(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_GATE', 0.
        f.gate = {'centre': np.array([12., 0.]), 'normal': np.array([1., 0.]), 'z': -1.25, 'track_id': 1,
                  'method': 'gate_structural_keypoints_pnp', 'stamp': 0., 'seen': 0., 'hits': 5, 'fixes': 2}
        f._local()['reacquire'] = {'k': 0, 't': 0.}               # the re-look was already running
        goals = []
        for t in np.arange(1., 9., .5):
            intent = f.step(view(t, (12. - 3.4, 0.), depth=1.05))
            goals.append(None if intent.goal is None else np.round(intent.goal, 1).tolist())
            if f.state != 'ALIGN_GATE':
                break
        self.assertEqual(f.state, 'CROSS_GATE')                   # after the 6 s wait, on the remembered gate
        self.assertNotIn([12. - 3.4, 1.3], goals)                  # never sent to the side look point

    def test_align_holds_three_metres_until_at_the_opening_depth(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_GATE', 0.
        f.gate = {'centre': np.array([12., 0.]), 'normal': np.array([1., 0.]), 'z': -1.25, 'track_id': 1,
                  'method': 'gate_structural_keypoints_pnp', 'stamp': 1., 'seen': 1., 'hits': 5, 'fixes': 2}
        shallow = f.step(view(1.5, (9.6, .5), depth=.65))         # 2.4 m in front at cruise depth
        np.testing.assert_allclose(shallow.goal, [9., 0.])         # back to 3.0 m: feet stay in the image
        self.assertAlmostEqual(shallow.depth, 1.05)
        deep = f.step(view(1.8, (9.6, .5), depth=1.05))
        np.testing.assert_allclose(deep.goal, [9.6, 0.])           # at depth: onto the line where it is

    def test_gate_normal_far_from_the_pool_axis_is_replaced_by_the_axis(self):
        f = self.fsm()
        oblique = Target('gate', [11.3, 4.5, -.7], np.eye(3) * .05 ** 2, 0., radius=.8, height=1.5, track_id=2, hits=9,
                         normal=[.5, .866, 0.], method='gate_structural_keypoints_pnp')
        centre, normal = f._gate_geometry(oblique)
        np.testing.assert_allclose(normal, [1., 0.])          # 60 deg off: rule-based axis used
        slight = Target('gate', [11.3, 4.5, -.7], np.eye(3) * .05 ** 2, 0., radius=.8, height=1.5, track_id=2, hits=9,
                        normal=[math.cos(-.1), math.sin(-.1), 0.], method='gate_structural_keypoints_pnp')
        _, normal = f._gate_geometry(slight)
        self.assertAlmostEqual(math.atan2(normal[1], normal[0]), -.1, places=6)   # measured yaw kept

    # ── acquisition ──────────────────────────────────────────────────
    def drums(self, stamp=0.):
        return [drum('red_drum', (21.7, -3.), 1, stamp=stamp), drum('red_drum', (21.9, -1.), 2, stamp=stamp),
                drum('blue_drum', (21.6, 1.), 3, stamp=stamp), drum('red_drum', (21.8, 3.), 4, stamp=stamp)]

    def test_drum_selection_requires_confident_unambiguous_association(self):
        f = self.fsm()
        f.state, f.entered = 'SELECT_DRUM', 0.
        weak = {'association': {2: .70, 1: .2, 4: .1}, 'ambiguous': False}
        f.step(view(1., (17., 0.), targets=self.drums(1.), acoustic=weak))
        self.assertEqual(f.state, 'SELECT_DRUM')
        ambiguous = {'association': {2: .95, 1: .03}, 'ambiguous': True}
        f.step(view(2., (17., 0.), targets=self.drums(2.), acoustic=ambiguous))
        self.assertEqual(f.state, 'SELECT_DRUM')
        strong = {'association': {2: .95, 1: .03}, 'ambiguous': False}
        f.step(view(3., (17., 0.), targets=self.drums(3.), acoustic=strong))
        self.assertEqual(f.state, 'APPROACH_DRUM')
        self.assertEqual(f.drum['track_id'], 2)

    def test_selection_timeout_falls_back_to_the_blue_drum(self):
        f = self.fsm()
        f.state, f.entered = 'SELECT_DRUM', 0.
        f.step(view(SPECS['SELECT_DRUM'][0] + 1., (17., 0.), targets=self.drums(150.)))
        self.assertEqual(f.state, 'APPROACH_DRUM')
        self.assertEqual(f.drum['label'], 'blue_drum')

    def place_over_drum(self, f, state, camera='down', stamp=10., speed=0., rim=-.94):
        target = drum('red_drum', (21.9, -1.), 2, camera=camera, stamp=stamp, rim=rim)
        f._remember_drum(target, 'test')
        f.memory['approach_yaw'] = 0.
        f.state, f.entered = state, 0.
        depth = f._drum_depth(f.drum['rim_z'])
        base = base_xy_for_tool(f.drum['xy'], 0.)
        return target, depth, base

    def overhead(self, f, rel_xy, t, depth, rim_z=-.94):
        # drum centre in the base frame: rim (pool frame) minus base height, minus half the drum depth
        return Target(f.drum['label'], [rel_xy[0], rel_xy[1], rim_z + depth - .15], np.eye(3) * .005 ** 2, t,
                      radius=.3, height=.3, camera='down', method='overhead_colour_disc')

    def test_align_drop_is_a_staged_relative_visual_servo(self):
        f = self.fsm()
        target, drop_depth, base = self.place_over_drum(f, 'ALIGN_DROP')
        view_depth = f._drum_depth(f.drum['rim_z'], extra=.25)
        intent = f.step(view(10., base, depth=drop_depth))
        self.assertIn('searching', intent.hold_reason)                  # no rim fix: no servo error
        self.assertIsNone(intent.tool_error_body)
        self.assertAlmostEqual(intent.depth, view_depth)                # first view the whole rim from higher up
        tool = np.asarray(tcp_base(0.)[:2], float)                       # tool point in the base frame
        t = 10.
        stages = set()
        for k in range(10):                                             # rim seen 6 cm off the tool: no deploy
            t += .3
            depth = view_depth if f._local().get('stage', 'view') == 'view' else drop_depth
            intent = f.step(view(t, base, depth=depth, relative=[self.overhead(f, tool + [.06, 0.], t, depth)],
                                 localization_ok=False))
            stages.add(f._local().get('stage'))
            self.assertIsNotNone(intent.tool_error_body)
            np.testing.assert_allclose(intent.tool_error_body, [.06, 0.], atol=1e-9)
        self.assertEqual(f.state, 'ALIGN_DROP')
        self.assertIn('descend', stages)                                # 6 cm < 10 cm: descending, not deploying
        for k in range(10):                                             # servo converged to 5 mm
            t += .3
            f.step(view(t, base, depth=drop_depth, relative=[self.overhead(f, tool + [.005, 0.], t, drop_depth)],
                        localization_ok=False))
            if f.state != 'ALIGN_DROP':
                break
        self.assertEqual(f.state, 'DEPLOY_BALL')                         # settled without odometry

    def test_deploy_requires_release_feedback_and_bounded_recycling(self):
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'DEPLOY_BALL')
        q = f._drop_extension(view(0., base, depth=depth))
        extended = dict(HOLDING, extension=q)
        intent = f.step(view(1., base, depth=depth, manipulator=extended))
        self.assertAlmostEqual(intent.manipulator['finger'], FINGER_OPEN)
        stuck = dict(extended, fingers_open=True, fingers_closed=False, ball_present=True)
        t = 1.
        while f.state == 'DEPLOY_BALL' and t < 40.:
            t += .5
            f.step(view(t, base, depth=depth, manipulator=stuck))
        self.assertEqual(f.state, 'RECOVER_CLAW')                 # never claims a drop without feedback
        f2 = self.fsm()
        self.place_over_drum(f2, 'DEPLOY_BALL')
        f2.step(view(1., base, depth=depth, manipulator=extended))
        released = dict(extended, fingers_open=True, fingers_closed=False, ball_present=False)
        f2.step(view(1.5, base, depth=depth, manipulator=released))
        self.assertEqual(f2.state, 'CONFIRM_DROP')

    def test_magnet_releases_only_after_fingers_open(self):
        f = MissionFSM('full_tasks', HYBRID_ARENA)
        target, depth, base = self.place_over_drum(f, 'DEPLOY_BALL')
        q = f._drop_extension(view(0., base, depth=depth))
        extended = dict(HOLDING, extension=q)
        intent = f.step(view(1., base, depth=depth, manipulator=extended))
        self.assertEqual(intent.manipulator['finger'], FINGER_OPEN)
        self.assertTrue(f.magnet_enabled)
        opened = dict(extended, fingers_open=True, fingers_closed=False)
        f.step(view(1.5, base, depth=depth, manipulator=opened))
        self.assertFalse(f.magnet_enabled)
        self.assertEqual(f.state, 'DEPLOY_BALL')
        f.step(view(1.6, base, depth=depth, manipulator=dict(opened, ball_present=False)))
        self.assertEqual(f.state, 'CONFIRM_DROP')
        self.assertFalse(f.magnet_enabled)

    def test_magnet_picks_up_only_after_zone_exit_and_lifts_with_open_fingers(self):
        f = MissionFSM('full_tasks', HYBRID_ARENA)
        target, depth, base = self.place_over_drum(f, 'GRASP')
        grasp_depth = f._grasp_depth()
        opened = dict(HOLDING, extension=0., fingers_closed=False, fingers_open=True, ball_present=False)
        f.step(view(1., base, depth=grasp_depth, manipulator=opened))
        self.assertEqual(f.state, 'RECOVER_CLAW')
        self.assertFalse(f.magnet_enabled)
        f.task['zone_exit'] = {'t': 2.}
        f.task['acquisition'] = 'deposited'
        self.place_over_drum(f, 'GRASP')
        f.step(view(2., base, depth=grasp_depth, manipulator=opened))
        lowered = dict(opened, extension=f._grasp_extension(view(2., base, depth=grasp_depth)))
        f.step(view(2.2, base, depth=grasp_depth, manipulator=lowered))
        self.assertFalse(f.magnet_enabled)
        f.step(view(2.4, base, depth=grasp_depth, manipulator=lowered))
        self.assertTrue(f.magnet_enabled)
        self.assertEqual(f.state, 'GRASP')
        held = dict(lowered, ball_present=True)
        f.step(view(2.6, base, depth=grasp_depth, manipulator=held))
        self.assertEqual(f.state, 'VERIFY_POSSESSION')
        intent = f.step(view(2.7, base, depth=grasp_depth, manipulator=held))
        self.assertEqual(intent.manipulator['finger'], FINGER_OPEN)
        self.assertLess(intent.manipulator['extension'], lowered['extension'])
        self.assertTrue(f.magnet_enabled)

    def test_wall_ball_uses_folded_magnet_and_clears_rim_before_transit(self):
        f = MissionFSM('full_tasks', HYBRID_ARENA)
        _, depth, _ = self.place_over_drum(f, 'ALIGN_GRASP')
        f.task['zone_exit'] = {'t': 0.}
        f.task['acquisition'] = 'deposited'
        f.magnet_enabled = False
        rim = f.drum['rim_z']
        tool = f.drum['xy'] + [FOLDED_TOOL_RADIUS, 0.]
        base = base_xy_for_tool(tool, 0.)
        empty = dict(HOLDING, ball_present=False)
        opened = dict(empty, fingers_closed=False, fingers_open=True)

        def frame(t, current_depth, manipulator):
            camera = np.array([0., 0., -.15])
            position = np.array([f.drum['xy'][0] + .267 - base[0], 0., rim - .27 + current_depth])
            if current_depth > depth:
                position = camera + .96 * (position - camera)  # size range biased at grasp depth
            ball = {'label': 'payload_ball', 'context': 'drum', 'camera': 'down', 'stamp': t,
                    'base': position.tolist(), 'camera_base': camera.tolist(),
                    'xy': (base + position[:2]).tolist(), 'z': position[2] - current_depth}
            relative = [self.overhead(f, f.drum['xy'] - base, t, current_depth)] if current_depth == depth else []
            return view(t, base, depth=current_depth, relative=relative, balls_base=[ball], balls=[ball],
                        manipulator=manipulator)

        for t in (1., 1.4, 1.8, 2.2):
            intent = f.step(frame(t, depth, opened))
        self.assertEqual(f.state, 'ALIGN_GRASP')
        self.assertEqual(intent.manipulator['finger'], FINGER_CLOSED)
        np.testing.assert_allclose(intent.tool_error_body, np.zeros(2), atol=1e-9)
        for t in (2.6, 3., 3.4, 3.8):
            f.step(frame(t, depth, empty))
        self.assertEqual(f.state, 'GRASP')
        grasp_depth = f._grasp_depth()
        intent = f.step(frame(4., grasp_depth, empty))
        np.testing.assert_allclose(intent.tool_error_body, np.zeros(2), atol=1e-9)
        intent = f.step(frame(4.4, grasp_depth, empty))
        q = intent.manipulator['extension']
        face_z = -grasp_depth + CLAW_AXIS[2] + MAGNET_FACE_IN_STAGE_Z - q
        self.assertAlmostEqual(face_z - (rim - .27 + BALL_RADIUS), .010)
        lowered = dict(empty, extension=q)
        f.step(frame(4.8, grasp_depth, lowered))
        f.step(frame(5., grasp_depth, lowered))
        self.assertTrue(f.magnet_enabled)
        f.step(frame(5.2, grasp_depth, dict(lowered, ball_present=True)))
        self.assertEqual(f.state, 'VERIFY_POSSESSION')
        held = dict(lowered, ball_present=True, extension=.1, visual_possession=True)
        for t in np.arange(5.4, 7.1, .1):
            f.step(frame(t, grasp_depth, held))
        still_below_rim = dict(held, extension=0.)
        intent = f.step(frame(7.2, grasp_depth, still_below_rim))
        self.assertEqual(f.state, 'VERIFY_POSSESSION')
        self.assertEqual(intent.manipulator['extension'], 0.)
        self.assertEqual(intent.manipulator['finger'], FINGER_CLOSED)
        np.testing.assert_array_equal(intent.tool_error_body, np.zeros(2))
        f.step(frame(7.4, depth, still_below_rim))
        self.assertEqual(f.state, 'FLARES')
        self.assertTrue(f.task['reacquisition'].startswith('holding'))

    def test_obstructed_drop_is_stowed_realigned_and_retried_a_bounded_number_of_times(self):
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'DEPLOY_BALL')
        stalled = dict(HOLDING, extension=.2, stalled=True, state='FAULT')
        stowed = dict(HOLDING, extension=0.)
        t = 1.
        for attempt in range(MAX_RETRIES['DEPLOY_BALL']):
            f.step(view(t, base, depth=depth, manipulator=stalled))
            self.assertEqual(f.state, 'RECOVER_CLAW')                   # stow first: no lateral motion
            intent = f.step(view(t + .5, base, depth=depth, manipulator=dict(stalled, extension=.1, stalled=False)))
            self.assertEqual(intent.manipulator['extension'], 0.)
            np.testing.assert_allclose(intent.goal, base)
            f.step(view(t + 1., base, depth=depth, manipulator=stowed))
            self.assertEqual(f.state, 'ALIGN_DROP')                     # then re-align and try again
            self.assertIn('retrying the drop', f.log[-1]['reason'])
            f.state, f.entered = 'DEPLOY_BALL', t + 2.
            t += 3.
        f.step(view(t, base, depth=depth, manipulator=stalled))        # one more than allowed
        self.assertEqual(f.state, 'RECOVER_CLAW')
        self.assertEqual(f.task['acquisition'], 'failed: extension obstructed')
        f.step(view(t + 1., base, depth=depth, manipulator=stowed))
        self.assertEqual(f.state, 'FLARES')
        g = self.fsm()                                                  # ball lost while stowing: no retry
        self.place_over_drum(g, 'DEPLOY_BALL')
        g.step(view(1., base, depth=depth, manipulator=stalled))
        g.step(view(2., base, depth=depth, manipulator=dict(stowed, ball_present=False)))
        self.assertEqual(g.state, 'FLARES')
        self.assertIn('ball no longer in the claw', g.task['acquisition'])
        h = self.fsm()                                                  # recovery timed out: the retry target is dropped
        self.place_over_drum(h, 'DEPLOY_BALL')
        h.step(view(1., base, depth=depth, manipulator=stalled))
        h.step(view(1. + SPECS['RECOVER_CLAW'][0] + 1., base, depth=depth, manipulator=dict(stalled, extension=.02)))
        self.assertEqual(h.state, 'FLARES')
        self.assertNotIn('claw_recovery_next', h.memory)

    def test_jammed_claw_rises_clear_of_the_drum_and_backs_off_before_the_next_task(self):
        # Mission run int24: the stage locked at 0.40 m inside the drum and the vehicle stayed
        # over the drum for the rest of the run (every lateral motion blocked by the lowered claw).
        from auv_autonomy.mission_fsm import CLAW_JAM_TIME, STOWED_LOWEST_Z
        # SAUVC 2027 pool: drums (0.30 m deep) stand on the 2.0 m floor -> rim 1.70 m deep.
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'RECOVER_CLAW', rim=-1.70)
        jammed = dict(HOLDING, extension=.40, stalled=True, state='FAULT')
        t = .2
        while t < CLAW_JAM_TIME - .3:                                   # not yet declared jammed: hold
            intent = f.step(view(t, base, depth=depth, manipulator=jammed))
            self.assertAlmostEqual(intent.depth, depth)
            self.assertEqual(intent.hold_reason, 'stowing claw')
            t += .5
        retracting = 0.4
        g = self.fsm()                                                  # a slow but moving stage is not jammed
        self.place_over_drum(g, 'RECOVER_CLAW', rim=-1.70)
        for k in range(12):
            retracting -= .01
            intent = g.step(view(.5 * k, base, depth=depth, manipulator=dict(jammed, extension=retracting)))
            self.assertAlmostEqual(intent.depth, depth)
        t = CLAW_JAM_TIME + .5
        intent = f.step(view(t, base, depth=depth, manipulator=jammed))
        lift = f._drum_depth(f.drum['rim_z'], extra=.40)
        self.assertLess(lift, depth - .2)                               # pure heave first
        self.assertAlmostEqual(intent.depth, lift)
        np.testing.assert_allclose(intent.goal, base)
        self.assertIn('rising clear of the drum', intent.hold_reason)
        self.assertGreater(-lift + STOWED_LOWEST_Z - .40, f.drum['rim_z'])   # jammed claw above the rim
        self.assertIn('claw jammed', f.task['acquisition'])
        self.assertIn('claw jammed', f.task['reacquisition'])
        intent = f.step(view(t + 3., base, depth=lift, manipulator=jammed))
        self.assertTrue(intent.direct)
        self.assertAlmostEqual(intent.depth, lift)                      # backs off at the lifted depth
        self.assertLess(intent.goal[0], f.drum['xy'][0] - .8)           # along the approach direction (yaw 0)
        self.assertIn('backing off', intent.hold_reason)
        self.assertEqual([p['kind'] for p in intent.permissions], ['tool_in_drum'])
        f.step(view(t + 8., (f.drum['xy'][0] - .9, f.drum['xy'][1]), depth=lift, manipulator=jammed))
        self.assertEqual(f.state, 'FLARES')
        self.assertIn('claw jammed at 0.40 m', f.log[-1]['reason'])
        h = self.fsm()                                                  # rim too high to clear: never drag sideways
        self.place_over_drum(h, 'RECOVER_CLAW')
        h.drum['rim_z'] = -.75
        for k in range(12):
            intent = h.step(view(.5 * k, base, depth=.25, manipulator=jammed))
        self.assertEqual(h.state, 'RECOVER_CLAW')
        np.testing.assert_allclose(intent.goal, base)
        self.assertIn('cannot rise clear of the drum rim', intent.hold_reason)

    def test_implausible_drum_tracks_are_ignored_and_measured_rim_is_kept(self):
        f = self.fsm()
        ghost_deep = drum('blue_drum', (19.0, 0.0), 70, rim=-3.4)          # lane-line ghost below the floor
        ghost_far = drum('blue_drum', (13.9, 3.8), 38)                     # outside the target-zone prior
        real = drum('red_drum', (21.5, -1.0), 42)
        self.assertEqual([d.track_id for d in f._drum_candidates(view(1., targets=[ghost_deep, ghost_far, real]))], [42])
        f._remember_drum(real, 'test')
        f.drum['rim_z'], f.drum['rim_measured'] = -.94, True
        corrupted = drum('red_drum', (21.55, -.98), 42, rim=-1.27)        # bad overhead fit fused into the track
        f._refresh_drum(view(2., targets=[corrupted]))
        self.assertAlmostEqual(f.drum['rim_z'], -.94)                      # overflight height not lowered
        agreeing = drum('red_drum', (21.55, -.98), 42, rim=-.97)
        f._refresh_drum(view(3., targets=[agreeing]))
        self.assertAlmostEqual(f.drum['rim_z'], -.97)

    def test_claw_lowered_into_drum_holds_still_instead_of_chasing_odometry(self):
        # With the claw extended into the drum, a position-estimate correction must not
        # drag the vehicle: the intent is a relative hold (zero tool error) when no fresh
        # rim/ball fix exists, and the permission covers the drum by centre + rim height.
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'DEPLOY_BALL')
        q = f._drop_extension(view(0., base, depth=depth))
        extended = dict(HOLDING, extension=q)
        shifted = np.asarray(base) + [.35, -.2]                          # odometry jumped 40 cm
        intent = f.step(view(1., shifted, depth=depth, manipulator=extended))
        self.assertEqual(intent.motion, 'manipulation')
        np.testing.assert_allclose(intent.tool_error_body, [0., 0.])
        permission = intent.permissions[0]
        self.assertEqual(permission['kind'], 'tool_in_drum')
        self.assertIn('centre', permission)
        self.assertIn('rim_z', permission)

    def test_deposit_is_claimed_only_when_the_ball_is_seen_inside_the_drum(self):
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'CONFIRM_DROP')
        opened = dict(HOLDING, fingers_open=True, fingers_closed=False, ball_present=False)
        f.step(view(13., base, depth=depth, manipulator=opened, balls=[]))
        self.assertEqual(f.state, 'RETRACT_AFTER_DROP')
        self.assertIn('NOT visually confirmed', f.task['acquisition'])
        g = self.fsm()
        self.place_over_drum(g, 'CONFIRM_DROP')
        ball = {'label': 'payload_ball', 'context': 'drum', 'xy': [21.95, -1.02], 'z': -1.20, 'stamp': 1., 'colour': ''}
        for t in (1., 1.2, 1.4):
            ball['stamp'] = t
            g.step(view(t, base, depth=depth, manipulator=opened, balls=[dict(ball)]))
        self.assertTrue(g.task['acquisition'].startswith('deposited'))

    # ── zone departure / reacquisition ───────────────────────────────
    def test_zone_exit_requires_the_whole_inflated_footprint_outside(self):
        f = self.fsm()
        f.state, f.entered = 'LEAVE_ZONE', 0.
        f._remember_drum(drum('red_drum', (21.9, -1.), 2), 'test')
        drums = self.drums(0.)
        f.step(view(1., (20.6, -1.), targets=drums))           # hull still over the mat edge
        self.assertEqual(f.state, 'LEAVE_ZONE')
        for t in range(2, 9):
            f.step(view(float(t), (18.9, -1.), targets=drums))
        self.assertEqual(f.state, 'RETURN_TO_DRUM')
        self.assertIn('margin_m', f.task['zone_exit'])

    def test_zone_exit_point_avoids_a_flare_standing_next_to_the_mat(self):
        drums = self.drums(0.)
        free = self.fsm()
        free.state, free.entered = 'LEAVE_ZONE', 0.
        free._remember_drum(drum('red_drum', (21.9, -1.), 2), 'test')
        intent = free.step(view(1., (21.9, -1.), targets=drums))
        default_goal = np.asarray(intent.goal, float)
        self.assertLess(default_goal[0], 21.7 - 1.)                # beyond the mat edge, toward the flares
        self.assertAlmostEqual(default_goal[1], -1., delta=.31)    # abreast of the vehicle
        flare = Target('yellow_flare', [default_goal[0] - .1, default_goal[1] + .5, -.9], np.eye(3) * .1 ** 2, 0.,
                       radius=.008, height=.8, track_id=35, hits=40)
        f = self.fsm()
        f.state, f.entered = 'LEAVE_ZONE', 0.
        f._remember_drum(drum('red_drum', (21.9, -1.), 2), 'test')
        intent = f.step(view(1., (21.9, -1.), targets=drums + [flare]))
        goal = np.asarray(intent.goal, float)
        self.assertTrue(f._local()['exit_choice']['clear'])
        self.assertGreater(np.linalg.norm(goal - flare.position[:2]) - flare.radius, math.hypot(.3, .2) + .2 + .35)
        self.assertLess(goal[0], 21.7 - 1.)                        # still on the forward side
        self.assertLess(np.linalg.norm(goal - default_goal), 2.)

    def test_zone_exit_point_falls_back_when_no_point_is_clear(self):
        f = self.fsm()
        f.state, f.entered = 'LEAVE_ZONE', 0.
        f._remember_drum(drum('red_drum', (21.9, -1.), 2), 'test')
        # a wall of uncertain flare tracks along both mat edges: nothing is clear
        flares = [Target('flare', [x, y, -.9], np.eye(3) * .3 ** 2, 0., radius=.008, height=.8, track_id=100 + k, hits=9)
                  for k, (x, y) in enumerate((x, y) for x in (18.0, 25.4) for y in np.arange(-6., 6.1, .6))]
        intent = f.step(view(1., (21.9, -1.), targets=self.drums(0.) + flares))
        self.assertFalse(f._local()['exit_choice']['clear'])
        self.assertLess(intent.goal[0], 21.7 - 1.)                  # the abreast point on the forward side

    def test_grasp_palm_height_follows_the_depth_and_waits_for_the_fingers(self):
        """Mission run int21 (low-cost suite): the extension was fixed when lowering began, the
        vehicle then sank 2 cm, the closing finger tips met the drum floor and the cage was
        judged 'blocked' after a fixed 1.6 s - 0.05 s before the fingers reported closed -
        three times. Now: the palm keeps its height above the floor while lowering, the cage is
        judged when the claw stops moving (<= GRASP_CLOSE_MAX), a blocked closure raises the palm."""
        from auv_autonomy.mission_fsm import GRASP_CLOSE_MAX, GRASP_RAISE_STEP
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'GRASP')
        f.drum['ball_xy'] = f.drum['xy'].copy()
        grasp_depth = f._grasp_depth()
        open_claw = dict(HOLDING, extension=0., fingers_closed=False, fingers_open=True, ball_present=False, state='IDLE')
        f.step(view(1., base, depth=grasp_depth, manipulator=open_claw))      # descend -> lower
        f.step(view(1.2, base, depth=grasp_depth, manipulator=open_claw))
        q_at_depth = f._local()['q']
        f.step(view(1.4, base, depth=grasp_depth + .02, manipulator=open_claw))   # vehicle sinks 2 cm
        self.assertAlmostEqual(f._local()['q'], q_at_depth - .02, delta=.002)      # palm height kept
        q = f._local()['q']
        lowered = dict(HOLDING, extension=q, fingers_closed=False, fingers_open=True, ball_present=True, state='IDLE')
        f.step(view(2., base, depth=grasp_depth + .02, manipulator=lowered))       # -> close
        moving = dict(lowered, fingers_open=False, state='MOVING')
        for t in np.arange(2.2, 4.4, .2):                                          # fingers still travelling
            f.step(view(t, base, depth=grasp_depth + .02, manipulator=moving))
        self.assertEqual(f.state, 'GRASP')                                         # no verdict while moving
        closed = dict(lowered, fingers_closed=True, fingers_open=False, state='HOLDING_BALL')
        f.step(view(4.4, base, depth=grasp_depth + .02, manipulator=closed))
        self.assertEqual(f.state, 'VERIFY_POSSESSION')
        # blocked for good: verdict at GRASP_CLOSE_MAX, palm raised for the next attempt
        g = self.fsm()
        self.place_over_drum(g, "GRASP")
        g.drum['ball_xy'] = g.drum['xy'].copy()
        g.step(view(1., base, depth=grasp_depth, manipulator=open_claw))
        g.step(view(1.2, base, depth=grasp_depth, manipulator=open_claw))
        q0 = g._local()['q']
        g.step(view(1.4, base, depth=grasp_depth, manipulator=dict(lowered, extension=q0)))
        t = 1.6
        while g.state == 'GRASP' and t < 1.4 + GRASP_CLOSE_MAX + 1.:
            g.step(view(t, base, depth=grasp_depth, manipulator=dict(moving, extension=q0)))
            t += .2
        self.assertEqual(g.state, 'ALIGN_GRASP')
        self.assertGreater(t, 1.4 + GRASP_CLOSE_MAX - .3)
        g.state, g.entered = 'GRASP', t
        g.step(view(t + .2, base, depth=grasp_depth, manipulator=open_claw))
        g.step(view(t + .4, base, depth=grasp_depth, manipulator=open_claw))
        self.assertAlmostEqual(g._local()['q'], q0 - GRASP_RAISE_STEP, delta=.002)

    def test_floor_prior_is_not_taken_as_the_drum_inner_floor(self):
        f = self.fsm()
        self.place_over_drum(f, 'GRASP')
        rim = f.drum['rim_z']
        depth = .70
        pool_floor_altitude = (-depth + DOWN_CAMERA_Z) - (rim - .30)   # down camera to the pool floor under the drum
        a = f._grasp_extension(view(1., depth=depth, altitude=pool_floor_altitude))
        g = MissionFSM('full_tasks', dict(V3_ARENA, altitude_measures_drum_floor=False))
        g.drum = dict(f.drum)
        b = g._grasp_extension(view(1., depth=depth, altitude=pool_floor_altitude))
        self.assertAlmostEqual(a - b, .01, delta=.001)          # the prior would put the palm 1 cm lower

    def test_grasp_requires_closed_cage_and_presence_with_bounded_retries(self):
        f = self.fsm()
        target, depth, base = self.place_over_drum(f, 'GRASP')
        f.drum['ball_xy'] = f.drum['xy'].copy()
        grasp_depth = f._grasp_depth()
        self.assertGreater(grasp_depth, depth)                  # sinks below the alignment height first
        t = 1.
        for attempt in range(MAX_RETRIES['GRASP'] + 1):
            while f.state == 'GRASP' and t < 400.:
                q = f._local().get('q', 0.)
                self.assertLess(q, .40)                         # always inside the stage travel
                lowered = dict(HOLDING, extension=q, fingers_closed=True, ball_present=False, state='EMPTY')
                f.step(view(t, base, depth=grasp_depth, manipulator=lowered))
                t += .2
            if f.state == 'ALIGN_GRASP':
                f.state, f.entered = 'GRASP', t
        self.assertEqual(f.state, 'RECOVER_CLAW')
        self.assertIn('failed', f.task['reacquisition'])

    def test_retention_monitor_starts_recovery_when_the_ball_is_lost(self):
        f = self.fsm()
        f.task['reacquisition'] = 'holding (presence switch)'
        f.state, f.entered = 'FLARE_SEARCH', 0.
        f.flare_plan, f.flare_index = ['red_flare'], 0
        lost = dict(HOLDING, ball_present=False)
        for t in np.arange(1., 3.5, .2):
            f.step(view(t, (15., 0.), manipulator=lost))
        self.assertEqual(f.state, 'RECOVER_LOST_BALL')

    # ── flares ───────────────────────────────────────────────────────
    def test_flare_plan_follows_received_order_or_declares_no_bonus(self):
        f = self.fsm()
        f.state = 'FLARES'
        f.step(view(1., flare_order=['blue_flare', 'red_flare', 'yellow_flare']))
        self.assertEqual(f.flare_plan, ['blue_flare', 'red_flare', 'yellow_flare'])
        self.assertEqual(f.task['order_received'], 'B-R-Y')
        g = self.fsm()
        g.state = 'FLARES'
        g.step(view(1.))
        self.assertEqual(g.state, 'LISTEN_ORDER')                 # no order yet: listen for the green light first
        g.memory['listened'] = True                               # listened without a decoded frame
        g.state = 'FLARES'
        g.step(view(2.))
        self.assertIsNone(g.task['order_received'])
        self.assertTrue(any('ordered bonus impossible' in e.get('event', '') for e in g.events))

    def test_flare_search_covers_the_full_pool_width_and_turns_at_viewpoints(self):
        f = self.fsm()
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.state, f.entered = 'FLARE_SEARCH', 0.
        position, t, visited, yaws = np.array([16., 0.]), 0., [], []
        while t < 150. and f.state == 'FLARE_SEARCH':
            intent = f.step(view(t, position))
            goal = np.asarray(intent.goal, float)
            if np.linalg.norm(goal - position) > .3:
                position = goal.copy()                    # idealized transit to the viewpoint
                visited.append(goal.copy())
            else:
                yaws.append(intent.yaw)
            t += .5
        ys = [g[1] for g in visited]
        self.assertGreaterEqual(max(ys) - min(ys), 10.)    # the rulebook allows flares anywhere in the arena
        self.assertGreater(np.ptp(np.unwrap(yaws[:20])), 2.)  # turns in place at a viewpoint

    def test_flare_search_first_passes_along_the_band_nose_first(self):
        f = self.fsm(arena=dict(V3_ARENA, flare_band_x=[13.4, 18.3], flare_band_y=[-15.8, 11.8]))
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.state, f.entered = 'FLARE_SEARCH', 0.
        intent = f.step(view(1., (21., 6.)))
        np.testing.assert_allclose(intent.goal, [15.85, 11.])                 # nearer band end first, on the centre line
        self.assertAlmostEqual(intent.yaw, math.atan2(5., -5.15), places=6)   # facing the travel direction
        intent = f.step(view(2., (15.85, 10.8)))
        intent = f.step(view(3., (15.85, 10.8)))
        np.testing.assert_allclose(intent.goal, [15.85, -15.])               # then the whole band to the far end
        self.assertAlmostEqual(intent.yaw, -math.pi / 2, places=6)

    def test_uncoloured_flare_is_identified_by_its_golf_ball_before_approach(self):
        generic = Target('flare', [16., 2., -1.0], np.eye(3) * .05 ** 2, 0., radius=.075, height=.84, track_id=61, hits=20)
        f = self.fsm()
        f.flare_plan, f.flare_index = ['yellow_flare', 'red_flare'], 0
        f.state, f.entered = 'FLARE_SEARCH', 0.
        intent = f.step(view(1., (12., 0.), targets=[generic]))
        self.assertEqual(f.state, 'FLARE_SEARCH')
        self.assertLess(np.linalg.norm(np.asarray(intent.goal) - [16., 2.]), 1.4)     # goes to look at it
        near = np.array([16., 2.]) - np.array([4., 2.]) / np.linalg.norm([4., 2.]) * 1.3
        red_ball = {'label': 'golf_ball', 'colour': 'red', 'xy': [16.02, 2.01], 'z': -.6, 'stamp': 2.}
        f.step(view(2., tuple(near), targets=[generic], balls=[red_ball]))
        self.assertEqual(f.state, 'FLARE_SEARCH')                  # a red flare, not the yellow one
        self.assertIn('red', f.memory['flare_identified'])
        f.flare_index = 1                                          # later, searching for red
        f.step(view(30., (14., -3.), targets=[generic]))
        self.assertEqual(f.state, 'FLARE_APPROACH')
        np.testing.assert_allclose(f.memory['flare_xy'], [16., 2.])
        g = self.fsm()
        g.flare_plan, g.flare_index = ['yellow_flare'], 0
        g.state, g.entered = 'FLARE_SEARCH', 0.
        g.step(view(1., (12., 0.), targets=[generic]))
        yellow_ball = dict(red_ball, colour='yellow')
        g.step(view(2., tuple(near), targets=[generic], balls=[yellow_ball]))
        self.assertEqual(g.state, 'FLARE_APPROACH')

    def test_flare_track_of_another_colour_is_checked_as_a_candidate(self):
        # Regression (mission run int15): membership test on Target objects compared numpy
        # arrays and crashed the planner. A 'blue' track may be a misread red rod.
        blue = Target('blue_flare', [16., 2., -1.0], np.eye(3) * .05 ** 2, 0., radius=.008, height=.8, track_id=8, hits=20)
        yellow = Target('yellow_flare', [14., -2., -1.0], np.eye(3) * .05 ** 2, 0., radius=.008, height=.8, track_id=9, hits=20)
        f = self.fsm()
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.state, f.entered = 'FLARE_SEARCH', 0.
        f.step(view(1., (12., 0.), targets=[blue, yellow]))
        self.assertEqual(f.state, 'FLARE_SEARCH')
        self.assertNotIn('candidate', f._local())                 # other colours only after one coverage tour
        local = f._local()
        local['pass_i'] = len(local['pass'])                      # the coverage pass along the band is complete
        intent = f.step(view(2., (12., 0.), targets=[blue, yellow]))
        self.assertEqual(f.state, 'FLARE_SEARCH')
        self.assertLess(np.linalg.norm(np.asarray(intent.goal) - [14., -2.]), 1.4)   # nearest candidate first
        self.assertIn(yellow, view(0., targets=[yellow]).targets)                    # identity membership works

    def test_flare_search_skips_ghosts_known_rods_and_far_candidates(self):
        def track(label, xy, sigma, tid):
            return Target(label, [xy[0], xy[1], -1.0], np.eye(3) * sigma ** 2, 0., radius=.008, height=.8,
                          track_id=tid, hits=20)
        ghost = track('flare', (14.5, -1.7), .8, 57)              # far-range ghost, drifting, sigma 0.8 m
        knocked = track('flare', (17.9, 0.0), .1, 83)             # the yellow flare already dealt with
        blue = track('blue_flare', (15.5, 3.1), .1, 10)
        blue_rod = track('flare', (15.48, 3.13), .2, 97)          # uncoloured track of the same blue rod
        far = track('flare', (16.5, -5.9), .3, 65)                # real candidate, but 7 m away
        f = self.fsm()
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.memory['flare_done_xy'] = [np.array([17.87, .05])]
        f.state, f.entered = 'FLARE_SEARCH', 0.
        targets = [ghost, knocked, blue, blue_rod, far]
        intent = f.step(view(1., (17., 1.2), targets=targets))
        self.assertNotIn('candidate', f._local())                  # nothing worth a detour yet: coverage tour
        # closer to the real candidate it is verified
        intent = f.step(view(2., (16., -2.5), targets=targets))
        self.assertIn('candidate', f._local())
        np.testing.assert_allclose(f._local()['candidate'], [16.5, -5.9])

    def test_flare_success_requires_the_golf_ball_to_disappear_from_the_top(self):
        # Distances below are camera-to-rod ranges with the front camera 0.18 m ahead of the
        # hull centre (front_camera_x); the Octagon dome camera (0.295 m) shifts them only.
        arena = dict(V3_ARENA, front_camera_x=.18)
        f = self.fsm(arena=arena)
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.memory.update({'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.55, 'flare_dir': np.array([1., 0.])})
        f.state, f.entered = 'FLARE_CONFIRM', 0.
        ball = {'label': 'golf_ball', 'context': 'flare_top', 'xy': [15., 0.], 'z': -.55, 'colour': 'red'}
        for t in np.arange(1., 2.5, .2):
            f.step(view(t, (14.2, 0.), balls=[dict(ball, stamp=t)]))
        self.assertEqual(f.state, 'FLARE_APPROACH')                # retry, not success
        base = {'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.55, 'flare_dir': np.array([1., 0.]),
                'flare_reach': -.2}                        # the stroke passed the rod axis
        g = self.fsm(arena=arena)
        g.flare_plan, g.flare_index = ['red_flare'], 0
        g.memory.update(base, golf_seen_stamps={.1, .3, .5, .7})        # seen on top before the bump
        g.state, g.entered = 'FLARE_CONFIRM', 0.
        for t in np.arange(1., 2.6, .2):
            g.step(view(t, (14.55, 0.), balls=[]))         # camera 0.27 m from the rod: ball out of view
        self.assertEqual(g.state, 'FLARE_CONFIRM')         # not seeing it there is no evidence
        for t in np.arange(2.6, 5.0, .2):
            g.step(view(t, (14.2, 0.), balls=[]))          # backed off to 0.62 m: ball would be visible
        self.assertEqual(g.state, 'FLARE_RETREAT')
        self.assertEqual(g.memory['flare_result'], 'golf ball no longer observed on flare top')
        h = self.fsm(arena=arena)
        h.flare_plan, h.flare_index = ['red_flare'], 0
        h.memory.update(base)                              # golf ball never seen on this flare
        h.state, h.entered = 'FLARE_CONFIRM', 0.
        for t in np.arange(1., 4.0, .2):
            h.step(view(t, (14.2, 0.), balls=[]))
        self.assertEqual(h.state, 'FLARE_RETREAT')
        self.assertIn('unverified', h.memory['flare_result'])
        # A stroke that ended 0.49 m short of the rod cannot have knocked the ball off.
        k = self.fsm(arena=arena)
        k.flare_plan, k.flare_index = ['red_flare'], 0
        k.memory.update(base, golf_seen_stamps={.1, .3, .5, .7}, flare_reach=.49)
        k.state, k.entered = 'FLARE_CONFIRM', 0.
        for t in np.arange(1., 4.0, .2):
            k.step(view(t, (14.2, 0.), balls=[]))
        self.assertEqual(k.state, 'FLARE_RETREAT')
        self.assertIn('unverified', k.memory['flare_result'])

    def _int20_stroke(self, with_rod_track):
        """Mission run int20 (seed 1): the yellow flare was located from ONE golf-ball
        sighting ranged 30 % short, i.e. 0.6 m before the real rod. The stroke ended short
        of the rod while the ball stayed in view straight ahead, but at a range that did not
        match the estimate - and FLARE_CONFIRM declared it dislodged (referee: flares 0)."""
        rod = Target('flare', [15.6, 0., -.95], np.eye(3) * .05 ** 2, 0., radius=.008, height=.8, track_id=29, hits=180)
        f = self.fsm()
        f.flare_plan, f.flare_index = ['yellow_flare'], 0
        start = 15. - HULL_LENGTH / 2 - .65
        f.memory.update({'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.57, 'flare_dir': np.array([1., 0.]),
                         'bump_start': np.array([start, 0.]), 'golf_seen_stamps': {.1, .3, .5, .7},
                         'flare_reach': float('inf'), 'flare_stalled': False})
        f.state, f.entered = 'FLARE_BUMP', 0.
        targets = [rod] if with_rod_track else []

        def sighting(t, x):
            camera = np.array([x + .18, 0., -.53])
            true_ball = np.array([15.6, 0., -.53])
            seen = camera + (true_ball - camera) * 1.1          # size-based range 10 % long
            return {'label': 'golf_ball', 'colour': 'unknown', 'stamp': t, 'camera_xyz': camera.tolist(),
                    'xy': seen[:2].tolist(), 'z': float(seen[2])}
        t, x = 1., start
        while f.state == 'FLARE_BUMP' and t < 30.:
            f.step(view(t, (x, 0.), depth=.53, targets=targets, balls=[sighting(t, x)], velocity=np.array([.08, 0.])))
            t, x = t + .2, x + .016
        self.assertEqual(f.state, 'FLARE_CONFIRM')
        self.assertLess(f.memory['flare_reach'], -.2)          # the stroke passed the ESTIMATED axis
        while f.state == 'FLARE_CONFIRM' and t < 50.:
            x = max(x - .02, 15. - HULL_LENGTH / 2 - .9)
            f.step(view(t, (x, 0.), depth=.53, targets=targets, balls=[sighting(t, x)]))
            t += .2
        return f

    def test_ball_still_on_the_flare_bearing_is_never_claimed_dislodged(self):
        f = self._int20_stroke(with_rod_track=True)
        self.assertEqual(f.state, 'FLARE_APPROACH')            # bump again, at the re-located flare
        self.assertFalse(any('completed' in r['result'] for r in f.task['flares']))
        np.testing.assert_allclose(f.memory['flare_xy'], [15.6, 0.], atol=1e-6)   # the mapped rod
        self.assertEqual(f.memory['flare_track_id'], 29)
        self.assertNotIn('flare_dir', f.memory)
        g = self._int20_stroke(with_rod_track=False)           # no rod track: median of the sightings
        self.assertEqual(g.state, 'FLARE_APPROACH')
        self.assertGreater(g.memory['flare_xy'][0], 15.4)

    def test_ball_lost_during_the_stroke_needs_the_hull_at_the_rod(self):
        # Front camera 0.125 m behind the hull front (front_camera_x), as on the v3 hull: with the
        # Octagon dome camera AT the front the top is out of view (< 0.6 m) before contact, and
        # the stroke ends by reach / stall instead (FLARE_CONFIRM checks from the standoff).
        camera_x = HULL_LENGTH / 2 - .125
        f = self.fsm(arena=dict(V3_ARENA, front_camera_x=camera_x))
        f.flare_plan, f.flare_index = ['red_flare'], 0
        start = 15. - HULL_LENGTH / 2 - .65 - .14             # 'aligned' allows starting 0.15 m short
        f.memory.update({'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.55, 'flare_dir': np.array([1., 0.]),
                         'bump_start': np.array([start, 0.]), 'flare_reach': float('inf'), 'flare_stalled': False})
        f.state, f.entered = 'FLARE_BUMP', 0.
        camera = [start + camera_x, 0., -.51]
        on_top = {'label': 'golf_ball', 'colour': 'red', 'camera_xyz': camera, 'xy': [15., 0.], 'z': -.55}
        f.step(view(1., (start, 0.), depth=.51, balls=[dict(on_top, stamp=1.)]))
        x = start + .305                                       # front 0.49 m from the rod: no contact yet,
        for t in np.arange(1.2, 4.5, .2):                      # top still viewable (0.61 m from the camera)
            f.step(view(t, (x, 0.), depth=.51, balls=[], velocity=np.array([.05, 0.])))
        self.assertEqual(f.state, 'FLARE_BUMP')                # ball "missing" but the hull is not there
        x = 15. - HULL_LENGTH / 2 - .1                         # front 0.10 m from the rod axis
        for t in np.arange(4.5, 7., .2):
            f.step(view(t, (x, 0.), depth=.51, balls=[], velocity=np.array([.05, 0.])))
        self.assertEqual(f.state, 'FLARE_CONFIRM')

    def test_ball_of_the_flare_colour_beside_the_expected_top_corrects_the_bearing(self):
        """Mission run int20, blue flare: the rod track was 0.24 m off sideways; the blue golf
        ball was seen at the standoff in every frame, 0.21 m from the expected top (outside
        the 0.12 m ray match), and the flare was skipped. The ball's bearing now moves the
        flare onto its ray (range kept) and the bump proceeds."""
        track = Target('blue_flare', [15.11, 5.14, -.95], np.eye(3) * .1 ** 2, 0., radius=.008, height=.8,
                       track_id=72, hits=34)
        direction = np.array([math.cos(1.333), math.sin(1.333)])
        f = self.fsm()
        f.flare_plan, f.flare_index = ['blue_flare'], 0
        f.memory.update({'flare_xy': np.array([15.11, 5.13]), 'flare_ball_z': -.57, 'flare_dir': direction})
        f.state, f.entered = 'FLARE_APPROACH', 0.
        true_ball = np.array([14.90, 5.26, -.53])

        def sighting(t, xy):
            camera = np.r_[np.asarray(xy) + direction * .18, -.53]
            seen = camera + (true_ball - camera) * 1.05
            return {'label': 'golf_ball', 'colour': 'blue', 'stamp': t, 'camera_xyz': camera.tolist(),
                    'xy': seen[:2].tolist(), 'z': float(seen[2])}
        at = (14.88, 4.21)                                      # standoff of the (wrong) track position
        f.step(view(1., at, yaw=1.333, depth=.53, targets=[track], balls=[sighting(1., at)]))
        self.assertLess(abs(f.memory['flare_xy'][0] - 14.90), .03)      # moved onto the ball's ray
        self.assertGreaterEqual(len(f.memory['golf_seen_stamps']), 1)
        standoff = f.memory['flare_xy'] - direction * (HULL_LENGTH / 2 + .65)
        for t in np.arange(1.2, 3.0, .2):
            f.step(view(t, tuple(standoff), yaw=1.333, depth=.53, targets=[track], balls=[sighting(t, standoff)]))
            if f.state != 'FLARE_APPROACH':
                break
        self.assertEqual(f.state, 'FLARE_BUMP')
        # never for a ball of ANOTHER colour (or of unknown colour) beside the top
        g = self.fsm()
        g.flare_plan, g.flare_index = ['blue_flare'], 0
        g.memory.update({'flare_xy': np.array([15.11, 5.13]), 'flare_ball_z': -.57, 'flare_dir': direction})
        g.state, g.entered = 'FLARE_APPROACH', 0.
        for colour in ('unknown', 'red'):
            g.step(view(1., at, yaw=1.333, depth=.53, targets=[track], balls=[dict(sighting(1., at), colour=colour)]))
            self.assertGreater(g.memory['flare_xy'][0], 15.05)

    def test_rod_colour_veto_needs_distinct_sightings_and_a_majority(self):
        """Mission run int21: ONE golf-ball sighting read 'blue' on the (correct) red flare, held
        in the view for three planner ticks, vetoed it; the red flare was then excluded and never
        knocked although the vehicle passed within 0.8 m of it."""
        red = Target('red_flare', [16.2, -5.4, -.95], np.eye(3) * .08 ** 2, 0., radius=.008, height=.8, track_id=126, hits=33)
        direction = np.array([.3, -.95]) / np.linalg.norm([.3, -.95])
        start = np.array([16.2, -5.4]) - direction * 3.0

        def ball(t, colour, xy=start):
            camera = np.r_[np.asarray(xy) + direction * .18, -.55]
            top = np.array([16.2, -5.4, -.55])
            seen = camera + (top - camera) * 1.1
            return {'label': 'golf_ball', 'colour': colour, 'stamp': t, 'camera_xyz': camera.tolist(),
                    'xy': seen[:2].tolist(), 'z': float(seen[2])}

        def approach(sightings):
            f = self.fsm()
            f.flare_plan, f.flare_index = ['red_flare'], 0
            f.memory.update({'flare_xy': np.array([16.2, -5.4]), 'flare_ball_z': -.55, 'flare_dir': direction})
            f.state, f.entered = 'FLARE_APPROACH', 0.
            t = 1.
            for colour in sightings:
                held = ball(t, colour)
                for _ in range(4):                               # each sighting stays in the view ~0.4 s
                    f.step(view(t, tuple(start), yaw=math.atan2(direction[1], direction[0]), targets=[red], balls=[held]))
                    t += .1
                    if f.state != 'FLARE_APPROACH':
                        return f
            return f
        self.assertEqual(approach(['blue']).state, 'FLARE_APPROACH')                    # int21: one misread
        self.assertEqual(approach(['red', 'blue', 'red', 'blue', 'blue']).state, 'FLARE_APPROACH')   # no majority
        vetoed = approach(['blue', 'blue', 'blue'])
        self.assertEqual(vetoed.state, 'FLARE_SEARCH')
        self.assertIn('blue', vetoed.memory['flare_identified'])

    def test_flare_located_from_golf_balls_uses_the_mapped_rod_not_one_sighting(self):
        rod = Target('flare', [17.5, 1.9, -.95], np.eye(3) * .05 ** 2, 0., radius=.008, height=.8, track_id=29, hits=180)
        f = self.fsm()
        f.flare_plan, f.flare_index = ['yellow_flare'], 0
        f.state, f.entered = 'FLARE_SEARCH', 0.
        camera = np.array([18.9, 1.5, -.55])
        ball_true = np.array([17.5, 1.9, -.53])
        balls = []
        for k, scale in enumerate((1.05, .95, 1.1, .72)):      # the last one ranged 28 % short (< 1.5 m)
            seen = camera + (ball_true - camera) * scale
            balls.append({'label': 'golf_ball', 'colour': 'yellow', 'stamp': 1. + .1 * k, 'camera_xyz': camera.tolist(),
                          'xy': seen[:2].tolist(), 'z': float(seen[2])})
        f.step(view(1.4, (18.72, 1.55), targets=[rod], balls=balls))
        self.assertEqual(f.state, 'FLARE_APPROACH')
        np.testing.assert_allclose(f.memory['flare_xy'], [17.5, 1.9])
        self.assertEqual(f.memory['flare_track_id'], 29)
        f.step(view(1.5, (18.72, 1.55), targets=[rod], balls=balls))
        self.assertEqual(f.state, 'FLARE_APPROACH')
        np.testing.assert_allclose(f.memory['flare_xy'], [17.5, 1.9])   # follows the uncoloured rod track
        g = self.fsm()                                         # no rod mapped: median, not the short outlier
        g.flare_plan, g.flare_index = ['yellow_flare'], 0
        g.state, g.entered = 'FLARE_SEARCH', 0.
        g.step(view(1.4, (18.72, 1.55), targets=[], balls=balls))
        self.assertEqual(g.state, 'FLARE_APPROACH')
        self.assertLess(np.linalg.norm(g.memory['flare_xy'] - [17.5, 1.9]), .15)
        self.assertEqual(f._flare_permission(view(1.6, (18.72, 1.55), targets=[rod]), 'yellow_flare',
                                             f.memory['flare_xy'])[0]['track_id'], 29)

    def test_flare_track_short_of_the_gate_is_never_a_task_flare_target(self):
        """Water shifts colours: the orange flare (before the gate, abort on contact) can be
        labelled red. A red track short of the gate plane must not be approached."""
        orange_as_red = Target('red_flare', [7.2, -2.4, -.7], np.eye(3) * .05 ** 2, 0., radius=.075, height=1.5,
                               track_id=4, hits=20)
        real_red = Target('red_flare', [16.5, -5.9, -.95], np.eye(3) * .08 ** 2, 0., radius=.008, height=.8,
                          track_id=5, hits=6)
        f = self.fsm()
        f.gate = {'centre': np.array([11.7, 4.9]), 'normal': np.array([1., 0.]), 'z': -.75, 'track_id': 1, 'method': 'pnp'}
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.state, f.entered = 'FLARE_SEARCH', 0.
        f.step(view(1., (13., 0.), targets=[orange_as_red]))
        self.assertEqual(f.state, 'FLARE_SEARCH')                  # not approached
        f.step(view(2., (13., 0.), targets=[orange_as_red, real_red]))
        self.assertEqual(f.state, 'FLARE_APPROACH')
        np.testing.assert_allclose(f.memory['flare_xy'], [16.5, -5.9])
        g = MissionFSM('full_tasks', dict(V3_ARENA, task_flares_beyond_gate=False))
        self.assertTrue(g._beyond_gate([7.2, -2.4]))               # rule-text reading, configurable
        # Level with the gate line: a gate post (or anything next to the gate) is never a task
        # flare; well to the side of the gate it is (the orange zone ends ~4 m earlier).
        self.assertFalse(f._beyond_gate([11.7, 4.9 + .75]))         # the gate's own post
        self.assertFalse(f._beyond_gate([11.9, 6.5]))               # next to the gate
        self.assertTrue(f._beyond_gate([11.9, -8.]))                # 13 m to the side, 0.2 m past the line
        self.assertFalse(f._beyond_gate([11., -8.]))                # 0.7 m short of the line

    def test_no_contact_without_seeing_the_golf_ball_at_the_standoff(self):
        f = self.fsm()
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.memory.update({'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.55, 'flare_dir': np.array([1., 0.])})
        f.state, f.entered = 'FLARE_APPROACH', 0.
        standoff = (15. - HULL_LENGTH / 2 - .65, 0.)
        intent = None
        for t in np.arange(1., 6., .5):
            intent = f.step(view(t, standoff, depth=.51, balls=[]))
        self.assertEqual(f.state, 'FLARE_APPROACH')
        self.assertIn('golf ball', intent.hold_reason)
        for t in np.arange(6., 11., .5):
            f.step(view(t, standoff, depth=.51, balls=[]))
        self.assertIn(f.state, ('FLARES', 'FLARE_SEARCH', 'GOTO_SQUARE'))
        self.assertTrue(f.task['flares'][-1]['result'].startswith('skipped'))
        g = self.fsm()
        g.flare_plan, g.flare_index = ['red_flare'], 0
        g.memory.update({'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.55, 'flare_dir': np.array([1., 0.])})
        g.state, g.entered = 'FLARE_APPROACH', 0.
        camera = [standoff[0] + .18, 0., -.51]
        ball = {'label': 'golf_ball', 'colour': 'red', 'camera_xyz': camera, 'xy': [15., 0.], 'z': -.55}
        for t in np.arange(1., 2.5, .5):
            g.step(view(t, standoff, depth=.51, balls=[dict(ball, stamp=t)]))
        self.assertEqual(g.state, 'FLARE_BUMP')

    def test_golf_ball_on_top_is_matched_by_its_ray_not_its_size_range(self):
        f = self.fsm()
        f.flare_plan, f.flare_index = ['blue_flare'], 0
        f.memory.update({'flare_xy': np.array([15.4, 3.6]), 'flare_ball_z': -.60})
        camera = np.array([15.4, 2.3, -.50])                # 1.3 m before the rod, 10 cm above the ball
        top = np.array([15.4, 3.6, -.60])
        far = camera + (top - camera) * 1.25                # few-pixel ball: range overestimated by 25 %
        ball = {'label': 'golf_ball', 'colour': 'unknown', 'stamp': 1., 'camera_xyz': camera.tolist(),
                'xy': far[:2].tolist(), 'z': float(far[2])}
        self.assertIsNotNone(f._golf_ball_on_top(view(1.2, (15.4, 2.12), balls=[ball]), 'blue_flare'))
        # the old xy/z gate would have rejected it (0.33 m along the ray)
        self.assertGreater(np.linalg.norm(far[:2] - top[:2]), .25)
        beside = top + np.array([.3, 0., 0.])               # a white blob on another ray (30 cm to the side)
        off = camera + (beside - camera) * 1.1
        other = dict(ball, xy=off[:2].tolist(), z=float(off[2]))
        self.assertIsNone(f._golf_ball_on_top(view(1.2, (15.4, 2.12), balls=[other]), 'blue_flare'))
        red = dict(ball, colour='red')
        self.assertIsNone(f._golf_ball_on_top(view(1.2, (15.4, 2.12), balls=[red]), 'blue_flare'))

    def test_bump_stroke_covers_the_flare_position_uncertainty(self):
        flare = Target('red_flare', [15., 0., -.95], np.diag([.12 ** 2, .05 ** 2, .05 ** 2]), 0., radius=.008, height=.8,
                       track_id=9, hits=30)
        f = self.fsm()
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.memory.update({'flare_xy': np.array([15., 0.]), 'flare_ball_z': -.55, 'flare_dir': np.array([1., 0.]),
                         'bump_start': np.array([15. - HULL_LENGTH / 2 - .65, 0.])})
        f.state, f.entered = 'FLARE_BUMP', 0.
        # front face 7 cm past the estimated axis: the old stroke ended here (6 cm), 2 sigma = 24 cm more now
        x = 15. - HULL_LENGTH / 2 + .07
        intent = f.step(view(1., (x, 0.), targets=[flare], velocity=np.array([.1, 0.])))
        self.assertEqual(f.state, 'FLARE_BUMP')
        self.assertGreater(intent.goal[0], 15. - HULL_LENGTH / 2 + .25)
        self.assertEqual(intent.permissions[0]['kind'], 'flare_contact')
        f.step(view(2., (15. - HULL_LENGTH / 2 + .31, 0.), targets=[flare], velocity=np.array([.1, 0.])))
        self.assertEqual(f.state, 'FLARE_CONFIRM')
        # hull stopped by the rod short of the target: stall => confirm
        g = self.fsm()
        g.flare_plan, g.flare_index = ['red_flare'], 0
        g.memory.update(f.memory)
        g.state, g.entered = 'FLARE_BUMP', 0.
        stop = (15. - HULL_LENGTH / 2 - .02, 0.)
        for t in np.arange(1., 4.5, .25):
            g.step(view(t, stop, targets=[flare], velocity=np.zeros(2)))
        self.assertEqual(g.state, 'FLARE_CONFIRM')

    # ── surfacing / time / aborts ────────────────────────────────────
    def test_square_alignment_cruises_when_far_and_ascends_within_the_frame_tolerance(self):
        # v4.0.3 crawled the 5-8 m from the first front-camera sighting at precision speed (~60 s)
        f = self.fsm()
        f.state, f.entered = 'ALIGN_SQUARE', 0.
        front = {'centre': [2., 4.4], 'yaw': 0., 'std': .2, 'stamp': 1., 'camera': 'front'}
        f.memory['square'] = front
        intent = f.step(view(1., (8., 4.4), yaw=math.pi, square=front))
        self.assertEqual(intent.motion, 'cruise')
        self.assertIsNone(intent.max_speed)
        intent = f.step(view(1.2, (3.6, 4.4), yaw=math.pi, square=dict(front, stamp=1.2)))
        self.assertEqual(intent.motion, 'precision')                         # last metre at precision speed
        g = self.fsm()
        g.state, g.entered = 'ALIGN_SQUARE', 0.
        up = dict(front, camera='up')
        g.memory['square'] = up
        for t in np.arange(1., 2.2, .2):                                    # 0.17 m off, slow: within tolerance
            g.step(view(t, (2.17, 4.4), square=dict(up, stamp=t), velocity=np.array([.03, 0.])))
        self.assertEqual(g.state, 'ASCEND_SQUARE')

    def test_square_ascent_requires_up_camera_alignment(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_SQUARE', 0.
        square = {'centre': [2., 4.4], 'yaw': 0., 'std': .1, 'stamp': 1., 'camera': 'front'}
        f.memory['square'] = square
        for t in np.arange(1., 3., .2):
            f.step(view(t, (2.02, 4.41), square=dict(square, stamp=t)))
        self.assertEqual(f.state, 'ALIGN_SQUARE')                  # front camera alone is not enough
        for t in np.arange(3., 5., .2):
            f.step(view(t, (2.02, 4.41), square=dict(square, stamp=t, camera='up')))
        self.assertEqual(f.state, 'ASCEND_SQUARE')
        f.step(view(6., (2.02, 4.41), depth=.02, square=dict(square, stamp=6., camera='up')))
        self.assertEqual(f.state, 'FINISHED')

    def test_square_alignment_gets_an_up_camera_marker_fix_before_the_centre(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_SQUARE', 0.
        front = {'centre': [2.3, 4.4], 'yaw': 0., 'std': .3, 'stamp': 1., 'camera': 'front'}   # 0.3 m off
        f.memory['square'] = front
        intent = f.step(view(1., (5., 4.4), yaw=math.pi, square=front, altitude=.4))
        self.assertEqual(f.state, 'ALIGN_SQUARE')
        # goal: up camera (UP_CAMERA_MOUNT x ahead of the hull centre) under the nearest mid-side marker (x = 3.3)
        np.testing.assert_allclose(intent.goal, [3.3 + UP_CAMERA_MOUNT[0], 4.4], atol=1e-6)
        self.assertGreater(intent.depth, .65)                       # deeper than cruise for a wider up-camera view
        floor_limit = .65 - DOWN_CAMERA_Z + .40 + MAGNET_STOWED_LOWEST_Z - .20                  # floor clearance kept
        self.assertLessEqual(intent.depth, max(floor_limit, SQUARE_MARKER_BOTTOM + HULL_TOP_Z + .11) + 1e-9)
        # standing at the centre estimate without an up-camera fix is not enough
        for t in np.arange(2., 4., .2):
            f.step(view(t, (2.3, 4.4), yaw=math.pi, square=dict(front, stamp=t)))
        self.assertEqual(f.state, 'ALIGN_SQUARE')
        # up camera under the marker: marker correction moves the centre to the truth (2.0)
        corrected = {'centre': [2.0, 4.41], 'yaw': 0., 'std': .06, 'stamp': 5., 'camera': 'up', 'method': 'marker correction'}
        intent = f.step(view(5., (3.05, 4.4), yaw=math.pi, square=corrected))
        np.testing.assert_allclose(intent.goal, [2.0, 4.41])
        # a later front-camera fit (less precise) must not replace the up-camera fix
        f.step(view(5.5, (2.6, 4.4), yaw=math.pi, square=dict(front, stamp=5.5)))
        np.testing.assert_allclose(f.memory['square']['centre'], [2.0, 4.41])
        for t in np.arange(6., 8., .2):
            f.step(view(t, (2.02, 4.42), yaw=math.pi))
        self.assertEqual(f.state, 'ASCEND_SQUARE')
        # a fix older than SQUARE_FIX_TRAVEL of odometry sends the vehicle back to a marker
        g = self.fsm()
        g.state, g.entered = 'ALIGN_SQUARE', 0.
        g.memory['square'] = corrected
        g.step(view(5., (3.05, 4.4), yaw=math.pi, square=corrected))
        intent = g.step(view(9., (0.9, 3.0), yaw=math.pi))         # pushed 2.6 m away
        self.assertEqual(g.state, 'ALIGN_SQUARE')
        self.assertGreater(np.linalg.norm(np.asarray(intent.goal) - [2.0, 4.41]), .9)

    def test_square_alignment_target_follows_the_median_fit(self):
        f = self.fsm()
        f.state, f.entered = 'ALIGN_SQUARE', 0.
        good = {'centre': [2.0, 4.4], 'yaw': 0., 'std': .1, 'camera': 'front'}
        bad = {'centre': [2.75, 4.0], 'yaw': 1.1, 'std': .1, 'camera': 'front'}
        f.memory['square'] = dict(good, stamp=0.)
        for k, fit in enumerate([good, bad, good, good, bad, good, bad, good]):
            t = 1. + k
            f.step(view(t, (5., 4.4), yaw=math.pi, square=dict(fit, stamp=t)))
        np.testing.assert_allclose(f.memory['square']['centre'], [2.0, 4.4], atol=1e-9)
        self.assertEqual(f.memory['square']['yaw'], 0.)

    def test_surfacing_keeps_clear_of_the_square_frame_and_side_steps_when_blocked(self):
        square = {'centre': [2., 4.4], 'yaw': 0., 'std': .1, 'stamp': 1., 'camera': 'front'}
        cases = [((2.75, 3.7), [2., 4.4]),           # inside, 0.25 m from the frame: go to the centre
                 ((3.2, 4.0), None),                 # just outside the frame: move out
                 ((8., 4.4), [8., 4.4])]             # far away: ascend in place
        for xy, expected in cases:
            f = self.fsm()
            f.state, f.entered = 'SURFACE', 0.
            f.memory['square'] = dict(square)
            intent = f.step(view(1., xy))
            goal = np.asarray(intent.goal, float)
            if expected is not None:
                np.testing.assert_allclose(goal, expected, atol=1e-6)
            else:
                self.assertGreater(goal[0] - 3.0, .36 + .2 + .2 - 1e-6)    # beyond the frame by the clearance
            self.assertEqual(intent.depth, 0. if np.linalg.norm(goal - xy) < .3 else .65)
        # ascent blocked (depth stuck at 0.22 m under a tube): side-step and retry
        f = self.fsm()
        f.state, f.entered = 'SURFACE', 0.
        f.memory['square'] = dict(square)
        for t in np.arange(1., 12., .5):
            intent = f.step(view(t, (8., 4.4), depth=.22))
        self.assertEqual(f.state, 'SURFACE')
        self.assertGreater(np.linalg.norm(np.asarray(intent.goal) - [8., 4.4]), 1.1)
        self.assertEqual(intent.depth, .22)                                # holds depth while moving

    def test_unreachable_surfacing_point_is_given_up_and_the_vehicle_ascends_in_place(self):
        # Mission run int25: the point just outside the square lay toward the side wall, whose
        # prior (inflated by 1.5 m of drift) blocked the way; SURFACE timed out without surfacing.
        from auv_autonomy.mission_fsm import SURFACE_REACH_TIME
        square = {'centre': [2., 4.4], 'yaw': 0., 'std': .1, 'stamp': 1., 'camera': 'front'}
        f = self.fsm()
        f.state, f.entered = 'SURFACE', 0.
        f.memory['square'] = dict(square)
        xy = (3.2, 4.0)                                                    # just outside: a point farther out is planned
        intent = f.step(view(1., xy, depth=.75))
        self.assertEqual(intent.depth, .75)                                # moving there first, at depth
        for t in np.arange(1.5, SURFACE_REACH_TIME + .5, .5):              # blocked: no progress
            intent = f.step(view(t, xy, depth=.75))
            self.assertEqual(intent.depth, .75)
        intent = f.step(view(SURFACE_REACH_TIME + 2., xy, depth=.75))
        self.assertEqual(intent.depth, 0.)                                 # ascend where it is
        np.testing.assert_allclose(intent.goal, xy)
        f.step(view(SURFACE_REACH_TIME + 20., xy, depth=.02))
        self.assertEqual(f.state, 'FINISHED')

    def test_time_management_reserves_time_to_reach_the_square(self):
        f = self.fsm()
        f.started = 0.
        f.state, f.entered = 'FLARE_SEARCH', 600.
        f.flare_plan, f.flare_index = ['red_flare'], 0
        f.step(view(700., (18., 0.), mission_elapsed=800.))
        self.assertEqual(f.state, 'GOTO_SQUARE')

    def test_estop_and_abort_paths(self):
        f = self.fsm()
        f.estop(1.)
        intent = f.step(view(1.1))
        self.assertEqual(intent.state, 'ESTOP')
        self.assertIsNone(intent.manipulator)
        g = self.fsm()
        g.state = 'SEARCH_GATE'
        g.abort(2.)
        g.step(view(2.5, depth=.3))
        self.assertEqual(g.state, 'ABORT')
        g.step(view(3., depth=.02))
        self.assertEqual(g.state, 'FINISHED')

    # ── qualification ────────────────────────────────────────────────
    def test_qualification_pass_uturn_pass_and_never_surfaces(self):
        f = self.fsm('qualification')
        f.state, f.entered = 'Q_CROSS_1', 0.
        f.gate = {'centre': np.array([9.7, 0.]), 'normal': np.array([1., 0.]), 'z': -.5, 'track_id': 1,
                  'method': 'sonar_post_pair', 'stamp': 0.}
        f.step(view(1., (9.7 + HULL_LENGTH / 2 + .3, 0.), depth=.5, manipulator=None))
        self.assertEqual(f.state, 'Q_UTURN')
        f.step(view(2., (9.7 + 2.4, 0.), yaw=math.pi, depth=.5, manipulator=None))
        self.assertEqual(f.state, 'Q_REALIGN')
        gate = Target('gate', [9.7, 0., -.5], np.eye(3) * .01, 3., radius=.77, height=1., normal=[1., 0., 0.],
                      method='sonar_post_pair', track_id=1, hits=5)
        f.step(view(3., (9.7 + 1.6, 0.), yaw=math.pi, depth=.5, gate=gate, manipulator=None))
        self.assertEqual(f.state, 'Q_CROSS_2')
        f.step(view(4., (9.7 - HULL_LENGTH / 2 - .3, 0.), yaw=math.pi, depth=.5, manipulator=None))
        self.assertEqual(f.state, 'Q_DONE')
        intent = f.step(view(5., (9., 0.), depth=.5, manipulator=None))
        self.assertNotEqual(intent.depth, 0.)

    def test_navigation_demo_never_claims_physical_task_success(self):
        f = self.fsm('navigation_demo')
        target, depth, base = self.place_over_drum(f, 'DEMO_DRUM_STANDOFF')
        for t in np.arange(0., 3., .5):
            f.step(view(t, base, depth=depth, manipulator=None))
        self.assertEqual(f.state, 'LEAVE_ZONE')
        self.assertIn('navigation demo', f.task['acquisition'])
        self.assertIn('no ball deployed', f.task['acquisition'])


if __name__ == '__main__':
    unittest.main()
