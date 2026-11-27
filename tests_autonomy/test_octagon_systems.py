"""XYZ Octagon + SAUVC 2027 pool (v4.0): venue geometry and priors, two-hydrophone pinger
homing, green-lamp order link, fingerless magnetic winch mission path, task order and the
floor prior along the pool length. Pure Python (no ROS, no simulator)."""
from pathlib import Path
import math
import sys
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy import pool, scenario as sc  # noqa: E402
from auv_autonomy import optical_comms as oc  # noqa: E402
from auv_autonomy.acoustics import (synthesize, detect_tdoa, ConeAssociation, HYDROPHONES, SOUND_SPEED,  # noqa: E402
                                    predicted_kappa)
from auv_autonomy.comms import encode_order as nmea_order, decode_frame  # noqa: E402
from auv_autonomy.floor_model import floor_depth, floor_points  # noqa: E402
from auv_autonomy.geometry import yaw_matrix  # noqa: E402
from auv_autonomy.mission_fsm import MissionFSM, WorldView, SPECS, ROPE_SETTLE  # noqa: E402
from auv_autonomy.models import Target  # noqa: E402
from auv_autonomy.vehicle import (HULL_LENGTH, HULL_WIDTH, HULL_TOP_Z, CLAW_TRAVEL, HAS_FINGERS, MAGNETIC_GRIPPER,  # noqa: E402
                                  base_xy_for_tool)

CONFIG = yaml.safe_load((ROOT / 'src/auv_autonomy/config/autonomy.yaml').read_text())['/**']['ros__parameters']


class VenueTests(unittest.TestCase):
    """Rulebook 2027.4.1 Figure 5 pool and the priors the vehicle is given."""

    def test_pool_dimensions_and_depth_profile(self):
        self.assertEqual((pool.POOL_LENGTH, pool.POOL_WIDTH), (50., 25.))
        self.assertAlmostEqual(pool.floor_depth(pool.Y_HALF), 1.28)               # qualification end
        self.assertAlmostEqual(pool.floor_depth(pool.Y_SLOPE_TOP), 1.28)
        self.assertAlmostEqual(pool.floor_depth(pool.Y_SLOPE_BOTTOM), 2.0)
        self.assertAlmostEqual(pool.floor_depth(-pool.Y_HALF), 2.0)               # main arena
        depths = [pool.floor_depth(y) for y in np.linspace(-25., 25., 201)]
        self.assertTrue(all(b <= a + 1e-12 for a, b in zip(depths, depths[1:])))  # monotonic towards the shallow end

    def test_pool_model_files_textures_and_normals(self):
        # Textures go through SDF <albedo_map> (OBJ .mtl textures rendered white in Gazebo);
        # every quad's normal points into the pool (floor up, walls inward).
        import xml.etree.ElementTree as ET
        models = ROOT / 'src/simple_auv_simulation/models'
        for name in ('sauvc_pool_2027', 'sauvc_pool_2027_plain'):
            root = ET.parse(models / name / 'model.sdf').getroot()
            for uri in root.iter('uri'):
                self.assertTrue(uri.text.startswith('model://%s/' % name))
                self.assertTrue((models / name / uri.text.split('/', 3)[3]).is_file(), uri.text)
            for texture in root.iter('albedo_map'):
                self.assertTrue((models / name / texture.text).is_file(), texture.text)
            self.assertEqual(list((models / name / 'meshes').glob('*.mtl')), [])
        for mesh in (models / 'sauvc_pool_2027/meshes').glob('*.obj'):
            vertices, normals = [], []
            for line in mesh.read_text().splitlines():
                if line.startswith('v '):
                    vertices.append([float(x) for x in line.split()[1:]])
                elif line.startswith('vn '):
                    normals.append([float(x) for x in line.split()[1:]])
            vertices = np.array(vertices)
            for k, normal in enumerate(normals):
                centre = vertices[4 * k:4 * k + 4].mean(axis=0)
                if mesh.name.startswith(('wall', 'target')):
                    inward = -np.sign(centre[:2]) * (np.abs(centre[:2]) > [pool.X_HALF - .1, pool.Y_HALF - .1])
                    self.assertGreater(float(np.dot(normal[:2], inward)), .99, mesh.name)
                else:
                    self.assertGreater(normal[2], .99, mesh.name)

    def test_autonomy_yaml_priors_equal_the_venue_model(self):
        priors = pool.start_frame_priors()
        checked = 0
        for key, value in priors.items():
            if key in CONFIG and key not in ('floor_profile_s', 'floor_profile_depth', 'floor_profile_axis'):
                np.testing.assert_allclose(CONFIG[key], value, atol=.051, err_msg=key)
                checked += 1
        self.assertGreaterEqual(checked, 6)
        self.assertEqual(CONFIG['arena_topside_xy'], [-.5, .45])

    def test_full_layouts_follow_the_venue(self):
        for seed in range(500, 540):
            layout = sc.generate_layout(seed)
            props = {p['name']: p for p in layout['props']}
            gate, wall = props['gate'], layout['start_wall_x']
            self.assertTrue(11. < gate['x'] - wall < 13.5)
            drums = [p for p in layout['props'] if p['kind'] in ('red_drum', 'blue_drum')]
            for d in drums:
                self.assertAlmostEqual(d['x'] - wall, pool.MAT_CENTRE_DISTANCE, delta=.8)
                self.assertAlmostEqual(d['z'], -2.0, places=6)                     # deep main arena
                self.assertAlmostEqual(-(d['z'] + d['height']), 1.70, places=6)    # rim 1.70 m deep
            for kind in ('red_flare', 'yellow_flare', 'blue_flare'):
                flare = next(p for p in layout['props'] if p['kind'] == kind)
                self.assertLess(gate['x'], flare['x'])
                self.assertLess(flare['x'], min(d['x'] for d in drums) - .5)
            for p in layout['props']:
                self.assertTrue(pool.inside_pool([p['x'], p['y']], margin=.3), p['name'])
            lamp = layout.get('topside_light')
            self.assertIsNotNone(lamp)
            start = np.asarray(pool.START_ZONE_CENTRE)
            self.assertLess(np.max(np.abs(np.asarray(lamp['position'][:2]) - start)), .75)   # in the starting zone
            self.assertLess(lamp['position'][2], 0.)

    def test_competition_pool_markings_and_flare_area(self):
        # 2022 aerial photo: 8 lane lines 2.5 m apart, outer ones 3.75 m from the long walls
        self.assertEqual(pool.lane_line_x(), [-8.75, -6.25, -3.75, -1.25, 1.25, 3.75, 6.25, 8.75])
        meshes = ROOT / 'src/simple_auv_simulation/models/sauvc_pool_2027/meshes'
        striped = set()
        for mesh in list(meshes.glob('lane_*.obj')) + list(meshes.glob('end_*.obj')):
            xs = [float(l.split()[1]) for l in mesh.read_text().splitlines() if l.startswith('v ')]
            striped |= {round((a + b) / 2, 2) for a, b in zip(xs[0::4], xs[1::4])}
        self.assertEqual(sorted(striped), pool.lane_line_x())
        # Figure 5: the three flares in the hatched band between the gate line and the mat,
        # around the drawn spots (colours shuffled)
        for seed in range(600, 640):
            layout = sc.generate_layout(seed)
            flares = [p for p in layout['props'] if p['kind'] in ('red_flare', 'yellow_flare', 'blue_flare')]
            gate = next(p for p in layout['props'] if p['kind'] == 'gate')
            for f in flares:
                self.assertGreater(f['x'] - gate['x'], 1.5)                   # behind the gate line, as drawn
                from_wall = f['x'] - layout['start_wall_x']
                self.assertTrue(pool.FLARE_BAND[0] - 1e-9 <= from_wall <= pool.FLARE_BAND[1] + 1e-9)
                along = pool.Y_HALF - f['y']
                self.assertLess(min(abs(along - spot) for _, spot in pool.FLARE_FIGURE_SPOTS), 2.5 + 1e-9)

    def test_payload_ball_colour_is_what_the_down_camera_looks_for(self):
        # v4.0 regression: a grey ball is invisible to the magenta payload-ball detector, so the
        # drop was never confirmed and the pickup never found the ball.
        import cv2
        from auv_autonomy.task_perception import DEFAULT_CONFIG as PERCEPTION
        rgb = [float(v) for v in sc.COLOURS['payload_ball'].split()[:3]]
        hsv = cv2.cvtColor(np.uint8([[[int(255 * rgb[2]), int(255 * rgb[1]), int(255 * rgb[0])]]]), cv2.COLOR_BGR2HSV)[0, 0]
        low, high = PERCEPTION['payload_hsv_low'], PERCEPTION['payload_hsv_high']
        self.assertTrue(all(low[i] <= hsv[i] <= high[i] for i in range(3)), (hsv, low, high))

    def test_start_frame_maps_the_venue(self):
        spawn = pool.START_ZONE_CENTRE
        np.testing.assert_allclose(pool.to_start_frame(spawn, spawn), [0., 0.], atol=1e-12)
        mat = np.array([pool.START_WALL_X + pool.MAT_CENTRE_DISTANCE, pool.MAT_CENTRE_Y])
        np.testing.assert_allclose(pool.to_start_frame(mat, spawn), CONFIG['arena_target_zone_xy'], atol=.051)


class TwoHydrophoneTests(unittest.TestCase):
    """0.42 m port/starboard pair: leading-edge time difference -> cone; homing by association."""

    def test_time_difference_gives_the_cone_angle(self):
        rng = np.random.default_rng(4)
        errors = []
        for _ in range(12):
            source = np.array([rng.uniform(-8, 8), rng.uniform(-8, 8), -1.94])
            position = np.array([0., 0., -1.0])
            yaw = rng.uniform(-math.pi, math.pi)
            pcm = synthesize(source, position, yaw_matrix(yaw), rng=rng, snr_db=26., floor_z=-2.0, array=HYDROPHONES)
            m = detect_tdoa(pcm, 192000)
            self.assertTrue(m.valid, m.reason)
            baseline = yaw_matrix(yaw) @ (HYDROPHONES[1] - HYDROPHONES[0])
            truth = predicted_kappa(source.reshape(1, 3), position + yaw_matrix(yaw) @ HYDROPHONES.mean(axis=0),
                                    baseline / np.linalg.norm(baseline))[0]
            errors.append(abs(m.kappa - truth))
            self.assertLess(abs(m.frequency - 45000.), 300.)
        # 10 us of timing error is 0.035 in kappa on the 0.42 m baseline
        self.assertLess(np.median(errors), .05)

    def test_survey_pass_identifies_the_pinger_drum(self):
        # four drums on the mat (world frame), pinger in drum 2; vehicle passes 3 m in front at 1 m depth
        mat = np.array([pool.START_WALL_X + pool.MAT_CENTRE_DISTANCE, pool.MAT_CENTRE_Y])
        drums = [(10 + i, np.array([mat[0], mat[1] + along, -1.85]), .15) for i, along in enumerate((-3., -1., 1., 3.))]
        for seed, pinger in ((1, 2), (2, 0), (3, 3)):
            rng = np.random.default_rng(seed)
            source = drums[pinger][1] + [0., 0., -.09]
            association = ConeAssociation(zone={'center': mat.tolist(), 'yaw': math.pi / 2, 'length': 8., 'width': 2.},
                                          source_z=-1.94)
            for k, y in enumerate(np.linspace(mat[1] - 5., mat[1] + 4., 14)):
                yaw = .35 * math.sin(k)
                position = np.array([mat[0] - 3., y, -1.0])
                rotation = yaw_matrix(yaw)
                m = detect_tdoa(synthesize(source, position, rotation, rng=rng, snr_db=24., floor_z=-2.0,
                                           array=HYDROPHONES), 192000)
                if m.valid:
                    association.add(position + rotation @ HYDROPHONES.mean(axis=0), rotation @ m.baseline, m.kappa,
                                    m.sigma, float(k))
            result = association.posterior(drums)
            self.assertFalse(result['ambiguous'], result)
            self.assertEqual(result['best'], drums[pinger][0], result)

    def test_too_few_pings_stay_ambiguous(self):
        association = ConeAssociation(min_pings=6)
        association.add(np.zeros(3), np.array([0., 1., 0.]), .2, .05, 0.)
        self.assertTrue(association.posterior([(1, np.array([3., 1., -1.85]), .1)])['ambiguous'])


class GreenLightTests(unittest.TestCase):
    """Top-side lamp: ON = 1, OFF = 0, 0.4 s bits, 1111 0 | b2 b1 b0 p | 000."""

    def test_frames_of_all_six_orders(self):
        seen = set()
        for order in oc.FLARE_ORDERS:
            bits = oc.encode_order(order)
            self.assertEqual(len(bits), 12)
            self.assertEqual(tuple(bits[:5]), oc.PREAMBLE)
            self.assertEqual(oc.decode_payload(bits[5:9]), order)
            self.assertEqual(tuple(bits[9:]), oc.GAP)
            self.assertNotIn((1, 1, 1, 1), [tuple(bits[i:i + 4]) for i in range(5, 9)])   # no preamble look-alike
            seen.add(tuple(bits))
        self.assertEqual(len(seen), 6)
        for bad in ([1, 1, 1, 0], [0, 0, 1, 0], [1, 1, 0, 1]):                 # parity errors / index 6, 7
            self.assertIsNone(oc.decode_payload(bad))

    def samples(self, order, rng, fps=10., duration=40., on=48., off=20., noise=3., drop=.05, start=3.):
        bits = oc.encode_order(order)
        t = 0.
        while t < duration:
            t += 1. / fps + rng.normal(0., .004)
            if rng.random() < drop:
                continue
            level = on if oc.lamp_state(bits, t, start) else off
            yield t, level + rng.normal(0., noise)

    def test_decoder_recovers_every_order_with_noise_and_dropped_frames(self):
        for i, order in enumerate(oc.FLARE_ORDERS):
            rng = np.random.default_rng(40 + i)
            decoder = oc.GreenLightDecoder()
            first = None
            for t, value in self.samples(order, rng):
                out = decoder.add(t, value)
                if out and first is None:
                    first = (t, out[0])
            self.assertIsNotNone(first, order)
            self.assertEqual(first[1], order)
            self.assertLess(first[0], 3. + 4 * 12 * oc.BIT_PERIOD)          # within four frames of the start
            self.assertTrue(all(decoded == order for _, decoded in decoder.decoded))   # (frame time, order)
            self.assertLess(first[0], 3. + 3 * 12 * oc.BIT_PERIOD)       # two frames confirm: ~2.5 frames

    def test_no_decode_from_noise_or_a_steady_lamp(self):
        rng = np.random.default_rng(7)
        decoder = oc.GreenLightDecoder()
        for k in range(600):
            self.assertEqual(decoder.add(k * .1, 20. + rng.normal(0., 6.)), [])
        decoder = oc.GreenLightDecoder()
        for k in range(600):
            self.assertEqual(decoder.add(k * .1, 60. if k > 100 else 20.), [])

    def test_forwarded_text_is_the_checked_modem_format(self):
        for order in oc.FLARE_ORDERS:
            self.assertEqual(decode_frame(nmea_order(order)), order)


ARENA = {'gate_line_x': 11.0, 'flare_band_x': [12.8, 18.2], 'flare_band_y': [-9., 12.], 'target_zone_xy': [21.3, 5.5],
         'target_zone_length': 8., 'target_zone_width': 2., 'target_zone_yaw': math.pi / 2,
         'surfacing_square_xy': [5.9, 20.3], 'topside_xy': [-.5, .45], 'pool_bounds': [-1., 24., -18.5, 31.5],
         'listen_range': 16., 'listen_range_close': 9., 'listen_time': 30.}
HOLDING = {'extension': 0., 'finger_positions': [], 'fingers_closed': True, 'fingers_open': False,
           'ball_present': True, 'visual_possession': False, 'visual_check_available': False, 'stalled': False,
           'state': 'HOLDING_BALL', 'last_event': ''}


def view(now, xy=(0., 0.), yaw=0., depth=.65, **kw):
    kw.setdefault('manipulator', dict(HOLDING))
    return WorldView(now=now, position=np.array([xy[0], xy[1], -depth]), yaw=yaw, depth=depth, **kw)


class OctagonMissionTests(unittest.TestCase):
    """Mission FSM with the vehicle defaults: magnetic winch, no fingers."""

    def fsm(self, **arena):
        f = MissionFSM('full_tasks', dict(ARENA, **arena))
        f.start(0.)
        return f

    def test_vehicle_defaults_are_the_magnetic_winch(self):
        self.assertTrue(MAGNETIC_GRIPPER)
        self.assertFalse(HAS_FINGERS)
        f = self.fsm()
        self.assertTrue(f.magnetic_gripper and not f.has_fingers)
        self.assertGreaterEqual(CLAW_TRAVEL, .8)
        # CAD envelope of the XYZ Octagon (dome end forward)
        self.assertAlmostEqual(HULL_LENGTH, .585, places=3)
        self.assertAlmostEqual(HULL_WIDTH, .461, places=3)

    def over_drum(self, f, state):
        target = Target('red_drum', [21.3, 5.5, -1.70 - .15], np.eye(3) * .05 ** 2, 10., radius=.3, height=.3,
                        camera='down', track_id=2, hits=5, method='floor_contact')
        f._remember_drum(target, 'test')
        f.memory['approach_yaw'] = 0.
        f.state, f.entered = state, 0.
        return f._work_depth(), base_xy_for_tool(f.drum['xy'], 0.)

    def test_drop_switches_the_magnet_off_at_the_drop_height_and_needs_the_hall_sensor(self):
        f = self.fsm()
        depth, base = self.over_drum(f, 'DEPLOY_BALL')
        q = f._drop_extension(view(0., base, depth=depth))
        self.assertTrue(0. < q < CLAW_TRAVEL)
        intent = f.step(view(1., base, depth=depth))                       # rope still wound in
        self.assertAlmostEqual(intent.manipulator['extension'], q)
        self.assertTrue(f.magnet_enabled)                                  # never released above the drum mouth
        lowered = dict(HOLDING, extension=q)
        f.step(view(2., base, depth=depth, manipulator=lowered))
        self.assertTrue(f.magnet_enabled)                                  # rope paid out: let the ball settle
        f.step(view(2. + ROPE_SETTLE + .1, base, depth=depth, manipulator=lowered))
        self.assertFalse(f.magnet_enabled)                                 # no fingers to wait for
        self.assertEqual(f.state, 'DEPLOY_BALL')                           # until the hall sensor says released
        f.step(view(3.9, base, depth=depth, manipulator=dict(lowered, ball_present=False)))
        self.assertEqual(f.state, 'CONFIRM_DROP')

    def test_rope_winch_works_from_the_rim_viewing_height(self):
        from auv_autonomy.mission_fsm import DRUM_RIM_CLEARANCE, MAGNET_STOWED_LOWEST_Z, ROPE_WORK_EXTRA
        f = self.fsm()
        self.assertTrue(f.rope_winch)
        depth, base = self.over_drum(f, 'DEPLOY_BALL')
        rim = f.drum['rim_z']
        # the lowest point (ball under the magnet) stays 0.37 m above the rim: the whole rim in view
        self.assertAlmostEqual(-depth + MAGNET_STOWED_LOWEST_Z - rim, DRUM_RIM_CLEARANCE + ROPE_WORK_EXTRA, places=6)
        q = f._drop_extension(view(0., base, depth=depth))
        self.assertLess(q, CLAW_TRAVEL - .1)
        grasp_depth = f._grasp_depth()
        self.assertAlmostEqual(grasp_depth, depth, places=6)                # pickup from the same height
        self.assertLess(f._grasp_extension(view(0., base, depth=grasp_depth)), CLAW_TRAVEL - .05)
        rigid = self.fsm(rope_winch=False)
        rigid_depth, _ = self.over_drum(rigid, 'DEPLOY_BALL')
        self.assertAlmostEqual(rigid_depth, depth + ROPE_WORK_EXTRA, places=6)   # a rigid stage must go down

    def test_pickup_energises_the_magnet_only_after_the_zone_exit(self):
        f = self.fsm()
        depth, base = self.over_drum(f, 'GRASP')
        empty = dict(HOLDING, ball_present=False, state='EMPTY')
        f.magnet_enabled = False
        f.step(view(1., base, depth=f._grasp_depth(), manipulator=empty))
        self.assertEqual(f.state, 'RECOVER_CLAW')                          # no zone exit yet: no pickup
        self.assertFalse(f.magnet_enabled)

    def test_reacquisition_is_attempted_after_an_unseen_release_and_ends_if_the_ball_is_missing(self):
        f = self.fsm()
        depth, base = self.over_drum(f, 'RETRACT_AFTER_DROP')
        f.task['acquisition'] = 'released; deposit NOT visually confirmed'
        f.step(view(1., base, depth=depth, manipulator=dict(HOLDING, ball_present=False, extension=0.)))
        self.assertEqual(f.state, 'LEAVE_ZONE')                              # rule order: leave, return, pick up
        g = self.fsm()
        self.over_drum(g, 'ALIGN_GRASP')
        g.task['zone_exit'] = {'t': 0.}
        empty = dict(HOLDING, ball_present=False, extension=0.)
        t = 0.
        while g.state == 'ALIGN_GRASP' and t < 40.:
            g.step(view(t, base, depth=depth, manipulator=empty))
            t += .5
        self.assertEqual(g.state, 'FLARES')
        self.assertLess(t, 32.)
        self.assertIn('not seen', g.task['reacquisition'])

    def test_listening_time_sets_the_wait_for_the_lamp(self):
        f = self.fsm(listen_time=120.)
        f.state, f.entered = 'LISTEN_ORDER', 0.
        lamp = np.asarray(ARENA['topside_xy'])
        f.step(view(1., (10., .45), yaw=math.pi))
        f.step(view(200., (10., .45), yaw=math.pi))
        self.assertEqual(f.state, 'LISTEN_ORDER')                            # a person is switching the lamp
        f.step(view(301., (10., .45), yaw=math.pi))
        self.assertNotEqual(f.state, 'LISTEN_ORDER')                         # bounded: 2 x 120 + 60 s

    def test_listen_order_moves_within_range_faces_the_lamp_and_gives_up_late(self):
        f = self.fsm()
        f.state, f.entered = 'LISTEN_ORDER', 0.
        far = np.array([21.3, 5.5])                                         # at the mat, 21 m from the lamp
        intent = f.step(view(1., far))
        goal = np.asarray(intent.goal, float)
        lamp = np.asarray(ARENA['topside_xy'])
        self.assertAlmostEqual(np.linalg.norm(goal - lamp), 16., delta=.05)
        self.assertGreater(np.linalg.norm(goal - far), 4.)
        yaw = math.atan2(*(lamp - goal)[::-1])
        t = 2.
        f.step(view(t, goal, yaw=yaw))
        while t < 33.5:                                                     # 30 s at 16 m
            t += .5
            intent = f.step(view(t, goal, yaw=yaw))
            self.assertEqual(f.state, 'LISTEN_ORDER')
        closer = np.asarray(intent.goal, float)
        self.assertAlmostEqual(np.linalg.norm(closer - lamp), 9., delta=.05)
        f.step(view(t + .5, closer, yaw=yaw, flare_order=['blue_flare', 'yellow_flare', 'red_flare']))
        self.assertEqual(f.state, 'FLARES')
        f.step(view(t + 1., closer, yaw=yaw, flare_order=['blue_flare', 'yellow_flare', 'red_flare']))
        self.assertEqual(f.flare_plan, ['blue_flare', 'yellow_flare', 'red_flare'])
        self.assertEqual(f.task['order_received'], 'B-Y-R')
        g = self.fsm(listen_time=5.)                                        # nothing decoded at all
        g.state, g.entered = 'LISTEN_ORDER', 0.
        t, position = 0., np.array([10., 0.])
        while g.state == 'LISTEN_ORDER' and t < 60.:
            intent = g.step(view(t, position, yaw=math.atan2(*(lamp - position)[::-1])))
            position = np.asarray(intent.goal, float) if g.state == 'LISTEN_ORDER' else position
            t += .5
        self.assertEqual(g.state, 'FLARES')
        self.assertTrue(g.memory['listened'])
        self.assertLess(SPECS['LISTEN_ORDER'][0], 120.)                     # bounded by its own timeout too

    def test_task_order_option(self):
        f = self.fsm()
        self.assertEqual(f._after_navigation(), 'SELECT_DRUM')
        g = self.fsm(task_order='flares_first')
        self.assertEqual(g._after_navigation(), 'LISTEN_ORDER')
        g.flare_plan, g.flare_index, g.state = ['red_flare'], 1, 'FLARES'
        g.step(view(1., (15., 0.)))
        self.assertEqual(g.state, 'SELECT_DRUM')                            # flares done: drums next
        g.task['acquisition'] = 'deposited'
        g.state = 'FLARES'
        g.step(view(2., (15., 0.)))
        self.assertEqual(g.state, 'GOTO_SQUARE')


class FloorPriorTests(unittest.TestCase):
    def test_floor_profile_along_the_pool_length(self):
        from auv_autonomy.geometry import DOWN_OPTICAL
        from auv_autonomy.vehicle import DOWN_CAMERA_MOUNT
        axis, s, depth = pool.floor_profile_start_frame(pool.START_ZONE_CENTRE)
        self.assertEqual(axis, 'y')
        self.assertEqual((CONFIG['floor_profile_axis'] if 'floor_profile_axis' in CONFIG else 'y'), 'y')
        self.assertAlmostEqual(floor_depth(s, depth, 0.), 2.0, places=3)          # start frame: main arena
        self.assertAlmostEqual(floor_depth(s, depth, 31.), 1.28, places=3)        # shallow end
        # ray pattern on the slope (start frame y = 20): every point lies on the profile
        for xy in ((5., 20.), (15., 0.), (2., 29.)):
            points = floor_points(1.0, np.eye(3), DOWN_OPTICAL, DOWN_CAMERA_MOUNT, s, depth, xy, axis='y')
            self.assertGreaterEqual(len(points), 5)
            camera = np.array([xy[0], xy[1], -1.0]) + np.asarray(DOWN_CAMERA_MOUNT)
            world = camera + (DOWN_OPTICAL @ points.T).T
            for point in world:
                self.assertAlmostEqual(point[2], -floor_depth(s, depth, point[1]), delta=.01)
        with self.assertRaises(ValueError):
            floor_points(1.0, np.eye(3), DOWN_OPTICAL, DOWN_CAMERA_MOUNT, s, depth, (0., 0.), axis='z')


if __name__ == '__main__':
    unittest.main()
