"""Randomized layouts respect the SAUVC 2027 rule profile (rulebook 2027.4.1, Figure 5 pool) — SIMULATION ONLY."""
from pathlib import Path
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy import scenario as sc
from auv_autonomy import pool
from auv_autonomy.vehicle import HULL_LENGTH

SIM = ROOT / 'src/simple_auv_simulation'


class LayoutRuleTests(unittest.TestCase):
    def layouts(self, n=40):
        return [sc.generate_layout(seed) for seed in range(100, 100 + n)]

    def test_props_have_rule_dimensions(self):
        layout = sc.generate_layout(1)
        kinds = {}
        for p in layout['props']:
            kinds.setdefault(p['kind'], []).append(p)
        self.assertAlmostEqual(sc.GATE_CLEAR_WIDTH, 1.50)
        self.assertAlmostEqual(kinds['gate'][0]['height'], 1.50)
        self.assertAlmostEqual(kinds['orange_flare'][0]['radius'] * 2, .15)
        self.assertAlmostEqual(kinds['orange_flare'][0]['height'], 1.50)
        for colour in ('red', 'yellow', 'blue'):
            flare = kinds[colour + '_flare'][0]
            self.assertAlmostEqual(flare['height'], .80)
            self.assertAlmostEqual(flare['radius'] * 2, .016)
        self.assertEqual(len(kinds['red_drum']), 3)
        self.assertEqual(len(kinds['blue_drum']), 1)
        for d in kinds['red_drum'] + kinds['blue_drum']:
            self.assertAlmostEqual(d['radius'] * 2, .60)
            self.assertAlmostEqual(d['height'], .30)
        zone = layout['target_zone']
        self.assertEqual((zone['length'], zone['width']), (8., 2.))
        self.assertAlmostEqual(layout['surfacing_square']['size'], 2.0)
        ball = layout['payload_ball']
        self.assertTrue(.035 <= 2 * ball['radius'] <= .045 and ball['mass'] <= .200)
        self.assertLessEqual(abs(layout['pinger_frequency_hz'] - 45000.), 1000.)   # ULB-362B/45: +-1 kHz

    def test_randomized_placements_stay_legal(self):
        for layout in self.layouts():
            props = {p['name']: p for p in layout['props']}
            gate = props['gate']
            self.assertTrue(11. < gate['x'] - layout['start_wall_x'] < 13.5, 'gate ~12 m from the start')
            orange = props['orange_flare']
            self.assertTrue(4. <= orange['x'] - layout['start_wall_x'] <= 8., 'orange zone 4-8 m')
            self.assertLess(orange['x'], gate['x'])
            drums = [p for p in layout['props'] if p['kind'] in ('red_drum', 'blue_drum')]
            zone = layout['target_zone']
            c, s = math.cos(-zone['yaw']), math.sin(-zone['yaw'])
            for d in drums:
                local = np.array([[c, -s], [s, c]]) @ (np.array([d['x'], d['y']]) - zone['center'])
                self.assertLessEqual(abs(local[0]) + d['radius'], zone['width'] / 2 + 1e-6)
                self.assertLessEqual(abs(local[1]) + d['radius'], zone['length'] / 2 + 1e-6)
            pingers = [d for d in drums if d.get('pinger')]
            self.assertEqual(len(pingers), 1)
            self.assertEqual(pingers[0]['kind'], 'red_drum')
            flares = [p for p in layout['props'] if p['kind'] in ('red_flare', 'yellow_flare', 'blue_flare')]
            for i, a in enumerate(flares):
                for b in flares[i + 1:]:
                    self.assertGreaterEqual(math.hypot(a['x'] - b['x'], a['y'] - b['y']), 1.6 - 1e-9)
            self.assertIn(layout['flare_order'], sc.FLARE_ORDERS)
            self.assertEqual(len(layout['golf_balls']), 3)

    def test_all_six_flare_orders_and_pinger_assignments_occur(self):
        orders = {sc.generate_layout(s)['flare_order'] for s in range(200, 260)}
        self.assertEqual(orders, set(sc.FLARE_ORDERS))
        for order in sc.FLARE_ORDERS:
            self.assertEqual(sc.generate_layout(7, flare_order=order)['flare_order'], order)
        with self.assertRaises(ValueError):
            sc.generate_layout(7, flare_order='R-R-B')
        slots = set()
        for s in range(300, 360):
            layout = sc.generate_layout(s)
            drums = [p for p in layout['props'] if p['kind'] in ('red_drum', 'blue_drum')]
            slots.add(next(i for i, d in enumerate(drums) if d.get('pinger')))
        self.assertGreaterEqual(len(slots), 3)

    def test_qualification_layout(self):
        # Figure 5: qualification lanes at the shallow end (y = +25 m wall), gate ~10 m from the
        # start wall in the vehicle's lane; the vehicle starts facing away from that wall.
        for seed in range(4, 24):
            layout = sc.generate_layout(seed, 'qualification')
            gate = layout['props'][0]
            self.assertEqual(gate['kind'], 'qualification_gate')
            self.assertAlmostEqual(pool.Y_HALF - gate['y'], pool.QUAL_GATE_DISTANCE, delta=.3 + 1e-9)
            self.assertLess(abs(gate['x'] - layout['spawn'][0]), .4 + 1e-9)     # in the vehicle's lane
            self.assertAlmostEqual(gate['width'], 1.50)
            self.assertAlmostEqual(gate['depth'], 1.00)
            self.assertAlmostEqual(gate['yaw'], -math.pi / 2)                   # passed in -y (away from the wall)
        # vehicle starts touching the starting-line wall section (rear 4 mm away), facing -y
        self.assertLess(pool.Y_HALF - (layout['spawn'][1] + HULL_LENGTH / 2), .01)
        self.assertAlmostEqual(layout['spawn_yaw'], -math.pi / 2)
        self.assertGreater(pool.floor_depth(layout['spawn'][1]), 1.27)          # 1.28 m shallow end
        self.assertIsNone(layout['flare_order'])

    def test_world_keeps_original_pool_and_adds_physical_task_objects(self):
        layout = sc.generate_layout(9)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'world.sdf'
            sc.write_world(SIM / 'worlds/sauvc_2027.world', SIM / 'models', path, layout)
            world = ET.parse(path).getroot().find('world')
            self.assertEqual([i.findtext('uri') for i in world.findall('include')], ['model://sauvc_pool_2027'])
            self.assertEqual(world.findtext('include/name'), 'competition_pool_model')   # referee contact names
            plugin_names = [p.get('name') for p in world.iter('plugin')]
            self.assertIn('sauvc::WorldMonitor', plugin_names)
            self.assertGreaterEqual(plugin_names.count('sauvc::HydrodynamicBody'), 4)   # 3 golf + payload
            qual = Path(tmp) / 'qual.sdf'
            sc.write_world(SIM / 'worlds/sauvc_2027.world', SIM / 'models', qual, sc.generate_layout(4, 'qualification'))
            gate = ET.parse(qual).getroot().find("world/model[@name='qualification_gate']")
            links = {v.get('name') for v in gate.iter('collision')}
            self.assertTrue({'post_port', 'post_starboard', 'bottom_bar'} <= links)

    def test_stress_test_world_options_are_explicit(self):
        layout = sc.generate_layout(9)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'plain.sdf'
            sc.write_world(SIM / 'worlds/sauvc_2027.world', SIM / 'models', path, layout, floor_texture='plain', light_scale=.5)
            world = ET.parse(path).getroot().find('world')
            self.assertEqual(world.findtext('include/uri'), 'model://sauvc_pool_2027_plain')   # untextured floor
            # textured pool: SDF PBR albedo maps on the floor / wall meshes; plain variant: none
            textured = (SIM / 'models/sauvc_pool_2027/model.sdf').read_text()
            self.assertEqual(textured.count('<albedo_map>'), 15)          # lane, end, tile, wall, target x 3
            self.assertNotIn('<albedo_map>', (SIM / 'models/sauvc_pool_2027_plain/model.sdf').read_text())
            self.assertEqual(world.findtext('light/diffuse'), '0.35 0.35 0.35 1')

    def test_unmapped_obstacle_option_keeps_the_nominal_layout(self):
        for seed in range(300, 320):
            nominal = sc.generate_layout(seed)
            stress = sc.generate_layout(seed, extra_obstacle=True)
            extra = [p for p in stress['props'] if p['kind'] == 'unknown_obstacle']
            self.assertEqual(len(extra), 1)
            rest = [p for p in stress['props'] if p['kind'] != 'unknown_obstacle']
            self.assertEqual(rest, nominal['props'])
            self.assertEqual(stress['flare_order'], nominal['flare_order'])
            self.assertEqual(stress['pinger_drum'], nominal['pinger_drum'])
            o = extra[0]
            for p in rest:
                if p['kind'] not in ('gate', 'surfacing_square'):
                    self.assertGreaterEqual(math.hypot(o['x'] - p['x'], o['y'] - p['y']), 1.4)
            gate = next(p for p in rest if p['kind'] == 'gate')
            self.assertGreater(math.hypot(o['x'] - gate['x'], o['y'] - gate['y']), 2.5)
            self.assertLess(o['x'], stress['target_zone']['center'][0] - 2.5)
            # a full-height column that the obstacle sonar model sees
            self.assertTrue(any(abs(c[0][0] - o['x']) < 1e-9 for c in sc.obstacle_columns(stress)))

    def test_sensor_models_see_rule_sized_props(self):
        layout = sc.generate_layout(11)
        flare = next(p for p in layout['props'] if p['kind'] == 'red_flare')
        position = np.array([flare['x'] - 1.5, flare['y'], flare['z'] + .4])
        angles = np.linspace(-np.pi, np.pi, 181)
        ranges = sc.horizontal_scan(position, np.eye(3), layout, angles, rng=np.random.default_rng(1), noise=0.)
        ahead = ranges[np.abs(angles) < math.radians(3)]
        self.assertTrue(np.any(np.abs(ahead - (1.5 - .008)) < .03), 'thin flare seen by a 2 deg beam')


if __name__ == '__main__':
    unittest.main()
