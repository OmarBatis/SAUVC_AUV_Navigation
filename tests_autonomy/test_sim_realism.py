"""Simulator realism layer (v3.1): water optics, AHRS errors, start-yaw randomization,
floor-line heading correction and underwater colour constancy."""
from pathlib import Path
import math
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
sys.path.insert(0, str(ROOT / 'src/object_detection_auv'))
from auv_autonomy.underwater_optics import (sample_water, OpticalScene, WaterCamera, FLOOR, WALL, SURFACE, PROP,
                                            WATER_PROFILES)
from auv_autonomy.ahrs_model import sample_imu, AhrsErrors
from auv_autonomy.environment import apply_environment
from auv_autonomy.floor_heading import FloorHeading, floor_line_angles, fold
from auv_autonomy.geometry import Camera, FRONT_OPTICAL, DOWN_OPTICAL, yaw_matrix, heading
from auv_autonomy.scenario import generate_layout, POOL_X, DRUM_RADIUS
from object_detection.colour import ColourClassifier, gray_world


def camera_matrix(width=400, height=300, hfov=1.3962634):
    f = width / 2 / math.tan(hfov / 2)
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.]])


def quiet(params):
    """Water parameters without random image content (noise, particles, bubbles, caustics)."""
    p = dict(params)
    p.update(read_noise=0., shot_noise=0., particles=0, bubble_rate=0., caustics=0., defocus=0., vignetting=0.,
             forward_scatter=0., auto_white_balance=False, wb_gains=[1., 1., 1.], shadow=None)
    return p


class WaterParameterTests(unittest.TestCase):
    def test_deterministic_per_seed_and_profile_ranges(self):
        a, b = sample_water(5, 'pool'), sample_water(5, 'pool')
        self.assertEqual(a, b)
        self.assertNotEqual(a, sample_water(6, 'pool'))
        self.assertIsNone(sample_water(5, 'clear'))
        spec = WATER_PROFILES['pool']
        for value, (low, high) in zip(a['beta'], spec['beta']):
            self.assertTrue(low <= value <= high)
        # red is absorbed fastest in every profile
        for profile in WATER_PROFILES:
            beta = sample_water(11, profile)['beta']
            self.assertGreater(beta[0], beta[1])
        with self.assertRaises(ValueError):
            sample_water(1, 'muddy')

    def test_environment_does_not_change_props_and_bounds_start_yaw(self):
        plain = generate_layout(17, 'full')
        layout = apply_environment(generate_layout(17, 'full'), 'pool', 'ahrs', 3.)
        self.assertEqual(plain['props'], layout['props'])
        self.assertLessEqual(abs(layout['environment']['spawn_yaw_deg']), 3.)
        self.assertAlmostEqual(math.degrees(layout['spawn_yaw']), layout['environment']['spawn_yaw_deg'])
        self.assertEqual(layout['odom_frame'], 'pool_aligned')
        qual = apply_environment(generate_layout(3, 'qualification'), 'clear', 'perfect', 3.)
        self.assertIsNone(qual['environment']['water'])
        self.assertIsNone(qual['environment']['imu'])
        # rotated hull stays clear of the start wall
        self.assertGreaterEqual(qual['spawn'][0], generate_layout(3, 'qualification')['spawn'][0])


class RangeImageTests(unittest.TestCase):
    def setUp(self):
        self.layout = generate_layout(1, 'full')
        self.scene = OpticalScene(self.layout)

    def test_floor_surface_and_wall_ranges(self):
        origin = np.array([-11., 0., -.6])
        d, kind = self.scene.ranges(origin, np.array([[0., 0., -1.], [0., 0., 1.], [-1., 0., 0.]], np.float32))
        floor = -1.4 + .05 - 11. * .032 * 0     # sloped floor: compare against the analytic intersection
        from auv_autonomy.scenario import floor_intersection
        self.assertAlmostEqual(float(d[0]), floor_intersection(origin, [0, 0, -1])[0], places=3)
        self.assertEqual(kind[0], FLOOR)
        self.assertAlmostEqual(float(d[1]), .6, places=4)
        self.assertEqual(kind[1], SURFACE)
        self.assertAlmostEqual(float(d[2]), POOL_X - 11., places=4)
        self.assertEqual(kind[2], WALL)
        del floor

    def test_drum_and_thin_flare(self):
        drum = next(p for p in self.layout['props'] if p['kind'] == 'red_drum')
        origin = np.array([drum['x'] - 2., drum['y'], drum['z'] + .15])
        d, kind = self.scene.ranges(origin, np.array([[1., 0., 0.]], np.float32))
        self.assertEqual(kind[0], PROP)
        self.assertAlmostEqual(float(d[0]), 2. - DRUM_RADIUS, places=3)
        flare = next(p for p in self.layout['props'] if p['kind'] == 'yellow_flare')
        origin = np.array([flare['x'] - 6., flare['y'], flare['z'] + .4])
        miss = np.array([[6., .02, 0.]]) / np.linalg.norm([6., .02, 0.])    # 2 cm beside the 8 mm rod
        d, kind = self.scene.ranges(origin, miss.astype(np.float32))
        self.assertNotEqual(kind[0], PROP)
        # a coarse range image (5 mrad rays) widens the rod so it cannot fall between rays
        d, kind = self.scene.ranges(origin, miss.astype(np.float32), pixel_angle=.005)
        self.assertEqual(kind[0], PROP)
        self.assertAlmostEqual(float(d[0]), 6., delta=.05)

    def test_balls_move_with_world_state(self):
        ball = self.layout['golf_balls'][0]
        origin = np.array([ball['x'] - 1., ball['y'], ball['z']])
        d, kind = self.scene.ranges(origin, np.array([[1., 0., 0.]], np.float32))
        self.assertEqual(kind[0], PROP)
        self.scene.update_objects({ball['name']: [ball['x'], ball['y'], -1.3, 0, 0, 0, 1]})
        d2, _ = self.scene.ranges(origin, np.array([[1., 0., 0.]], np.float32))
        self.assertGreater(float(d2[0]), float(d[0]) + .05)


class FormationTests(unittest.TestCase):
    def setUp(self):
        self.layout = generate_layout(1, 'full')
        self.scene = OpticalScene(self.layout)
        self.k = camera_matrix(160, 120)

    def render(self, params, x, colour=(200, 30, 30), seed=1, frames=6, omega=(0., 0., 0.)):
        cam = WaterCamera(params, self.k, 160, 120, FRONT_OPTICAL, [.18, 0., 0.], seed=seed, range_scale=1.)
        image = np.zeros((120, 160, 3), np.uint8)
        image[:] = colour
        for i in range(frames):
            out = cam.process(image, .2 * i, np.eye(3), np.array([x, 0., -.7]), self.scene, omega, [0., 0., 0.])
        return out, cam

    def test_red_fades_with_range(self):
        params = quiet(sample_water(3, 'pool'))
        near, _ = self.render(params, POOL_X - 1.4)        # far wall 1.2 m ahead
        far, _ = self.render(params, -8.)                  # far wall ~20 m ahead
        centre = (slice(50, 70), slice(70, 90))
        ratio = lambda img: img[centre][..., 0].mean() / max(1., img[centre][..., 1:].mean())
        self.assertGreater(ratio(near), 1.5)
        self.assertLess(ratio(far), .8)
        self.assertEqual(near.dtype, np.uint8)
        self.assertEqual(near.shape, (120, 160, 3))

    def test_reproducible_and_noisy(self):
        params = sample_water(4, 'pool')
        a, _ = self.render(params, 0., seed=4)
        b, _ = self.render(params, 0., seed=4)
        np.testing.assert_array_equal(a, b)
        self.assertGreater(float(np.std(a[40:80, 60:100, 1].astype(float))), .3)

    def test_motion_blur_grows_with_rate_and_dim_light_lengthens_exposure(self):
        params = quiet(sample_water(5, 'pool'))
        _, still = self.render(params, 0., omega=(0., 0., 0.))
        _, turning = self.render(params, 0., omega=(0., 0., .8))
        self.assertLess(still.stats['blur_px'], .75)
        # yaw rate -> horizontal image flow f * omega over the exposure time
        expected = self.k[0, 0] * .8 * turning.stats['exposure_ms'] * 1e-3
        self.assertAlmostEqual(turning.stats['blur_px'], expected, delta=.05 * expected)
        dim = quiet(sample_water(5, 'dim'))
        _, dark = self.render(dim, 0., colour=(60, 60, 60))
        _, bright = self.render(params, 0., colour=(60, 60, 60))
        self.assertGreater(dark.stats['exposure_ms'], bright.stats['exposure_ms'])

    def test_surface_window_is_bright_and_tir_is_veil(self):
        params = quiet(sample_water(6, 'pool'))
        k = camera_matrix(80, 60, 1.7453293)
        from auv_autonomy.geometry import UP_OPTICAL
        cam = WaterCamera(params, k, 80, 60, UP_OPTICAL, [.05, 0., .15], seed=6, range_scale=1.)
        grey = np.full((60, 80, 3), 25, np.uint8)        # Gazebo's background above the water
        for i in range(6):
            up = cam.process(grey, .2 * i, np.eye(3), np.array([-6., -3., -1.2]), self.scene)
        self.assertGreater(float(up[25:35, 35:45].mean()), float(grey.mean()) + 30)


class AhrsTests(unittest.TestCase):
    def test_heading_drift_and_tilt_bias(self):
        params = sample_imu(9, 'ahrs')
        self.assertEqual(params, sample_imu(9, 'ahrs'))
        self.assertIsNone(sample_imu(9, 'perfect'))
        model = AhrsErrors(dict(params, yaw_random_walk=0., yaw_noise=0., tilt_noise=0.), 9)
        r0, _, _ = model.apply(0., np.eye(3), [0, 0, 0], [0, 0, 9.81])
        r1, omega, accel = model.apply(600., np.eye(3), [0, 0, 0], [0, 0, 9.81])
        drift = math.degrees(heading(r1) - heading(r0))
        self.assertAlmostEqual(drift, math.degrees(params['yaw_rate']) * 600., places=6)
        self.assertLessEqual(abs(drift), .35 * 10 + 1e-9)
        tilt = math.degrees(math.acos(min(1., r1[2, 2])))
        self.assertLess(tilt, 4.)
        self.assertEqual(omega.shape, (3,))


class FloorHeadingTests(unittest.TestCase):
    def floor_image(self, angle, size=(300, 400), spacing=40):
        """Tile joints of a floor seen straight down; joints rotated by `angle` in the image."""
        h, w = size
        image = np.full((h, w), 170, np.uint8)
        c, s = math.cos(angle), math.sin(angle)
        for offset in range(-600, 601, spacing):
            for direction in ((c, s), (-s, c)):
                n = (-direction[1], direction[0])
                p0 = (w / 2 + n[0] * offset - direction[0] * 800, h / 2 + n[1] * offset - direction[1] * 800)
                p1 = (w / 2 + n[0] * offset + direction[0] * 800, h / 2 + n[1] * offset + direction[1] * 800)
                cv2.line(image, tuple(map(int, p0)), tuple(map(int, p1)), 60, 2, cv2.LINE_AA)
        return image

    def test_measures_rotation_of_floor_lines(self):
        cam = Camera(400, 300, camera_matrix(400, 300, 1.9199), [])
        rotation = DOWN_OPTICAL                       # level vehicle, heading 0
        for degrees in (-4., 0., 2.5):
            angles, lengths = floor_line_angles(self.floor_image(math.radians(degrees)), cam, rotation)
            self.assertGreaterEqual(len(angles), 3)
            median = math.degrees(float(np.median(angles)))
            self.assertAlmostEqual(abs(median), abs(degrees), delta=.6)

    def test_filter_converges_and_gates_outliers(self):
        f = FloorHeading()
        true_error = math.radians(3.)
        for i in range(30):
            residual = true_error + f.delta
            f.update(.2 * i, np.full(6, residual) + np.linspace(-.002, .002, 6), np.ones(6))
        self.assertAlmostEqual(f.delta, -true_error, delta=math.radians(.3))
        before = f.delta
        self.assertFalse(f.update(10., np.full(6, math.radians(20.)), np.ones(6)))
        self.assertFalse(f.update(10.2, np.full(2, 0.), np.ones(2)))          # too few lines
        self.assertEqual(f.delta, before)

    def test_fold(self):
        self.assertAlmostEqual(fold(math.radians(92.)), math.radians(2.))
        self.assertAlmostEqual(fold(math.radians(-88.)), math.radians(2.))


class FlareSizeGateTests(unittest.TestCase):
    def test_implied_height_separates_orange_from_task_flares_at_any_colour(self):
        from auv_autonomy.geometry import floor_object_range, implied_upright_height
        cam = Camera(400, 300, camera_matrix(400, 300), [])
        up = np.array([0., -1., 0.])                 # optical frame of a level front camera
        plane = (np.array([0., -1., 0.]), -1.3)      # floor 1.3 m below the camera: n.x = d
        f = cam.k[0, 0]
        for height, distance in ((1.5, 7.), (1.5, 3.5), (.843, 6.), (.843, 2.)):
            bottom_v = 150 + f * 1.3 / distance
            top_v = 150 + f * (1.3 - height) / distance
            bbox = (200., (bottom_v + top_v) / 2, 8., bottom_v - top_v)
            base, _, _ = floor_object_range(cam, bbox, up, plane, .03, 0., diameter_visible=False)
            implied = implied_upright_height(cam, bbox, up, base)
            self.assertAlmostEqual(implied, height, delta=.08 * height)
            self.assertEqual(implied > 1.17, height > 1.)


class FloorPriorTests(unittest.TestCase):
    def test_floor_points_match_the_surveyed_depth(self):
        from auv_autonomy.floor_model import floor_points, floor_depth
        profile_x, profile_depth = [0., 10., 30.], [1.4, 2.0, 2.0]
        self.assertAlmostEqual(floor_depth(profile_x, profile_depth, 5.), 1.7)
        pts = floor_points(.6, np.eye(3), DOWN_OPTICAL, [0., 0., -.15], profile_x, profile_depth, (20., 0.))
        self.assertEqual(len(pts), 9)
        centre = pts[4]
        self.assertAlmostEqual(float(centre[2]), 2.0 - .6 - .15, places=6)    # straight down to the floor
        # all points lie on the 2 m floor: depth of camera + ray
        world = (DOWN_OPTICAL @ pts.T).T + [20., 0., -.75]
        np.testing.assert_allclose(world[:, 2], -2.0, atol=1e-6)
        # on the slope the centre range follows the profile
        sloped = floor_points(.6, np.eye(3), DOWN_OPTICAL, [0., 0., -.15], profile_x, profile_depth, (5., 0.))
        self.assertAlmostEqual(float(sloped[4][2]), 1.7 - .75, delta=.01)


class ColourConstancyTests(unittest.TestCase):
    def test_gray_world_restores_red_under_cyan_cast(self):
        image = np.zeros((120, 160, 3), np.uint8)
        image[:] = (150, 130, 40)                  # BGR: cyan pool, fixed white balance
        cv2.rectangle(image, (70, 20), (90, 110), (70, 60, 95), -1)    # dark red rod under water
        classifier = ColourClassifier({'stable_frames': 1})
        raw = classifier.classify(image, [66, 16, 94, 114], 'Drum')
        balanced, gains = gray_world(image)
        self.assertGreater(gains[2], 1.5)          # red gain
        fixed = classifier.classify(balanced, [66, 16, 94, 114], 'Drum')
        self.assertNotEqual(raw.colour, 'red')
        self.assertEqual(fixed.colour, 'red')

    def test_gray_world_limits(self):
        image = np.zeros((40, 40, 3), np.uint8)
        image[:] = (200, 200, 6)
        _, gains = gray_world(image, (0.6, 3.0))
        self.assertLessEqual(gains.max(), 3.0)
        self.assertGreaterEqual(gains.min(), .6)


if __name__ == '__main__':
    unittest.main()
