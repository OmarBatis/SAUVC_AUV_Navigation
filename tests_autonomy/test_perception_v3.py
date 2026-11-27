"""Perception, ranging, acoustics association, communication and vehicle geometry (v3)."""
from pathlib import Path
import math
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/auv_autonomy'))
from auv_autonomy.acoustics import BearingAssociation, synthesize, detect_bearing, HYDROPHONES_V3
from auv_autonomy.comms import encode_order, decode_frame, normalise_order, order_labels, VALID_ORDERS
from auv_autonomy.geometry import Camera, FRONT_OPTICAL, DOWN_OPTICAL, floor_object_range, upright_range
from auv_autonomy import task_perception as tp
from auv_autonomy.vehicle import (ClawState, lowest_point_base_z, tcp_base, footprint_corners, base_xy_for_tool,
                                  tool_world_xy, CLAW_TRAVEL, HULL_LENGTH, HULL_WIDTH)
from auv_autonomy.sonar_vo import SonarVisualOdometry

ZONE = {'center': [21.7, 0.], 'length': 8., 'width': 2., 'margin': 1.5}


def camera(width=400, height=300, hfov=1.9199):
    f = width / 2 / math.tan(hfov / 2)
    return Camera(width, height, [[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], [])


class AssociationTests(unittest.TestCase):
    def bearings(self, source, sigma=.04, n=40, seed=3):
        a = BearingAssociation(zone=ZONE)
        rng = np.random.default_rng(seed)
        for i, x in enumerate(np.linspace(4., 13., n)):
            origin = np.array([x, 4. * i / n])
            d = source - origin
            angle = math.atan2(d[1], d[0]) + rng.normal(0., sigma)
            a.add(origin, [math.cos(angle), math.sin(angle)], .07, float(i))
        return a

    def test_a_lone_wrong_drum_cannot_win_against_the_zone_alternative(self):
        a = self.bearings(np.array([21.5, -.9]))
        result = a.posterior([(26, np.array([21.8, 3.2]), .4)])
        self.assertTrue(result['ambiguous'])
        self.assertGreater(result['unmapped'], .9)

    def test_the_pinger_drum_wins_once_mapped(self):
        a = self.bearings(np.array([21.5, -.9]))
        drums = [(26, np.array([21.8, 3.2]), .4), (33, np.array([21.5, -.9]), .4), (35, np.array([22., 1.3]), .4)]
        result = a.posterior(drums)
        self.assertFalse(result['ambiguous'])
        self.assertEqual(result['best'], 33)

    def test_no_bearings_is_explicitly_ambiguous(self):
        result = BearingAssociation(zone=ZONE).posterior([(1, np.array([21., 0.]), .2)])
        self.assertTrue(result['ambiguous'])
        self.assertEqual(result['unmapped'], 1.)

    def test_out_of_band_interferer_does_not_bias_bearing(self):
        source = np.array([6., 2., -1.])
        # v3 four-element array (carrier phase); the Octagon pair: test_octagon_systems.py
        clean = detect_bearing(synthesize(source, [0, 0, -.6], np.eye(3), rng=np.random.default_rng(1), snr_db=25.,
                                          array=HYDROPHONES_V3), 192000)
        noisy = detect_bearing(synthesize(source, [0, 0, -.6], np.eye(3), rng=np.random.default_rng(1), snr_db=25.,
                                          interference=(40000., 1.), array=HYDROPHONES_V3), 192000)
        self.assertTrue(clean.valid and noisy.valid)
        az = lambda d: math.atan2(d[1], d[0])
        self.assertLess(abs(az(clean.direction) - az(noisy.direction)), math.radians(2.))


class RangingTests(unittest.TestCase):
    def drum_box(self, cam, distance, lateral=.3, cam_z=-.33, floor=-1.45):
        pts = np.array([[distance + .3 * math.cos(a), lateral + .3 * math.sin(a), z - cam_z]
                        for a in np.linspace(0, 2 * math.pi, 72) for z in (floor, floor + .3)]) @ FRONT_OPTICAL
        pix = cam.project(pts)
        (x0, y0), (x1, y1) = pix.min(axis=0), pix.max(axis=0)
        return ((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0)

    def test_floor_contact_ranging_beats_box_height_for_drums(self):
        cam = camera()
        up = FRONT_OPTICAL.T @ np.array([0, 0, 1.])
        plane = (FRONT_OPTICAL.T @ np.array([0, 0, 1.]), -1.45 + .33)
        for distance in (2., 3., 5.):
            box = self.drum_box(cam, distance)
            truth = np.array([distance, .3, -1.45 + .15 + .33])
            centre, cov, cues = floor_object_range(cam, box, up, plane, .3, .3)
            self.assertLess(np.linalg.norm(FRONT_OPTICAL @ centre - truth), .05 + .01 * distance)
            old, _ = upright_range(cam, box, .3, up)
            self.assertGreater(np.linalg.norm(FRONT_OPTICAL @ old - truth), np.linalg.norm(FRONT_OPTICAL @ centre - truth))

    def test_near_side_uncertainty_grows_with_range_and_far_targets_are_refused(self):
        cam = camera()
        up = FRONT_OPTICAL.T @ np.array([0, 0, 1.])
        plane = (FRONT_OPTICAL.T @ np.array([0, 0, 1.]), -1.45 + .33)
        sigmas = []
        for distance in (2., 4., 6.):
            _, cov, _ = floor_object_range(cam, self.drum_box(cam, distance), up, plane, .3, .3)
            sigmas.append(math.sqrt(np.linalg.eigvalsh(cov).max()))
        self.assertTrue(sigmas[0] < sigmas[1] < sigmas[2])
        with self.assertRaises(ValueError):
            floor_object_range(cam, self.drum_box(cam, 12.), up, plane, .3, .3)

    def test_near_side_two_sigma_bound_is_consistent_with_the_input_noise(self):
        # Monte Carlo with the benchmark's perturbations (box edges 1.5 px, floor offset
        # 2 cm, floor slope 1.5 deg): the true range lies nearer than (estimate - 2 sigma)
        # for only a few percent of the samples (Gaussian: 2.3 %). With the previous
        # half-perturbation rule it was 6-31 %.
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
        import benchmark_components as bc
        rows = bc.ranging(25, np.random.default_rng(11))
        unsafe = sum(r['unsafe_fraction'] * (r['trials'] - r['refused']) for r in rows)
        samples = sum(r['trials'] - r['refused'] for r in rows)
        self.assertLess(unsafe / samples, .06)


class TaskPerceptionTests(unittest.TestCase):
    def test_rod_colour_uses_the_colour_constant_frame(self):
        """Under a blue-green water cast a red rod below a golf ball reads blue in the raw frame
        (validation/water_model/golf_ball_rod_colour.txt: 12 sightings on red-flare frames, raw red 1x,
        blue 4x; grey world red 9x, never blue). Mission run int21 rejected the correct red flare
        after such a reading."""
        import sys as _sys
        _sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/object_detection_auv'))
        from object_detection.colour import gray_world
        cam = camera()
        image = np.full((300, 400, 3), (120, 110, 40), np.uint8)    # water background (BGR)
        cv2.rectangle(image, (197, 160), (203, 290), (95, 70, 70), -1)   # red rod seen through the cast
        cv2.circle(image, (200, 150), 8, (238, 238, 228), -1)            # white golf ball on top
        raw = tp.golf_balls(image, cam)
        self.assertEqual(len(raw), 1)
        self.assertNotEqual(raw[0].flare_colour, 'red')
        balanced = tp.golf_balls(image, cam, colour_image=gray_world(image)[0])
        self.assertEqual(len(balanced), 1)
        self.assertEqual(balanced[0].flare_colour, 'red')
        np.testing.assert_allclose(balanced[0].position, raw[0].position)   # detection itself unchanged

    def test_overhead_drum_disc_gives_metric_rim_centre(self):
        cam = camera()
        up = DOWN_OPTICAL.T @ np.array([0, 0, 1.])
        image = np.full((300, 400, 3), (160, 150, 20), np.uint8)
        f = cam.k[0, 0]
        r = int(round(f * .3 / .8))                                # rim plane 0.8 m below the camera
        cv2.circle(image, (200, 150), r, (180, 30, 5), -1)        # blue drum (BGR) on the optical axis
        found = tp.overhead_drums(image, cam, up)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0]['label'], 'blue_drum')
        self.assertAlmostEqual(float(found[0]['rim_position'][2]), .8, delta=.02)

    def test_lane_lines_are_rejected_and_rim_arcs_cut_by_the_border_are_fitted(self):
        cam = camera()
        up = DOWN_OPTICAL.T @ np.array([0, 0, 1.])
        image = np.full((300, 400, 3), (160, 150, 20), np.uint8)
        cv2.rectangle(image, (180, 0), (210, 299), (120, 30, 10), -1)       # dark-blue lane line
        self.assertEqual(tp.overhead_drums(image, cam, up), [])
        f = cam.k[0, 0]
        r = f * .3 / .25                                                     # rim 0.25 m below: overfills
        ring = np.full((300, 400, 3), (60, 120, 60), np.uint8)
        cv2.circle(ring, (200, 130), int(round(r)), (10, 12, 170), -1)
        cv2.circle(ring, (200, 130), int(round(r * .55)), (60, 120, 60), -1) # visible interior
        found = tp.overhead_drums(ring, cam, up)
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0]['radius_px'], r, delta=3.)
        self.assertAlmostEqual(float(found[0]['rim_position'][2]), .25, delta=.01)

    def test_payload_ball_on_measured_plane(self):
        cam = camera()
        image = np.full((300, 400, 3), (160, 150, 20), np.uint8)
        f = cam.k[0, 0]
        radius_px = f * .02 / .6
        cv2.circle(image, (200, 150), max(2, int(round(radius_px))), (160, 30, 200), -1)
        balls = tp.payload_balls(image, cam, plane=(np.array([0., 0., 1.]), .62))
        self.assertTrue(balls)
        self.assertAlmostEqual(float(balls[0].position[2]), .60, delta=.02)

    def test_square_template_fit_from_markers(self):
        pts = np.array([[x, y] for x in (-1., 0., 1.) for y in (-1., 0., 1.) if x or y]) + [3., -1.]
        fit = tp.fit_square(pts + np.random.default_rng(1).normal(0, .02, pts.shape))
        self.assertIsNotNone(fit)
        np.testing.assert_allclose(fit[0], [3., -1.], atol=.05)


    def test_marker_points_reject_wall_fragments_and_keep_markers(self):
        cam = camera(hfov=1.3962634)
        f = cam.k[0, 0]
        level = FRONT_OPTICAL                        # level camera, base x forward
        camera_z, plane_z = -.80, -.30
        markers = [np.array([x, y, plane_z - camera_z]) for x, y in ((1.5, .73), (1.5, -.26), (2.5, .73), (3.5, -.26))]
        blobs = []
        for m in markers:
            u, v = cam.project([level.T @ m])[0]
            blobs.append({'u': u, 'v': v, 'r': f * .072 / np.linalg.norm(m), 'area': 100})
        # a run of small fragments along the top edge of a blue wall band (4 cm apart, 2-3 px)
        for k in range(5):
            m = np.array([2.2, -.3 - .04 * k, plane_z - camera_z])
            u, v = cam.project([level.T @ m])[0]
            blobs.append({'u': u, 'v': v, 'r': 2.5, 'area': 8})
        points = tp.marker_points(blobs, cam, level, camera_z, plane_z)
        self.assertEqual(len(points), 4)
        np.testing.assert_allclose(sorted(points[:, 0]), [1.5, 1.5, 2.5, 3.5], atol=1e-6)
        # without the size check every fragment would be a 'marker'
        self.assertEqual(len(tp.markers_on_plane(blobs, cam, level, camera_z, plane_z)), 9)

    def test_single_marker_corrects_a_square_estimate_with_known_yaw(self):
        truth, yaw = np.array([3., -1.]), .08
        c, s = math.cos(yaw), math.sin(yaw)
        marker = truth + np.array([[c, -s], [s, c]]) @ np.array([1., 0.])       # one mid-side marker overhead
        refined = tp.refine_square_centre(truth + [.25, -.18], yaw, [marker])
        self.assertIsNotNone(refined)
        np.testing.assert_allclose(refined[0], truth, atol=1e-9)
        self.assertEqual(refined[2], 1)
        # an estimate off by more than the gate cannot be corrected (no wrong association)
        self.assertIsNone(tp.refine_square_centre(truth + [.5, .2], yaw, [marker]))

class CommsAndVehicleTests(unittest.TestCase):
    def test_all_six_orders_round_trip_and_corruption_is_rejected(self):
        self.assertEqual(len(VALID_ORDERS), 6)
        for order in VALID_ORDERS:
            frame = encode_order(order)
            self.assertEqual(decode_frame(frame), order)
            self.assertEqual(len(order_labels(order)), 3)
            corrupted = frame[:8] + ('X' if frame[8] != 'X' else 'Y') + frame[9:]
            with self.assertRaises(ValueError):
                decode_frame(corrupted)
        with self.assertRaises(ValueError):
            normalise_order('R-R-B')

    def test_claw_geometry_and_tool_alignment(self):
        # XYZ Octagon winch: rope exit (-0.153, 0, -0.200), 1 cm eye bolt + 2 cm electromagnet;
        # stowed, the magnet face (-0.230) is the lowest point; with the ball, the ball bottom.
        from auv_autonomy.vehicle import CLAW_AXIS, HOOK_LENGTH, MAGNET_HEIGHT, BALL_RADIUS, HULL_BOTTOM_Z
        face = CLAW_AXIS[2] - HOOK_LENGTH - MAGNET_HEIGHT
        self.assertAlmostEqual(lowest_point_base_z(ClawState()), min(face, HULL_BOTTOM_Z), places=6)
        self.assertAlmostEqual(lowest_point_base_z(ClawState(holding_ball=True, magnetic=True)), face - 2 * BALL_RADIUS,
                               places=6)
        self.assertLess(lowest_point_base_z(ClawState(extension=CLAW_TRAVEL)), -.9)
        np.testing.assert_allclose(tcp_base(0.)[:2], CLAW_AXIS[:2], atol=1e-9)    # tool point on the rope axis
        self.assertLess(tcp_base(0.)[2], face)
        for yaw in (0., .7, -2.):
            base = base_xy_for_tool([5., 1.], yaw)
            np.testing.assert_allclose(tool_world_xy(base, yaw), [5., 1.], atol=1e-9)
        corners = footprint_corners([0., 0.], 0.)
        np.testing.assert_allclose(np.abs(corners).max(axis=0), [HULL_LENGTH / 2, HULL_WIDTH / 2])


class VisualOdometryRobustnessTests(unittest.TestCase):
    def test_bright_object_does_not_suppress_faint_texture_features(self):
        rng = np.random.default_rng(3)
        gray = (110 + 6 * cv2.GaussianBlur(rng.normal(size=(300, 400)), (0, 0), 1.5)).clip(0, 255).astype(np.uint8)
        vo = SonarVisualOdometry()
        base = len(vo._detect(gray))
        cv2.circle(gray, (250, 200), 14, 255, -1)
        with_ball = len(vo._detect(gray))
        self.assertGreater(with_ball, .8 * base)

    def test_stripe_aliasing_is_rejected_by_the_prediction_gate(self):
        # Periodic stripes (3 px period) shifted by exactly one period look static to KLT;
        # with a measured velocity the per-feature innovation gate rejects the alias.
        cam = Camera(400, 300, [[140., 0, 200], [0, 140., 150], [0, 0, 1]], [])
        x = np.arange(400)
        stripes = (127 + 100 * np.sign(np.sin(2 * np.pi * x / 3.))).astype(np.uint8)
        noise = np.random.default_rng(1).integers(0, 40, (300, 400)).astype(np.uint8)
        frame = np.clip(np.tile(stripes, (300, 1)).astype(int) + cv2.GaussianBlur(noise, (0, 0), 3), 0, 255).astype(np.uint8)
        points = np.array([[u, v, .7] for u in (-.3, 0, .3) for v in (-.3, 0, .3)])
        vo = SonarVisualOdometry()
        vo.process(frame, cam, np.eye(3), points, 1.)
        vo.velocity[:] = [.0, .0, 0.]
        vo.velocity_var = .005 ** 2
        vo.last_good = 1.
        shifted = np.roll(frame, 3, axis=1)                         # true motion = 3 px
        xy, velocity, valid, count, reason, _ = vo.process(shifted, cam, np.eye(3), points, 1.0667)
        if valid and not vo.coasting:
            # Either the alias is rejected (invalid/coasting) or the true 3 px motion is measured.
            self.assertGreater(abs(xy[0]) + abs(xy[1]), .01)


if __name__ == '__main__':
    unittest.main()
