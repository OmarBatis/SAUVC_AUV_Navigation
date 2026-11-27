"""Colour-based gate proposals (object_detection/gate_colour.py) and their path to a gate pose.

The learned detector scores a real-pool gate photo at ~0.9 but the simulated gate in the dark,
blue, grainy 400 x 300 frames of the competition pool at ~0.01 (v4.0.4 Gazebo screenshot), so
the vehicle never saw the gate. The synthetic frames below use the colours measured on that
frame: water HSV ~(101, 154, 168) above a lighter floor, red post ~(166, 116, 100), green post
~(84, 78, 109), black bands, grain."""
import json
import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/auv_autonomy'), str(ROOT / 'src/object_detection_auv')]
from object_detection.gate_colour import colour_gate_proposals  # noqa: E402
from auv_autonomy.geometry import Camera, gate_keypoints, gate_pose  # noqa: E402

W, H = 400, 300
FX = (W / 2) / math.tan(math.radians(40))
CAMERA = Camera(W, H, [[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1]], np.zeros(5))


def hsv_bgr(h, s, v):
    return [int(c) for c in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0]]


def scene(rods=(), seed=0, noise=7.):
    """Dark blue water above a lighter tiled floor; rods = (x, top, bottom, hsv, striped)."""
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = hsv_bgr(103, 160, 95)
    for y in range(int(.55 * H), H):                       # floor, lighter toward the camera
        img[y] = hsv_bgr(98, 120, int(150 + 60 * (y - .55 * H) / (.45 * H)))
    img[int(.75 * H):int(.75 * H) + 3] = hsv_bgr(110, 200, 90)    # a lane line
    for x, top, bottom, hsv, striped in rods:
        colour, black = hsv_bgr(*hsv), [35, 32, 30]
        for y in range(top, bottom):
            band = striped and (y - top) // 8 % 2 == 1
            img[y, x - 1:x + 2] = black if band else colour
    rng = np.random.default_rng(seed)
    return np.clip(img + rng.normal(0., noise, img.shape), 0, 255).astype(np.uint8)


RED, GREEN, YELLOW = (166, 120, 105), (84, 80, 112), (25, 150, 160)


def gate_scene(left=60, height=110, top=130, seed=0):
    right = left + int(round(height * 1.5423 / 1.5))
    img = scene([(left, top, top + height, RED, True), (right, top, top + height, GREEN, True)], seed)
    img[top - 2:top + 1, left:right + 1] = hsv_bgr(100, 40, 120)   # top bar
    return img, left, right


class GateColourTests(unittest.TestCase):
    def test_striped_gate_in_dark_blue_water_is_proposed_and_gives_a_pose(self):
        for seed, (left, height) in enumerate(((60, 110), (220, 70), (30, 160))):
            img, l, r = gate_scene(left, height, top=min(130, H - height - 20), seed=seed)
            boxes = colour_gate_proposals(img)
            self.assertTrue(boxes, (left, height))
            x0, y0, x1, y1 = boxes[0]['bbox']
            self.assertLess(x0, l)
            self.assertGreater(x1, r)
            box = ((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0)
            centre, normal, _ = gate_pose(CAMERA, gate_keypoints(img, box), 1.5423, 1.5, 0.,
                                          up_camera=np.array([0., -1., 0.]))
            expected = FX * 1.5 / height                    # range from the drawn post height
            self.assertAlmostEqual(centre[2] / expected, 1., delta=.15)
            self.assertGreater(abs(normal[2]), .9)          # seen square-on

    def test_lookalikes_are_not_a_gate(self):
        red_and_yellow = scene([(100, 130, 240, RED, False), (215, 130, 240, YELLOW, False)])
        self.assertEqual(colour_gate_proposals(red_and_yellow), [])      # flare rods: no green post
        self.assertEqual(colour_gate_proposals(scene([(100, 130, 240, RED, True)])), [])
        self.assertEqual(colour_gate_proposals(scene()), [])
        edge, l, r = gate_scene(left=6, height=110)                       # post 6 px from the edge: kept,
        x0, y0, x1, y1 = colour_gate_proposals(edge)[0]['bbox']           # box inside the localizer's margin
        self.assertGreaterEqual(x0, 2.)
        self.assertLess(x0, l)
        cut, _, _ = gate_scene(left=-40, height=110)                      # red post outside the image
        self.assertEqual(colour_gate_proposals(cut), [])
        short = scene([(100, 130, 240, RED, True), (215, 200, 240, GREEN, True)])   # 110 vs 40 px posts
        self.assertEqual(colour_gate_proposals(short), [])

    def test_pipeline_adds_the_gate_when_the_learned_detector_misses_it(self):
        from object_detection import pipeline
        from object_detection.colour import ColourClassifier
        share = ROOT / 'src/object_detection_auv/object_detection'
        config = dict(json.loads((share / 'config/colour.json').read_text()), thin_flare_evidence=True,
                      white_balance='gray_world', method='water_contrast',
                      model_path=str(share / 'config/colour_model.json'), recover_blue_flares=False,
                      bridge_uncertain_colour=True)
        p = object.__new__(pipeline.ShapeColourPipeline)
        p.classifier, p.temporal, p.confidence = ColourClassifier(config), {}, .3
        p._detect = lambda image, confidence: []                    # YOLO: nothing (score ~0.01)
        img, _, _ = gate_scene()
        records = p.process(img, 'front', 1.)
        self.assertEqual([r['shape'] for r in records], ['Gate'])
        self.assertEqual(records[0]['source'], 'colour_posts')
        self.assertEqual(p.process(img, 'down', 1.1), [])               # never from the down camera
        p._detect = lambda image, confidence: [{'shape': 'Gate', 'confidence': .8, 'bbox': [50., 120., 180., 250.]}]
        records = p.process(img, 'front', 1.2)
        self.assertEqual(len(records), 1)                               # the learned box is kept, no duplicate
        self.assertNotIn('source', records[0])


    def test_post_tops_give_the_pose_when_the_feet_are_out_of_the_image(self):
        from auv_autonomy.geometry import gate_pose_from_tops
        obj = np.array([[-.77115, -.75, 0], [-.77115, .75, 0], [.77115, .75, 0], [.77115, -.75, 0]])
        up = np.array([0., -1., 0.])
        for yaw_deg, centre in ((10., (.4, 1.2, 3.)), (-20., (-.6, 1.1, 2.4)), (0., (0., -.95, 3.5))):
            yaw = math.radians(yaw_deg)
            r = np.array([[math.cos(yaw), 0, math.sin(yaw)], [0, 1, 0], [-math.sin(yaw), 0, math.cos(yaw)]])
            pix, _ = cv2.projectPoints(obj, cv2.Rodrigues(r)[0], np.array(centre), CAMERA.k, CAMERA.d)
            c, n, _ = gate_pose_from_tops(CAMERA, pix.reshape(4, 2), 1.5423, 1.5, up)
            np.testing.assert_allclose(c, centre, atol=1e-6)
            np.testing.assert_allclose(n, r[:, 2], atol=1e-6)
        pix, _ = cv2.projectPoints(obj, np.zeros(3), np.array([0., .75, 3.]), CAMERA.k, CAMERA.d)   # bar on the horizon
        with self.assertRaises(ValueError):
            gate_pose_from_tops(CAMERA, pix.reshape(4, 2), 1.5423, 1.5, up)

    def test_keypoints_fall_back_to_water_contrast_when_the_red_band_misses_the_post(self):
        from auv_autonomy.geometry import _gate_keypoints_hsv
        red_160 = (150, 120, 105)                         # big-pool red post: below the HSV red band (168-180)
        left, right, top, height = 80, 80 + 113, 120, 110
        img = scene([(left, top, top + height, red_160, True), (right, top, top + height, GREEN, True)])
        box = ((left + right) / 2, top + height / 2, right - left + 16, height + 12)
        with self.assertRaises(ValueError):
            _gate_keypoints_hsv(img, box)
        kp = gate_keypoints(img, box)
        np.testing.assert_allclose(kp[:, 0], [left, left, right, right], atol=2.)
        np.testing.assert_allclose(kp[:, 1], [top, top + height - 1, top + height - 1, top], atol=4.)   # black end bands included
        centre, _, _ = gate_pose(CAMERA, kp, 1.5423, 1.5, 0., up_camera=np.array([0., -1., 0.]))
        self.assertAlmostEqual(centre[2] / (FX * 1.5 / height), 1., delta=.1)

    def test_box_sightings_confirm_a_fitted_gate_without_moving_it(self):
        from auv_autonomy.tracking import TargetTracker
        from auv_autonomy.models import Target
        tracker = TargetTracker(max_age=600., process_noise=5e-4, confirm_hits=3, tentative_age=4., informative_sigma=1.5)
        fit = Target('gate', [11., 0., -1.25], np.eye(3) * .15 ** 2, 1., normal=[1., 0., 0.],
                     method='gate_structural_keypoints_pnp')
        tracker.update([fit], 1.)
        for k, t in enumerate((1.5, 2.0)):
            box = Target('gate', [11.3, .2, -1.2], np.eye(3) * .4 ** 2, t, method='gate_bbox_approx')
            tracks = tracker.update([box], t)
        gate, = tracks
        self.assertEqual(gate.hits, 3)                    # confirmed: 1 fit + 2 boxes where it was fitted
        self.assertEqual(gate.stamp, 1.)                  # no fresher geometry claimed
        np.testing.assert_allclose(gate.position, [11., 0., -1.25])
        self.assertEqual(len(tracker.update([], 9.)), 1)  # confirmed tracks outlive the 4 s tentative age


if __name__ == '__main__':
    unittest.main()
