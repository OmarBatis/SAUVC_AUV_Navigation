"""Operator tools under scripts/ (no ROS graph needed: ROS modules are stubbed)."""
import importlib.util
import json
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def load_detection_viewer():
    stubs = {name: types.ModuleType(name) for name in
             ('rclpy', 'rclpy.node', 'rclpy.qos', 'cv_bridge', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg')}
    stubs['rclpy.node'].Node = object
    stubs['rclpy.qos'].qos_profile_sensor_data = None
    stubs['cv_bridge'].CvBridge = object
    stubs['sensor_msgs.msg'].Image = object
    stubs['std_msgs.msg'].String = object
    spec = importlib.util.spec_from_file_location(
        'detection_viewer', ROOT / 'src/auv_autonomy/auv_autonomy/detection_viewer.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


class DetectionViewerTests(unittest.TestCase):
    def test_boxes_from_the_detector_result_are_drawn_and_bad_records_skipped(self):
        viewer = load_detection_viewer()
        image = np.zeros((300, 400, 3), np.uint8)
        objects = [{'bbox': [40.2, 60., 120., 200.], 'shape': 'Gate', 'colour': {'colour': 'red'}, 'confidence': .91},
                   {'bbox': None, 'shape': 'Flare'},                       # malformed: skipped, no exception
                   {'bbox': [300, 100, 350, 280], 'shape': 'Flare', 'colour': {}, 'confidence': .5}]
        out = viewer.draw(image, objects, 'front t=1.0 s')
        self.assertEqual(out.shape, image.shape)
        self.assertFalse(image.any())                                    # input frame untouched
        self.assertEqual(tuple(out[130, 40]), viewer.PALETTE['red'])      # left edge of the red box
        self.assertEqual(tuple(out[190, 300]), viewer.PALETTE['unknown'])  # no colour decision: grey box
        self.assertTrue(out[:18].any())                                  # title bar

    def test_distinguishes_recent_colour_and_pending_confirmation(self):
        viewer = load_detection_viewer()
        image = np.zeros((300, 400, 3), np.uint8)
        objects = [
            {'bbox': [30, 60, 55, 200], 'shape': 'Flare', 'confidence': .74,
             'colour': {'colour': 'unknown', 'recent_colour': 'orange'}},
            {'bbox': [250, 180, 270, 195], 'shape': 'Drum', 'confidence': .73,
             'colour': {'colour': 'unknown', 'reason': 'waiting for consistent frames'}},
        ]
        with patch.object(viewer.cv2, 'putText', wraps=viewer.cv2.putText) as draw_text:
            viewer.draw(image, objects, 'rear t=67.6 s')
        labels = [call.args[1] for call in draw_text.call_args_list]
        self.assertIn('Flare | orange (recent) | 0.74', labels)
        self.assertIn('Drum | checking colour | 0.73', labels)

    def test_matches_exact_camera_and_stamp_in_either_arrival_order(self):
        viewer = load_detection_viewer()
        node = viewer.DetectionViewer.__new__(viewer.DetectionViewer)
        node.frames = {name: {} for name in viewer.CAMERAS}
        node.pending = {name: {} for name in viewer.CAMERAS}
        published = []
        node.publish_picture = lambda *args: published.append(args)
        first = types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=2, nanosec=0)))
        second = types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=3, nanosec=0)))
        def result(camera, stamp):
            return types.SimpleNamespace(data=json.dumps({'camera': camera, 'stamp': stamp, 'objects': []}))
        node.on_frame('front', first)
        node.on_frame('back', second)
        node.on_result(result('front', 3.))
        self.assertEqual(published, [])
        node.on_frame('front', second)
        node.on_result(result('back', 3.))
        self.assertEqual(published, [('front', second, []), ('back', second, [])])


if __name__ == '__main__':
    unittest.main()
