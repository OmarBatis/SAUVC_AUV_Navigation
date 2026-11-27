"""Exercise the actual detector callback using ROS message stand-ins.

These check the adapter contract without claiming a ROS/Gazebo runtime test.
"""
import copy
import importlib
import json
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/object_detection_auv'))
from object_detection.legacy_bridge import task_label, box_geometry
# Load native extensions before temporarily supplying ROS-only message modules.
from object_detection import pipeline as _pipeline


def header():
    return types.SimpleNamespace(frame_id='original_optical_frame',
                                 stamp=types.SimpleNamespace(sec=7, nanosec=12))


class Detection:
    def __init__(self):
        self.header = header()
        self.bbox = types.SimpleNamespace(
            center=types.SimpleNamespace(position=types.SimpleNamespace(x=0., y=0.)),
            size_x=0., size_y=0.)
        self.results = []


class DetectionArray:
    def __init__(self):
        self.header, self.detections = header(), []


class Hypothesis:
    def __init__(self):
        self.hypothesis = types.SimpleNamespace(class_id='', score=0.)


class String:
    def __init__(self, data=''):
        self.data = data


def load_node():
    modules = {}
    exports = {
        'rclpy': {}, 'rclpy.node': {'Node': type('Node', (), {})},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'ament_index_python': {},
        'ament_index_python.packages': {'get_package_share_directory': lambda _: str(ROOT)},
        'sensor_msgs': {}, 'sensor_msgs.msg': {'Image': type('Image', (), {})},
        'vision_msgs': {}, 'vision_msgs.msg': {
            'Detection2DArray': DetectionArray, 'Detection2D': Detection,
            'ObjectHypothesisWithPose': Hypothesis},
        'std_msgs': {}, 'std_msgs.msg': {'String': String},
        'cv_bridge': {'CvBridge': type('CvBridge', (), {})},
    }
    for name, attributes in exports.items():
        modules[name] = types.ModuleType(name)
        vars(modules[name]).update(attributes)
    with patch.dict(sys.modules, modules):
        return importlib.import_module('object_detection.detector_node')


NODE = load_node()


def record(shape, colour, box=None):
    return {'shape': shape, 'shape_id': ('Flare', 'Gate', 'Drum').index(shape),
            'confidence': .83, 'bbox': box or [20., 30., 120., 130.],
            'colour': {'colour': colour},
            # A deliberately incorrect source label must never decide colour.
            'navigation_label': 'orange_flare'}


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def node_with(records):
    node = NODE.YoloDetectorNode.__new__(NODE.YoloDetectorNode)
    node.active_camera, node.show_window = 'front', False
    node.last_circle_cx = node.last_circle_cy = None
    node.circle_ever_detected = False
    node.bridge = types.SimpleNamespace(imgmsg_to_cv2=lambda msg, **_: msg.image)
    node.pipeline = types.SimpleNamespace(process=lambda *_, **__: copy.deepcopy(records))
    node.publisher, node.shape_publisher, node.colour_publisher = Publisher(), Publisher(), Publisher()
    node.errors = []
    logger = types.SimpleNamespace(error=node.errors.append, warn=node.errors.append, info=lambda _: None)
    node.get_logger = lambda: logger
    return node


def image_message():
    return types.SimpleNamespace(header=header(), image=np.zeros((180, 180, 3), np.uint8))


class InterfaceTests(unittest.TestCase):
    def test_task_labels_are_composed_from_pixels(self):
        expected = [('Flare', 'orange', 'orange_flare'), ('Flare', 'red', 'red_flare'),
                    ('Flare', 'yellow', 'yellow_flare'), ('Flare', 'blue', 'blue_flare'),
                    ('Drum', 'blue', 'blue_drum'), ('Drum', 'red', 'red_drum'),
                    ('Gate', 'unknown', 'gate')]
        for shape, colour, label in expected:
            self.assertEqual(task_label(record(shape, colour)), label)

    def test_unknown_colour_remains_generic(self):
        self.assertEqual(task_label(record('Flare', 'unknown')), 'flare')
        self.assertEqual(task_label(record('Drum', 'unknown')), 'drum')

    def test_published_legacy_labels_and_three_shape_ids(self):
        records = [record('Drum', 'blue'), record('Flare', 'yellow'), record('Gate', 'multicolour')]
        node, message = node_with(records), image_message()
        node.front_callback(message)
        self.assertEqual(node.errors, [])
        legacy = node.publisher.messages[0]
        self.assertEqual([d.results[0].hypothesis.class_id for d in legacy.detections],
                         ['blue_drum', 'yellow_flare', 'gate'])
        shapes = node.shape_publisher.messages[0]
        self.assertEqual([d.results[0].hypothesis.class_id for d in shapes.detections], ['2', '0', '1'])
        self.assertEqual(legacy.header.frame_id, 'front')
        self.assertEqual(legacy.header.stamp.sec, 7)
        self.assertEqual(message.header.frame_id, 'original_optical_frame')
        self.assertAlmostEqual(legacy.detections[0].results[0].hypothesis.score, .83)
        payload = json.loads(node.colour_publisher.messages[0].data)
        self.assertEqual(payload['objects'][0]['colour']['colour'], 'blue')

    def test_camera_switch_preserves_original_active_camera_behavior(self):
        node, message = node_with([record('Gate', 'unknown')]), image_message()
        node.down_callback(message)
        self.assertEqual(node.publisher.messages, [])
        node.switch_callback(String('down'))
        node.front_callback(message)
        self.assertEqual(node.publisher.messages, [])
        node.down_callback(message)
        self.assertEqual(node.publisher.messages[0].header.frame_id, 'down')
        node.circle_ever_detected, node.last_circle_cx = True, 55.
        node.switch_callback(String('front'))
        self.assertFalse(node.circle_ever_detected)
        self.assertIsNone(node.last_circle_cx)

    def test_original_hough_center_and_latch_are_preserved(self):
        node, message = node_with([record('Drum', 'blue')]), image_message()
        node.active_camera = 'down'
        with patch.object(cv2, 'HoughCircles', return_value=np.array([[[30., 40., 20.]]])):
            node.down_callback(message)
        self.assertEqual(node.errors, [])
        legacy = node.publisher.messages[-1].detections[0]
        self.assertEqual((legacy.bbox.center.position.x, legacy.bbox.center.position.y), (50., 70.))
        raw_shape = node.shape_publisher.messages[-1].detections[0]
        self.assertEqual((raw_shape.bbox.center.position.x, raw_shape.bbox.center.position.y), (70., 80.))
        with patch.object(cv2, 'HoughCircles', return_value=None):
            node.down_callback(message)
        legacy = node.publisher.messages[-1].detections[0]
        self.assertEqual((legacy.bbox.center.position.x, legacy.bbox.center.position.y), (50., 70.))

    def test_bounding_box_geometry_and_message_layouts(self):
        self.assertEqual(box_geometry([10, 20, 30, 80]), (20., 50., 20., 60.))
        nested = NODE.make_detection(header(), 'front', [10, 20, 30, 80], 'gate', .7)
        self.assertEqual(nested.bbox.center.position.y, 50.)

        class FlatDetection(Detection):
            def __init__(self):
                super().__init__()
                self.bbox.center = types.SimpleNamespace(x=0., y=0.)

        with patch.object(NODE, 'Detection2D', FlatDetection):
            flat = NODE.make_detection(header(), 'down', [10, 20, 30, 80], 'blue_drum', .7)
        self.assertEqual((flat.bbox.center.x, flat.bbox.center.y), (20., 50.))


if __name__ == '__main__':
    unittest.main()
