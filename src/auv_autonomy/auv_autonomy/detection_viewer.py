"""Display detector output on its exact front, rear or down camera frame."""
import argparse
import json
import math
import os
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERAS = {'front': 'Front', 'back': 'Rear', 'down': 'Down'}
PALETTE = {'red': (30, 50, 255), 'orange': (0, 153, 255), 'yellow': (0, 230, 240),
           'blue': (255, 152, 53), 'green': (65, 240, 120), 'multicolour': (230, 230, 230),
           'unknown': (210, 210, 210)}
COLOUR_STATUS = {
    'waiting for consistent frames': 'checking colour',
    'flare too small for a reliable colour': 'unknown (small)',
    'object crop too small': 'unknown (small)',
    'weak colour contrast against the water': 'unknown (low contrast)',
    'object not separable from the water': 'unknown (low contrast)',
    'flare at the image edge': 'unknown (clipped)',
    'ambiguous between colours': 'unknown (ambiguous)',
    'looks like background, not a painted object': 'unknown (background)',
}


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def remember(cache, stamp, value):
    cache[stamp] = value
    if len(cache) > 30:
        del cache[next(iter(cache))]


def draw(image, objects, title):
    picture = image.copy()
    height, width = picture.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    for record in objects:
        try:
            x0, y0, x1, y1 = (int(round(v)) for v in record['bbox'])
            shape = record.get('shape', '?')
            evidence = record.get('colour') or {}
            colour = evidence.get('colour', 'unknown')
            status = colour
            if colour == 'unknown':
                recent = evidence.get('recent_colour')
                if recent in PALETTE and recent != 'unknown':
                    colour, status = recent, f'{recent} (recent)'
                else:
                    status = COLOUR_STATUS.get(evidence.get('reason'), 'unknown')
            score = float(record.get('confidence', 0.))
            bgr = PALETTE.get(colour, PALETTE['unknown'])
        except (AttributeError, KeyError, OverflowError, TypeError, ValueError):
            continue
        x0, x1 = max(0, x0), min(width - 1, x1)
        y0, y1 = max(0, y0), min(height - 1, y1)
        if x1 <= x0 or y1 <= y0:
            continue
        label = f'{shape} | {status} | {score:.2f}' if shape != 'Gate' else f'Gate | {score:.2f}'
        cv2.rectangle(picture, (x0, y0), (x1, y1), (16, 16, 16), 4)
        cv2.rectangle(picture, (x0, y0), (x1, y1), bgr, 2)
        (label_width, label_height), baseline = cv2.getTextSize(label, font, .45, 1)
        left = max(0, min(x0, width - label_width - 8))
        top = max(20, y0 - label_height - baseline - 6)
        cv2.rectangle(picture, (left, top), (left + label_width + 8, top + label_height + baseline + 6),
                      (16, 16, 16), -1)
        cv2.putText(picture, label, (left + 4, top + label_height + 2), font, .45, bgr, 1, cv2.LINE_AA)
    cv2.rectangle(picture, (0, 0), (width - 1, 18), (16, 16, 16), -1)
    cv2.putText(picture, title, (5, 13), font, .43, (245, 245, 245), 1, cv2.LINE_AA)
    return picture


class DetectionViewer(Node):
    def __init__(self, window):
        super().__init__('detection_viewer')
        self.bridge = CvBridge()
        self.window = window
        self.frames = {name: {} for name in CAMERAS}
        self.pending = {name: {} for name in CAMERAS}
        self.pubs = {}
        for name in CAMERAS:
            self.pubs[name] = self.create_publisher(
                Image, '/perception/detection_image/' + name, qos_profile_sensor_data)
            self.create_subscription(Image, '/' + name + '_camera/image_raw',
                                     lambda msg, camera=name: self.on_frame(camera, msg), qos_profile_sensor_data)
        self.create_subscription(String, '/perception/colours', self.on_result, 10)
        self.get_logger().info('Annotated images: /perception/detection_image/{front,back,down}')
        if self.window and sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or
                                                                      os.environ.get('WAYLAND_DISPLAY')):
            self.window = False
            self.get_logger().warn('Camera windows need a display. Annotated ROS image topics are active.')
        if self.window:
            self.open_windows()

    def on_frame(self, name, frame):
        stamp = stamp_seconds(frame.header.stamp)
        objects = self.pending[name].pop(stamp, None)
        if objects is None:
            remember(self.frames[name], stamp, frame)
        else:
            self.publish_picture(name, frame, objects)

    def on_result(self, msg):
        try:
            result = json.loads(msg.data)
            name, stamp, objects = result['camera'], float(result['stamp']), result['objects']
            if name not in CAMERAS or not math.isfinite(stamp) or not isinstance(objects, list):
                return
        except (KeyError, TypeError, ValueError):
            return
        # DDS can deliver these two topics in either order. Use the exact source stamp.
        frame = self.frames[name].pop(stamp, None)
        if frame is None:
            remember(self.pending[name], stamp, objects)
        else:
            self.publish_picture(name, frame, objects)

    def publish_picture(self, name, frame, objects):
        try:
            image = self.bridge.imgmsg_to_cv2(frame, 'bgr8')
            title = f'{CAMERAS[name]} | YOLO + colour | {len(objects)} objects | {stamp_seconds(frame.header.stamp):.1f} s'
            picture = draw(image, objects, title)
            message = self.bridge.cv2_to_imgmsg(picture, 'bgr8')
        except (cv2.error, TypeError, ValueError) as error:
            self.get_logger().warn(str(error), throttle_duration_sec=5.)
            return
        message.header = frame.header
        self.pubs[name].publish(message)
        if self.window:
            try:
                cv2.imshow(self.window_title(name), picture)
            except cv2.error as error:
                self.get_logger().warn(f'Camera preview unavailable: {error}')
                self.close_windows()

    @staticmethod
    def window_title(name):
        return CAMERAS[name] + ' camera - YOLO + colour'

    def open_windows(self):
        standby = np.zeros((300, 400, 3), np.uint8)
        try:
            for index, name in enumerate(CAMERAS):
                title = self.window_title(name)
                cv2.namedWindow(title, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(title, 400, 300)
                cv2.moveWindow(title, 16 + 416 * index, 60)
                cv2.imshow(title, draw(standby, [], CAMERAS[name] + ' | Waiting for detector frames'))
        except cv2.error as error:
            self.get_logger().warn(f'Camera preview unavailable: {error}')
            self.close_windows()
            return
        self.create_timer(.05, self.pump_windows)

    def pump_windows(self):
        if self.window and (cv2.waitKey(1) & 0xff) in (27, ord('q')):
            self.close_windows()

    def close_windows(self):
        if self.window:
            self.window = False
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--window', action='store_true', help='open the three OpenCV camera windows')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = DetectionViewer(args.window)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_windows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
