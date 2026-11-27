"""Vehicle-side receiver of the team's green-light order link (hardware and simulation).

  sub /<camera>_camera/image_raw  (cameras: front, back by default), /localization/odom
  pub /comms/modem_rx       std_msgs/String  validated order as `$SAUVC,ORDER,R-B-Y*hh` (comms_receiver
                                             checks and latches it on /mission/flare_order)
  pub /comms/light_status   std_msgs/String  JSON: per camera samples, lamp contrast, decoder state
  pub /comms/light_image    sensor_msgs/Image (optional, debug) the region searched for the lamp

The lamp (optical_comms: ON = 1, OFF = 0, 0.4 s bits, 4-bit ON preamble) stands in the
starting zone. Where to look: the lamp's prior position in the start frame
(`arena_topside_xy`, depth `lamp_depth`) is projected into every camera with the current
odometry; the search window is +-`search_fraction` of the image width around that pixel
(the whole image without odometry). The lamp intensity sample of a frame is the mean of the
`top_pixels` brightest "green excess" G - max(R, B) values (5 x 5 blurred) inside the window:
at 16 m the lamp core is only a few pixels wide, so a percentile of the window would dilute
it (simulated lamp: contrast 10 with the 99.8th percentile, ~70 with the top-5 mean); a
single hot pixel cannot dominate the mean. White light (sun, reflections) has no green
excess and the arena has no green props; the frame structure, the parity bit and two
identical frames reject what remains. The decoder thresholds the samples adaptively. A frame whose window lies outside the image gives no sample. No simulation
truth is used: on the real vehicle the same node runs on the camera driver's images.
"""
import json
import math

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .comms import encode_order
from .geometry import quaternion_matrix, Camera
from .optical_comms import GreenLightDecoder, BIT_PERIOD
from .ros_utils import seconds, quaternion
from .runtime import rig, run


def green_excess(rgb):
    """G - max(R, B) of an RGB uint8 image (int16), lightly blurred."""
    rgb = cv2.GaussianBlur(rgb, (5, 5), 1.0).astype(np.int16)
    return rgb[:, :, 1] - np.maximum(rgb[:, :, 0], rgb[:, :, 2])


class GreenLightReceiver(Node):
    def __init__(self):
        super().__init__('green_light_receiver')
        defaults = {'cameras': ['front', 'back'], 'bit_period': BIT_PERIOD, 'arena_topside_xy': [-.5, .45],
                    'lamp_depth': .35, 'search_fraction': .12, 'min_contrast': 12., 'confirmations': 2,
                    'republish_period': 4.0, 'top_pixels': 5}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.rig = rig(self, include_up=True)
        self.cameras = [c for c in self.get_parameter('cameras').value if c in self.rig]
        period = float(self.get_parameter('bit_period').value)
        self.decoders = {c: GreenLightDecoder(period=period, min_contrast=float(self.get_parameter('min_contrast').value),
                                              confirmations=int(self.get_parameter('confirmations').value))
                         for c in self.cameras}
        self.intrinsics = {}
        self.pose = None
        self.order, self.order_time, self.last_publish = None, None, -1e9
        self.counts = {c: {'frames': 0, 'samples': 0, 'out_of_view': 0} for c in self.cameras}
        self.pub = self.create_publisher(String, '/comms/modem_rx', 10)
        self.status_pub = self.create_publisher(String, '/comms/light_status', 10)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 20)
        for camera in self.cameras:
            prefix = '/%s_camera/' % camera
            self.create_subscription(CameraInfo, prefix + 'camera_info', lambda m, c=camera: self.on_info(c, m), 5)
            self.create_subscription(Image, prefix + 'image_raw', lambda m, c=camera: self.on_image(c, m),
                                     qos_profile_sensor_data)
        self.create_timer(1.0, self.publish_status)

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom':
            return
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        try:
            self.pose = (np.array([p.x, p.y, p.z]), quaternion_matrix(quaternion(o)), seconds(msg.header.stamp))
        except ValueError:
            pass

    def on_info(self, camera, msg):
        if camera not in self.intrinsics and msg.width > 0:
            try:
                self.intrinsics[camera] = Camera(msg.width, msg.height, np.array(msg.k).reshape(3, 3),
                                                 np.array(msg.d if len(msg.d) else [0.] * 5))
            except ValueError:
                pass

    def expected_pixel(self, camera):
        """Lamp pixel predicted from odometry and the start-frame prior, or None (no pose)."""
        if self.pose is None or camera not in self.intrinsics:
            return None
        position, rotation, _ = self.pose
        optical, mount, _ = self.rig[camera]
        xy = np.asarray(self.get_parameter('arena_topside_xy').value, float)
        lamp = np.array([xy[0], xy[1], -float(self.get_parameter('lamp_depth').value)])
        cam = position + rotation @ np.asarray(mount)
        local = (rotation @ np.asarray(optical)).T @ (lamp - cam)
        if local[2] <= .3:
            return 'behind'
        pixel = self.intrinsics[camera].project(local.reshape(1, 3))[0]
        return pixel

    def on_image(self, camera, msg):
        self.counts[camera]['frames'] += 1
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        image = image.reshape(msg.height, msg.width, 3)
        rgb = image if msg.encoding == 'rgb8' else image[:, :, ::-1]
        pixel = self.expected_pixel(camera)
        if isinstance(pixel, str):
            self.counts[camera]['out_of_view'] += 1
            return
        h, w = rgb.shape[:2]
        if pixel is None:
            x0, x1, y0, y1 = 0, w, 0, h
        else:
            half = int(max(24, self.get_parameter('search_fraction').value * w))
            u, v = int(round(pixel[0])), int(round(pixel[1]))
            if u < -half or u > w + half or v < -half or v > h + half:
                self.counts[camera]['out_of_view'] += 1
                return
            x0, x1, y0, y1 = max(0, u - half), min(w, u + half), max(0, v - half), min(h, v + half)
            if x1 - x0 < 8 or y1 - y0 < 8:
                self.counts[camera]['out_of_view'] += 1
                return
        excess = green_excess(np.ascontiguousarray(rgb[y0:y1, x0:x1])).ravel()
        top = int(min(max(1, self.get_parameter('top_pixels').value), excess.size))
        intensity = float(np.partition(excess, excess.size - top)[-top:].mean())
        self.counts[camera]['samples'] += 1
        orders = self.decoders[camera].add(seconds(msg.header.stamp), intensity)
        for order in orders:
            self.forward(order, camera)

    def forward(self, order, camera):
        now = self.get_clock().now().nanoseconds * 1e-9
        if order == self.order and now - self.last_publish < self.get_parameter('republish_period').value:
            return
        self.order, self.order_time, self.last_publish = order, now, now
        self.pub.publish(String(data=encode_order(order)))
        self.get_logger().info('green light: order %s decoded on the %s camera' % (order, camera))

    def publish_status(self):
        status = {'order': self.order, 'order_time': self.order_time, 'cameras': {}}
        for camera, decoder in self.decoders.items():
            level, contrast = decoder.threshold()
            status['cameras'][camera] = dict(self.counts[camera], contrast=round(contrast, 1),
                                             decoded=len(decoder.decoded), rejected=decoder.rejected,
                                             state=decoder.status)
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    run(GreenLightReceiver)
