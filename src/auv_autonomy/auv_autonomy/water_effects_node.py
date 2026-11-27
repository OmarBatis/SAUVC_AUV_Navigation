"""SIMULATION ONLY: underwater camera model between Gazebo and the vehicle software.

    /<camera>_camera/image_render   (Gazebo render, clear water)
      -> water_effects (this node, one process per camera)
      -> /<camera>_camera/image_raw  (or .../image_raw_src when the fault injector follows)

Water, light and camera parameters are the run's `environment.water` entry of the
private scenario file (drawn from the seed by underwater_optics.sample_water).
Simulation truth is used ONLY to compute the range of every pixel (camera pose from
/ground_truth, ball poses from /sim/world_state, props from the scenario) and the
true camera motion for motion blur, exactly like sim_sensors synthesises the sonar.
Header stamps and frame ids are never changed. Never launch on hardware.

The team's top-side green lamp (starting zone, layout `topside_light`) is drawn into the
image while /sim/topside_light is true: a point source attenuated by the water's green
beam attenuation and spreading, with a forward-scatter halo and the lamp's beam pattern,
occluded by props on the line of sight (ray cast).
"""
import math
from collections import deque
import json
import os
from pathlib import Path
import time

for _variable in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_variable, '1')      # one process per camera: no BLAS thread pools
import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

from .geometry import quaternion_matrix
from .ros_utils import seconds
from .runtime import rig, run
from .underwater_optics import OpticalScene, WaterCamera


LAMP_COLOUR = np.array([.25, 1.0, .5], np.float32)     # green LED behind a clear lens, RGB


def render_lamp(rgb, k, rotation_world_optical, camera_position, lamp, beta_green=.06, gain=20., scene=None):
    """Add the lamp's glow to an RGB uint8 image (returns a new array). lamp: layout entry."""
    position = np.asarray(lamp['position'], float)
    to_lamp = position - np.asarray(camera_position, float)
    distance = float(np.linalg.norm(to_lamp))
    if distance < .05:
        return rgb
    local = np.asarray(rotation_world_optical).T @ to_lamp
    if local[2] <= .05:
        return rgb
    u = k[0, 0] * local[0] / local[2] + k[0, 2]
    v = k[1, 1] * local[1] / local[2] + k[1, 2]
    h, w = rgb.shape[:2]
    if not (-40 < u < w + 40 and -40 < v < h + 40):
        return rgb
    if scene is not None:
        hit, _ = scene.ranges(np.asarray(camera_position, float), (to_lamp / distance).reshape(1, 3))
        if np.isfinite(hit[0]) and hit[0] < distance - .25:
            return rgb                                   # a prop (or the pool) blocks the line of sight
    axis = np.asarray(lamp.get('direction', [1., 0., 0.]), float)
    cos_t = float(-to_lamp @ axis / distance)
    half = math.radians(float(lamp.get('half_angle_deg', 60.)))
    pattern = max(cos_t, 0.) ** 1.5 if math.acos(float(np.clip(cos_t, -1., 1.))) < half + .25 else .04
    peak = gain * pattern * math.exp(-beta_green * distance) / max(1., (distance / 4.) ** 2)
    if peak < .005:
        return rgb
    core = max(1.2, k[0, 0] * .045 / distance)
    halo = core * (2.5 + .15 * distance)
    r = int(math.ceil(3 * halo)) + 2
    x0, x1, y0, y1 = max(0, int(u) - r), min(w, int(u) + r + 1), max(0, int(v) - r), min(h, int(v) + r + 1)
    if x0 >= x1 or y0 >= y1:
        return rgb
    yy, xx = np.mgrid[y0:y1, x0:x1].astype(np.float32)
    d2 = (xx - u) ** 2 + (yy - v) ** 2
    profile = np.exp(-d2 / (2 * core * core)) + .25 * np.exp(-d2 / (2 * halo * halo))
    out = rgb.astype(np.float32)
    out[y0:y1, x0:x1] += (255. * peak * profile)[..., None] * LAMP_COLOUR[None, None, :]
    return np.clip(out, 0, 255).astype(np.uint8)


def interpolate_pose(history, t, tolerance=.25):
    """Truth pose at t from (stamp, position, quaternion xyzw, omega, velocity) samples."""
    if not history:
        raise ValueError('no truth pose yet')
    after = next((i for i, s in enumerate(history) if s[0] >= t), None)
    if after is None:
        sample = history[-1]
        if t - sample[0] > tolerance:
            raise ValueError('truth pose too old (%.2f s)' % (t - sample[0]))
        return sample[1], sample[2], sample[3], sample[4]
    if after == 0:
        sample = history[0]
        if sample[0] - t > tolerance:
            raise ValueError('image older than the truth history')
        return sample[1], sample[2], sample[3], sample[4]
    a, b = history[after - 1], history[after]
    f = 0. if b[0] <= a[0] else (t - a[0]) / (b[0] - a[0])
    qa, qb = a[2], b[2] if float(a[2] @ b[2]) >= 0 else -b[2]
    q = qa + f * (qb - qa)
    return a[1] + f * (b[1] - a[1]), q / np.linalg.norm(q), a[3] + f * (b[3] - a[3]), a[4] + f * (b[4] - a[4])


class WaterEffects(Node):
    def __init__(self):
        super().__init__('water_effects')
        cv2.setNumThreads(1)
        for key, value in {'scenario_file': '', 'camera': 'front', 'output_topic': '', 'range_scale': 0.}.items():
            self.declare_parameter(key, value)
        self.rig = rig(self, include_up=True)
        self.camera_name = self.get_parameter('camera').value
        if self.camera_name not in self.rig:
            raise ValueError('camera must be front, down, back or up')
        layout = json.loads(Path(self.get_parameter('scenario_file').value).read_text())
        self.params = (layout.get('environment') or {}).get('water')
        self.seed = int(layout['seed'])
        self.scene = OpticalScene(layout)
        self.lamp = layout.get('topside_light')
        self.lamp_on = False
        self.k = None
        self.model = None
        self.truth = deque(maxlen=400)
        self.stats = {'frames': 0, 'passed_through': 0, 'dropped': 0, 'ms': 0.}
        topic = self.get_parameter('output_topic').value or '/%s_camera/image_raw' % self.camera_name
        self.pub = self.create_publisher(Image, topic, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/sim/water_effects', 10)
        prefix = '/%s_camera/' % self.camera_name
        self.create_subscription(CameraInfo, prefix + 'camera_info', self.on_info, 10)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 50)
        self.create_subscription(String, '/sim/world_state', self.on_world, 10)
        self.create_subscription(Image, prefix + 'image_render', self.on_image, qos_profile_sensor_data)
        self.create_subscription(Bool, '/sim/topside_light', self.on_lamp, 10)
        self.create_timer(10., self.report)
        self.get_logger().info('water model for %s camera: %s' % (
            self.camera_name, 'clear (pass-through)' if self.params is None else self.params['profile']))

    def on_lamp(self, msg):
        self.lamp_on = bool(msg.data)

    def lamp_overlay(self, rgb, t):
        """Draw the top-side lamp when it is ON (simulated camera sees the real lamp's light)."""
        if not self.lamp_on or self.lamp is None or self.k is None:
            return rgb
        try:
            position, q, _, _ = interpolate_pose(self.truth, t)
        except ValueError:
            return rgb
        rotation, mount, _ = self.rig[self.camera_name]
        body = quaternion_matrix(q)
        beta = self.params['beta'][1] if self.params is not None else .03
        return render_lamp(rgb, self.k, body @ rotation, position + body @ mount, self.lamp, beta_green=beta,
                           scene=self.scene)

    def on_info(self, msg):
        if self.k is None and msg.width > 0:
            self.k = np.array(msg.k).reshape(3, 3)
        if self.model is None and self.params is not None and msg.width > 0:
            rotation, mount, _ = self.rig[self.camera_name]
            # Range-image resolution: the down/up cameras see smooth ranges (floor, surface);
            # thin props are widened to the ray spacing (underwater_optics.OpticalScene.ranges).
            default = .25 if self.camera_name in ('down', 'up') else .5
            scale = self.get_parameter('range_scale').value or (default if msg.width > 200 else 1.)
            self.model = WaterCamera(self.params, np.array(msg.k).reshape(3, 3), msg.width, msg.height, rotation, mount,
                                     seed=self.seed, name=self.camera_name, range_scale=scale)

    def on_truth(self, msg):
        p, o, w, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.angular, msg.twist.twist.linear
        t = seconds(msg.header.stamp)
        if self.truth and t < self.truth[-1][0]:
            self.truth.clear()
        self.truth.append((t, np.array([p.x, p.y, p.z]), np.array([o.x, o.y, o.z, o.w]), np.array([w.x, w.y, w.z]),
                           np.array([v.x, v.y, v.z])))

    def on_world(self, msg):
        try:
            self.scene.update_objects(json.loads(msg.data).get('objects', {}))
        except (ValueError, AttributeError, TypeError):
            pass

    def on_image(self, msg):
        if self.params is None:
            if self.lamp_on and msg.encoding in ('rgb8', 'bgr8'):
                image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
                rgb = image.reshape(msg.height, msg.width, 3)
                rgb = rgb if msg.encoding == 'rgb8' else rgb[:, :, ::-1]
                out = self.lamp_overlay(np.ascontiguousarray(rgb), seconds(msg.header.stamp))
                out = out if msg.encoding == 'rgb8' else out[:, :, ::-1]
                msg = Image(header=msg.header, height=msg.height, width=msg.width, encoding=msg.encoding,
                            is_bigendian=msg.is_bigendian, step=msg.width * 3, data=np.ascontiguousarray(out).tobytes())
            self.pub.publish(msg)
            self.stats['passed_through'] += 1
            return
        if self.model is None or msg.encoding not in ('rgb8', 'bgr8'):
            self.stats['dropped'] += 1
            return
        t = seconds(msg.header.stamp)
        try:
            position, q, omega, velocity = interpolate_pose(self.truth, t)
        except ValueError:
            self.stats['dropped'] += 1
            return
        began = time.perf_counter()
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        image = image.reshape(msg.height, msg.width, 3)
        rgb = image if msg.encoding == 'rgb8' else image[:, :, ::-1]
        out = self.model.process(np.ascontiguousarray(rgb), t, quaternion_matrix(q), position, self.scene, omega, velocity)
        out = self.lamp_overlay(out, t)
        if msg.encoding == 'bgr8':
            out = out[:, :, ::-1]
        result = Image(header=msg.header, height=msg.height, width=msg.width, encoding=msg.encoding,
                       is_bigendian=msg.is_bigendian, step=msg.width * 3)
        result.data = np.ascontiguousarray(out).tobytes()
        self.pub.publish(result)
        self.stats['frames'] += 1
        self.stats['ms'] += 1000. * (time.perf_counter() - began)

    def report(self):
        n = max(1, self.stats['frames'])
        status = {'camera': self.camera_name, 'frames': self.stats['frames'], 'dropped': self.stats['dropped'],
                  'passed_through': self.stats['passed_through'], 'mean_ms': round(self.stats['ms'] / n, 1)}
        if self.model is not None:
            status.update({k: round(float(v), 2) for k, v in self.model.stats.items() if k != 'frames'})
        self.status_pub.publish(String(data=json.dumps(status)))
        self.get_logger().info('water effects %s' % status)


def main():
    run(WaterEffects)
