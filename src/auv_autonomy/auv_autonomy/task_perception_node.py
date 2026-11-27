"""Ball, target-mat and Surfacing-Square perception (separate from the 3-class detector).

Publishes:
  /perception/balls             auv_nav_msgs/BallObservationArray (base_link)
  /perception/mat               std_msgs/String JSON: green coverage under the vehicle footprint
  /perception/surfacing_square  std_msgs/String JSON: square centre/yaw in base_link, or search status
  /perception/overhead_drums    auv_nav_msgs/TargetArray (base_link): drums seen from above by the
                                down camera (colour disc + known 60 cm rim diameter); fused into the
                                metric map by the localizer
  /perception/task_image/<cam>  annotated images (throttled)
"""
import json
import math
import time

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState, PointCloud, Imu
from std_msgs.msg import Bool, Float64, String
from cv_bridge import CvBridge

from auv_nav_msgs.msg import BallObservation, BallObservationArray, Target as TargetMsg, TargetArray
from .geometry import Camera, quaternion_matrix
from .runtime import imu_qos, rig, run, latest_sensor_qos
from .ros_utils import seconds, stamp as stamp_msg, quaternion
from .sonar_vo import fit_plane
from . import task_perception as tp
from object_detection.colour import gray_world, WaterColourModel, default_water_model_path
from .vehicle import project_tool, tcp_base, HULL_LENGTH, HULL_WIDTH, MAGNETIC_GRIPPER
from .models import CLASS_IDS


def _shared_colour_model():
    """colour_model.json installed with the object_detection package (source tree as fallback)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        from pathlib import Path
        path = Path(get_package_share_directory('object_detection')) / 'config/colour_model.json'
        if path.exists():
            return path
    except Exception:
        pass
    return default_water_model_path()


class TaskPerception(Node):
    def __init__(self):
        super().__init__('task_perception')
        cv2.setNumThreads(1)
        defaults = {'down_rate': 8., 'front_rate': 5., 'up_rate': 4., 'publish_images': True,
                    'payload_ball_radius': .020, 'golf_ball_radius': .021335,
                    'square_marker_depth': .30, 'square_size': 2.0, 'magnetic_gripper': MAGNETIC_GRIPPER,
                    # golf-ball ROD colour: the detector's water-relative colour model (raw frame);
                    # 'hue_ranges' = hue votes on the grey-world frame (v3.1)
                    'colour_method': 'water_contrast', 'colour_model': '',
                    'white_balance': 'gray_world'}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        for key, value in tp.DEFAULT_CONFIG.items():
            if key != 'rod_hues':
                self.declare_parameter(key, value)
        self.config = {k: self.get_parameter(k).value for k in tp.DEFAULT_CONFIG if k != 'rod_hues'}
        self.config['rod_hues'] = tp.DEFAULT_CONFIG['rod_hues']
        self.colour_model = None
        if self.get_parameter('colour_method').value == 'water_contrast':
            self.colour_model = WaterColourModel(self.get_parameter('colour_model').value or _shared_colour_model())
        self.rig = rig(self, include_up=True)
        self.bridge = CvBridge()
        self.cameras, self.frames, self.last = {}, {}, {}
        self.extension, self.finger = 0., 0.
        self.magnetic = self.get_parameter('magnetic_gripper').value
        self.held_at = -math.inf
        self.plane, self.plane_time = None, -1.
        self.depth, self.attitude = None, None
        self.square_previous = None
        self.ball_pub = self.create_publisher(BallObservationArray, '/perception/balls', 10)
        self.mat_pub = self.create_publisher(String, '/perception/mat', 10)
        self.square_pub = self.create_publisher(String, '/perception/surfacing_square', 10)
        self.drum_pub = self.create_publisher(TargetArray, '/perception/overhead_drums', 10)
        self.image_pubs = {n: self.create_publisher(Image, '/perception/task_image/' + n, 2) for n in ('down', 'front', 'up')}
        for name in ('down', 'front', 'up'):
            self.create_subscription(CameraInfo, '/%s_camera/camera_info' % name, lambda m, n=name: self.on_info(n, m),
                                     qos_profile_sensor_data)
            self.create_subscription(Image, '/%s_camera/image_raw' % name, lambda m, n=name: self.frames.__setitem__(n, m),
                                     latest_sensor_qos())
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        if self.magnetic:
            self.create_subscription(Bool, '/claw/presence', self.on_presence, 10)
        self.create_subscription(PointCloud, '/sensors/bottom_points', self.on_plane, qos_profile_sensor_data)
        self.create_subscription(Float64, '/depth_sensor', lambda m: setattr(self, 'depth', float(m.data)), 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, imu_qos())
        self.create_timer(1. / self.get_parameter('down_rate').value, lambda: self.process('down'))
        self.create_timer(1. / self.get_parameter('front_rate').value, lambda: self.process('front'))
        self.create_timer(1. / self.get_parameter('up_rate').value, lambda: self.process('up'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_info(self, name, msg):
        try:
            self.cameras[name] = Camera(msg.width, msg.height, msg.k, msg.d)
        except ValueError:
            pass

    def on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == 'claw_extend':
                self.extension = float(position)
            elif name == 'claw_finger_0':
                self.finger = float(position)

    def on_plane(self, msg):
        if msg.header.frame_id != self.rig['down'][2]:
            return
        try:
            self.plane = fit_plane(np.array([[p.x, p.y, p.z] for p in msg.points]))
            self.plane_time = seconds(msg.header.stamp)
        except ValueError:
            self.plane = None

    def on_presence(self, msg):
        self.held_at = self.now() if msg.data else -math.inf

    def on_imu(self, msg):
        try:
            self.attitude = quaternion_matrix(quaternion(msg.orientation))
        except ValueError:
            pass

    def process(self, name):
        msg = self.frames.get(name)
        if msg is None or name not in self.cameras:
            return
        t = seconds(msg.header.stamp)
        if self.last.get(name) == t:
            return
        self.last[name] = t
        began = time.perf_counter()
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        camera = self.cameras[name]
        rotation, mount, _ = self.rig[name]
        out = BallObservationArray()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'base_link'
        overlay = image.copy() if self.get_parameter('publish_images').value else None
        if name == 'down':
            plane = self.plane[:2] if self.plane is not None and abs(self.plane_time - t) < .3 else None
            tool_px = project_tool(camera, rotation, mount, self.extension, self.magnetic)
            tool_distance = float(np.linalg.norm(tcp_base(self.extension, self.magnetic) - mount))
            can_be_held = not self.magnetic or abs(self.held_at - t) < .5
            for ball in tp.payload_balls(image, camera, self.config, plane, self.get_parameter('payload_ball_radius').value):
                position = rotation @ ball.position + mount
                if can_be_held and tool_px is not None and np.hypot(ball.pixel[0] - tool_px[0], ball.pixel[1] - tool_px[1]) < max(14., 1.5 * ball.radius_px) \
                        and abs(np.linalg.norm(ball.position) - tool_distance) < .35 * tool_distance + .02:
                    ball.context = 'in_claw'
                out.balls.append(self._ball_msg(ball, position, rotation, msg.header.stamp))
                if overlay is not None:
                    cv2.circle(overlay, (int(ball.pixel[0]), int(ball.pixel[1])), int(max(3, ball.radius_px)), (255, 0, 255), 2)
            if tool_px is not None and overlay is not None and 0 <= tool_px[0] < camera.width and 0 <= tool_px[1] < camera.height:
                cv2.drawMarker(overlay, (int(tool_px[0]), int(tool_px[1])), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)
            self._overhead_drums(image, camera, rotation, mount, msg.header.stamp, overlay)
            if self.plane is not None:
                altitude = float(self.plane[1])
                coverage = tp.mat_coverage(image, camera, rotation, mount, altitude, HULL_LENGTH / 2, HULL_WIDTH / 2,
                                           config=self.config)
                if coverage is not None:
                    coverage.update({'stamp': t, 'altitude_m': altitude})
                    self.mat_pub.publish(String(data=json.dumps(coverage)))
        elif name == 'front':
            balanced = None
            if self.colour_model is None and self.get_parameter('white_balance').value == 'gray_world':
                balanced = gray_world(image)[0]
            for ball in tp.golf_balls(image, camera, self.config, self.get_parameter('golf_ball_radius').value,
                                      colour_image=balanced, colour_model=self.colour_model):
                position = rotation @ ball.position + mount
                out.balls.append(self._ball_msg(ball, position, rotation, msg.header.stamp))
                if overlay is not None:
                    cv2.circle(overlay, (int(ball.pixel[0]), int(ball.pixel[1])), int(max(3, ball.radius_px)) + 2, (255, 255, 255), 1)
                    cv2.putText(overlay, ball.flare_colour, (int(ball.pixel[0]) + 6, int(ball.pixel[1])), cv2.FONT_HERSHEY_SIMPLEX, .4, (255, 255, 255), 1)
            self._square(name, image, camera, rotation, mount, t, overlay)
        elif name == 'up':
            self._square(name, image, camera, rotation, mount, t, overlay)
        if out.balls or name == 'down':
            self.ball_pub.publish(out)
        if overlay is not None:
            img = self.bridge.cv2_to_imgmsg(overlay, 'bgr8')
            img.header = msg.header
            self.image_pubs[name].publish(img)

    def _overhead_drums(self, image, camera, rotation, mount, stamp_value, overlay):
        out = TargetArray()
        out.header.stamp, out.header.frame_id = stamp_value, 'base_link'
        if self.attitude is not None:
            up = (self.attitude @ rotation).T @ np.array([0., 0., 1.])
            t = seconds(stamp_value)
            plane = self.plane if self.plane is not None and abs(self.plane_time - t) < .3 else None
            for drum in tp.overhead_drums(image, camera, up, self.config):
                u, v = drum['pixel']
                if not (0 <= u < camera.width and 0 <= v < camera.height):
                    continue      # centre outside the image: the arc is too partial for a reliable scale
                rim = rotation @ drum['rim_position'] + mount
                # Physical plausibility of the metric scale (Z = f * 0.30 m / r_px): the rim
                # lies 0.6-2.0 m below the surface, and 0.30 m (drum height) above the floor
                # measured by the bottom ranges. An oblique or partial view of the drum (outer
                # wall in the silhouette) yields a wrong radius and fails this test. Without a
                # floor measurement only near-nadir fits (circle model valid) are used.
                if self.depth is not None and not .6 <= self.depth - float((self.attitude @ rim)[2]) <= 2.0:
                    continue
                if plane is not None:
                    above_floor = float(plane[1]) - float(plane[0] @ drum['rim_position'])
                    if abs(above_floor - .30) > .10:
                        continue
                elif abs(u - camera.width / 2) > .3 * camera.width or abs(v - camera.height / 2) > .3 * camera.height:
                    continue
                # Drum centre is half the drum depth below the rim (level frame: along -up).
                up_base = self.attitude.T @ np.array([0., 0., 1.])
                centre = rim - up_base * .15
                m = TargetMsg()
                m.observed_at = stamp_value
                m.label, m.camera, m.method = drum['label'], 'down', 'overhead_colour_disc'
                m.class_id = CLASS_IDS[drum['label']]
                m.confidence = float(drum['confidence'])
                m.range_from_camera = float(np.linalg.norm(drum['rim_position']))
                m.position.x, m.position.y, m.position.z = map(float, centre)
                m.position_covariance = (rotation @ drum['covariance'] @ rotation.T).ravel().tolist()
                m.radius, m.height = .30, .30
                out.targets.append(m)
                if overlay is not None:
                    u, v = drum['pixel']
                    cv2.circle(overlay, (int(u), int(v)), int(drum['radius_px']), (0, 255, 0), 2)
                    cv2.putText(overlay, '%s %.2fm' % (drum['label'], m.range_from_camera), (int(u) - 40, int(v)),
                                cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 0), 1)
        self.drum_pub.publish(out)

    def _ball_msg(self, ball, position, rotation, stamp_value):
        m = BallObservation()
        m.observed_at = stamp_value
        m.camera, m.label, m.context, m.flare_colour = ball.camera, ball.label, ball.context, ball.flare_colour
        m.position.x, m.position.y, m.position.z = map(float, position)
        m.position_covariance = (rotation @ ball.covariance @ rotation.T).ravel().tolist()
        m.pixel_u, m.pixel_v, m.pixel_radius = map(float, (ball.pixel[0], ball.pixel[1], ball.radius_px))
        m.confidence, m.method = float(ball.confidence), ball.method
        return m

    def _square(self, name, image, camera, rotation, mount, t, overlay):
        if self.depth is None or self.attitude is None:
            return
        blobs = tp.blue_markers(image, camera, self.config)
        level = self.attitude.copy()
        # Remove heading: positions are reported in a level, base-yaw-aligned frame.
        yaw = math.atan2(level[1, 0], level[0, 0])
        c, s = math.cos(-yaw), math.sin(-yaw)
        level = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ level
        camera_z = -self.depth + (level @ mount)[2]
        points = tp.marker_points(blobs, camera, level @ rotation, camera_z, -self.get_parameter('square_marker_depth').value)
        offset = (level @ mount)[:2]
        xy = points[:, :2] + offset if len(points) else np.zeros((0, 2))
        status = {'stamp': t, 'camera': name, 'markers': int(len(xy)), 'valid': False}
        if len(xy):
            status['marker_xy_base_level'] = xy.round(3).tolist()
            fit = tp.fit_square(xy, self.get_parameter('square_size').value, self.square_previous)
            if fit is not None:
                centre, square_yaw, rms, inliers = fit
                self.square_previous = centre
                status.update({'valid': True, 'centre_base_level': [float(centre[0]), float(centre[1])],
                               'yaw_base_level': float(square_yaw), 'rms_m': rms, 'inliers': inliers,
                               'centre_std_m': float(max(.05, rms) * (2. if name == 'front' else 1.))})
            if overlay is not None:
                for blob in blobs:
                    cv2.circle(overlay, (int(blob['u']), int(blob['v'])), int(blob['r']) + 3, (255, 128, 0), 2)
        self.square_pub.publish(String(data=json.dumps(status)))


def main():
    run(TaskPerception)
