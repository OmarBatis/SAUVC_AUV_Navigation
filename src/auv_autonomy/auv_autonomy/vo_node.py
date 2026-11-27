"""Down-camera plane-assisted visual odometry node (v3).

Synchronisation: each image waits (bounded) until IMU samples bracket its
timestamp; attitude is slerped to the image time. v2.4 used the nearest IMU
sample with a 70 ms tolerance and rejected frames ('sensor synchronization
gap') whenever the image callback ran before newer IMU messages arrived.
"""
from collections import deque
import json
import math

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, Imu, PointCloud, JointState
from std_msgs.msg import Float64, Bool, String, UInt32
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from auv_nav_msgs.msg import TargetArray
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster

from .geometry import Camera, quaternion_matrix, matrix_quaternion, yaw_matrix, heading
from .sonar_vo import SonarVisualOdometry
from .ros_utils import seconds, quaternion, broadcast_odometry, PoseHistory, from_target_message
from .landmark_localization import LandmarkLocalization, UNIQUE_LABELS
from .runtime import imu_qos, rig, run, latest_sensor_qos
from .timing import is_fresh
from .vehicle import claw_image_mask, MAGNETIC_GRIPPER
from .floor_heading import FloorHeading, floor_line_angles


def slerp(q0, q1, f):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dot = float(q0 @ q1)
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > .9995:
        q = q0 + f * (q1 - q0)
        return q / np.linalg.norm(q)
    theta = math.acos(min(1., dot))
    return (math.sin((1 - f) * theta) * q0 + math.sin(f * theta) * q1) / math.sin(theta)


class VisualEstimator(Node):
    def __init__(self):
        super().__init__('visual_estimator')
        cv2.setNumThreads(2)
        defaults = {'vo_path_rate': 1., 'vo_scale_error': .015, 'vo_heading_error': .010,
                    'vo_acceleration_bound': .40, 'vo_max_coast': .50, 'vo_static_mask_circles': [0.],
                    'imu_sync_wait': .30, 'plane_sync_tolerance': .12, 'vo_min_frame_interval': .025, 'localization_landmark_labels': list(UNIQUE_LABELS),
                    # Heading correction from floor lines parallel/perpendicular to the pool axes
                    # (floor_heading.py). Assumption: the pool floor has lane stripes / tile joints
                    # aligned with the pool; disable for a pool without them.
                    'floor_heading_enabled': True, 'floor_heading_period': .2, 'floor_heading_gate_deg': 6.,
                    'floor_heading_drift_deg_sqrt_s': .1, 'floor_heading_max_mat_fraction': .05,
                    'magnetic_gripper': MAGNETIC_GRIPPER}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.mount_rotation, self.mount, self.optical = rig(self)['down']
        self.vo = SonarVisualOdometry(scale_error=self.get_parameter('vo_scale_error').value,
                                      heading_error=self.get_parameter('vo_heading_error').value,
                                      acceleration_bound=self.get_parameter('vo_acceleration_bound').value,
                                      max_coast=self.get_parameter('vo_max_coast').value)
        self.bridge, self.camera = CvBridge(), None
        self.imu, self.planes = deque(maxlen=800), deque(maxlen=60)
        self.depth, self.depth_time = None, -1.
        self.reference, self.initial_lever = None, None
        self.pending, self.pending_since = None, -1.
        self.last_image, self.last_attempt = -1., -1.
        self.seen_revision, self.map_revision = 0, 0
        self.last_path_publish = -1.
        self.claw_extension = 0.
        self.claw_open = False
        self.magnetic_gripper = self.get_parameter('magnetic_gripper').value
        self.landmarks = LandmarkLocalization(self.get_parameter('localization_landmark_labels').value)
        self.history = PoseHistory()
        self.last_landmark_stamp, self.last_landmark_update = -1., -1.
        self.tracking_trusted = False
        self.floor_heading, self.last_heading_frame = self.make_floor_heading(), -1.
        self.stats = {'processed': 0, 'sync_timeouts': 0, 'rejected': 0}
        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/localization/odom', 10)
        self.valid_pub = self.create_publisher(Bool, '/localization/valid', 10)
        self.status_pub = self.create_publisher(String, '/localization/status', 10)
        self.revision_pub = self.create_publisher(UInt32, '/localization/revision', 10)
        self.path_pub = self.create_publisher(Path, '/localization/path', 5)
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.create_subscription(CameraInfo, '/down_camera/camera_info', self.info, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.on_imu, imu_qos())
        self.create_subscription(Float64, '/depth_sensor', self.on_depth, 10)
        self.create_subscription(PointCloud, '/sensors/bottom_points', self.on_plane, qos_profile_sensor_data)
        self.create_subscription(Image, '/down_camera/image_raw', self.image, latest_sensor_qos())
        self.create_subscription(TargetArray, '/perception/landmark_measurements', self.on_landmarks, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_service(Trigger, '/localization/reset', self.reset)
        self.create_timer(.1, self.watchdog)
        self.create_timer(.02, self.try_pending)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def make_floor_heading(self):
        return FloorHeading(drift_std=math.radians(self.get_parameter('floor_heading_drift_deg_sqrt_s').value),
                            gate=math.radians(self.get_parameter('floor_heading_gate_deg').value))

    def update_floor_heading(self, msg, gray, t, rotation_world_optical, mask):
        """Floor-line heading measurement (every floor_heading_period seconds)."""
        if not self.get_parameter('floor_heading_enabled').value:
            return
        if t - self.last_heading_frame < self.get_parameter('floor_heading_period').value:
            return
        self.last_heading_frame = t
        # The target mat is laid only approximately along the pool: its edges are not used.
        hsv = cv2.cvtColor(self.bridge.imgmsg_to_cv2(msg, 'bgr8')[::4, ::4], cv2.COLOR_BGR2HSV)
        green = cv2.inRange(hsv, (40, 60, 25), (85, 255, 255))
        if float(np.count_nonzero(green)) / green.size > self.get_parameter('floor_heading_max_mat_fraction').value:
            self.floor_heading.predict(t)
            return
        angles, lengths = floor_line_angles(gray, self.camera, rotation_world_optical, mask=mask)
        self.floor_heading.update(t, angles, lengths)

    def info(self, msg):
        if msg.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
            return
        try:
            camera = Camera(msg.width, msg.height, msg.k, msg.d)
        except ValueError:
            return
        if self.camera is None or (camera.width, camera.height) != (self.camera.width, self.camera.height):
            circles = [float(v) for v in self.get_parameter('vo_static_mask_circles').value]
            mask = np.full((camera.height, camera.width), 255, np.uint8)
            for i in range(0, len(circles) - 2, 3):  # normalised u, v, radius triples
                u, v, r = circles[i:i + 3]
                cv2.circle(mask, (int(u * camera.width), int(v * camera.height)), int(r * camera.width), 0, -1)
            self.vo.static_mask = mask
        self.camera = camera

    def on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == 'claw_extend':
                self.claw_extension = float(position)
            elif name == 'claw_finger_0':
                self.claw_open = float(position) > .2

    def on_imu(self, msg):
        if msg.orientation_covariance[0] < 0:
            return
        q = quaternion(msg.orientation)
        if not np.isfinite(q).all() or np.linalg.norm(q) < .5:
            return
        self.imu.append((seconds(msg.header.stamp), q / np.linalg.norm(q)))
        if self.pending is not None:
            self.try_pending()

    def on_plane(self, msg):
        if msg.header.frame_id != self.optical:
            return
        self.planes.append((seconds(msg.header.stamp), np.array([[p.x, p.y, p.z] for p in msg.points])))

    def on_depth(self, msg):
        if np.isfinite(msg.data) and msg.data >= 0:
            self.depth, self.depth_time = float(msg.data), self.now()

    def reset(self, request, response):
        self.vo.reset()
        self.reference = self.initial_lever = None
        self.path.poses.clear()
        self.seen_revision = 0
        self.map_revision += 1
        self.valid_pub.publish(Bool(data=False))
        self.revision_pub.publish(UInt32(data=self.map_revision))
        self.landmarks = LandmarkLocalization(self.get_parameter('localization_landmark_labels').value)
        self.history.samples.clear()
        self.last_landmark_stamp = -1.
        self.tracking_trusted = False
        self.floor_heading, self.last_heading_frame = self.make_floor_heading(), -1.
        response.success, response.message = True, 'VO reset; restart mission and map together before moving'
        return response

    def on_landmarks(self, msg):
        if msg.header.frame_id != 'base_link':
            return
        stamp = seconds(msg.header.stamp)
        now = self.now()
        if stamp <= self.last_landmark_stamp or not is_fresh(now, stamp, .8):
            return
        try:
            position, rotation, covariance = self.history.at(stamp, .2)
        except ValueError:
            return
        targets = [from_target_message(t) for t in msg.targets]
        if any(abs(t.stamp - stamp) > .002 for t in targets):
            return
        self.last_landmark_stamp = stamp
        result = self.landmarks.observe(targets, position, rotation, float(np.linalg.eigvalsh(covariance[:2, :2]).max()),
                                        stamp, self.vo.variance,
                                        allow_initialization=self.tracking_trusted and is_fresh(now, self.last_image, .4))
        if result is None:
            return
        correction = result['correction']
        self.vo.xy += correction
        self.vo.variance = result['variance']
        for _, point, _, _ in self.history.samples:
            point[:2] += correction
        self.landmarks.rebase_pending()
        self.last_landmark_update = now
        self.vo.keyframes.references.clear()
        self.vo.keyframes.pending = None
        self.vo.keyframes.reason = 'floor references cleared after landmark correction'
        if np.linalg.norm(correction) > .08:
            self.vo.revision += 1

    def watchdog(self):
        if not is_fresh(self.now(), self.last_image, 1.0):
            self.tracking_trusted = False
            self.valid_pub.publish(Bool(data=False))

    def attitude_at(self, t):
        """Slerped IMU attitude at t, or None if t is not bracketed (yet)."""
        if not self.imu:
            return None
        samples = list(self.imu)
        if samples[-1][0] < t:
            return None
        after = next((i for i, s in enumerate(samples) if s[0] >= t), None)
        if after is None:
            return None
        if after == 0:
            return quaternion_matrix(samples[0][1]) if samples[0][0] - t < .01 else False
        (t0, q0), (t1, q1) = samples[after - 1], samples[after]
        if t1 - t0 > .05:
            return False
        f = 0. if t1 <= t0 else (t - t0) / (t1 - t0)
        return quaternion_matrix(slerp(q0, q1, f))

    def image(self, msg):
        t = seconds(msg.header.stamp)
        if t < self.last_attempt - .05:
            self.landmarks = LandmarkLocalization(self.get_parameter('localization_landmark_labels').value)
            self.history.samples.clear()
            self.last_landmark_stamp = -1.
        if 0 < t - self.last_attempt < self.get_parameter('vo_min_frame_interval').value:
            return
        if self.pending is not None:
            # The older frame is still waiting for IMU samples that bracket its stamp;
            # it will be covered first. Replacing it with every new frame would starve
            # the estimator whenever the IMU stream lags the image stream.
            self.try_pending()
            if self.pending is not None:
                return
        self.pending = msg
        self.pending_since = self.now()
        self.try_pending()

    def try_pending(self):
        msg = self.pending
        if msg is None:
            return
        t = seconds(msg.header.stamp)
        attitude = self.attitude_at(t)
        if attitude is None:
            # Wait (measured on this node's clock) for IMU samples after the image time.
            if self.imu and self.now() - self.pending_since < self.get_parameter('imu_sync_wait').value:
                return
            self.stats['sync_timeouts'] += 1
            self.pending = None
            self.fail(t, 'imu does not cover image time (timeout)')
            return
        self.pending = None
        if attitude is False:
            self.fail(t, 'imu gap around image time')
            return
        self.process(msg, t, attitude)

    def fail(self, t, reason):
        now = self.now()
        interval = max(0., min(.5, t - self.last_attempt)) if self.last_attempt > 0 else 0.
        self.last_attempt = max(self.last_attempt, t)
        self.tracking_trusted = False
        if interval > 0:
            # Same physically bounded growth as an untracked interval in the estimator.
            sigma_v = math.sqrt(self.vo.velocity_var)
            growth = sigma_v * interval + .5 * self.vo.acceleration_bound * interval ** 2
            self.vo.p_random += growth * growth
        self.valid_pub.publish(Bool(data=False))
        self.publish_status({'valid': False, 'reason': reason, 'coasting': False, 'image_age_s': max(0., now - t)})
        self.get_logger().warning(reason, throttle_duration_sec=3.)

    def process(self, msg, t, raw):
        now = self.now()
        self.last_attempt = t
        try:
            if self.camera is None or self.depth is None or not self.planes:
                raise ValueError('waiting for camera info, depth and bottom sonar')
            # An old frame still yields a correct displacement for ITS timestamp (consumers
            # interpolate poses by stamp; the planner separately refuses to move on stale
            # odometry). Dropping late frames would only break tracking continuity, so the
            # age limits here only reject data from a stalled pipeline.
            if not is_fresh(now, t, 2.0):
                raise ValueError('stale image (age %.2f s)' % (now - t))
            if not is_fresh(now, self.depth_time, 1.0):
                raise ValueError('stale depth (age %.2f s)' % (now - self.depth_time))
            tp, points = min(self.planes, key=lambda s: abs(s[0] - t))
            if abs(tp - t) > self.get_parameter('plane_sync_tolerance').value:
                raise ValueError('bottom sonar not synchronised with image')
            if self.reference is None:
                self.reference = yaw_matrix(-heading(raw))
            rotation = yaw_matrix(self.floor_heading.delta) @ self.reference @ raw
            lever = rotation @ self.mount
            if self.initial_lever is None:
                self.initial_lever = lever[:2].copy()
            gray = self.bridge.imgmsg_to_cv2(msg, 'mono8')
            if gray.shape != (self.camera.height, self.camera.width):
                raise ValueError('CameraInfo mismatch')
            claw_mask = claw_image_mask(self.camera, self.mount_rotation, self.mount, self.claw_extension,
                                        self.claw_open, magnetic=self.magnetic_gripper)
            self.vo.set_dynamic_mask(claw_mask)
            self.update_floor_heading(msg, gray, t, rotation @ self.mount_rotation, claw_mask)
            xy, velocity, valid, count, reason, plane = self.vo.process(gray, self.camera, rotation @ self.mount_rotation,
                                                                       points, t, camera_height=-self.depth + lever[2])
            self.stats['processed'] += 1
            if not valid:
                self.stats['rejected'] += 1
            self.tracking_trusted = bool(valid and not self.vo.coasting)
            if self.vo.revision != self.seen_revision:
                self.seen_revision = self.vo.revision
                self.map_revision += 1
                self.revision_pub.publish(UInt32(data=self.map_revision))
            base_xy = xy - lever[:2] + self.initial_lever
            out = Odometry()
            out.header = msg.header
            out.header.frame_id, out.child_frame_id = 'odom', 'base_link'
            out.pose.pose.position.x, out.pose.pose.position.y = map(float, base_xy)
            out.pose.pose.position.z = -self.depth
            q = matrix_quaternion(rotation)
            o = out.pose.pose.orientation
            o.x, o.y, o.z, o.w = map(float, q)
            body = rotation.T @ velocity
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, body)
            variance = self.vo.variance
            yaw_variance = self.floor_heading.variance if self.get_parameter('floor_heading_enabled').value else .005
            out.pose.covariance = np.diag([variance, variance, .015 ** 2, .003, .003, max(1e-5, yaw_variance)]).ravel().tolist()
            vv = float(self.vo.velocity_var)
            out.twist.covariance = np.diag([vv, vv, vv, .03, .03, .03]).ravel().tolist()
            self.odom_pub.publish(out)
            broadcast_odometry(self.broadcaster, out)
            self.history.add(out)
            self.valid_pub.publish(Bool(data=bool(valid)))
            self.publish_status({'valid': bool(valid), 'reason': reason, 'inliers': count, 'coasting': self.vo.coasting,
                                 'image_age_s': max(0., now - t), 'surface_distance_m': plane[1],
                                 'surface_fit_rmse_m': plane[2], 'velocity_std_m_s': math.sqrt(vv)})
            pose = PoseStamped()
            pose.header, pose.pose = out.header, out.pose.pose
            self.path.poses.append(pose)
            self.path.poses = self.path.poses[-600:]
            self.path.header = out.header
            if now - self.last_path_publish >= 1 / max(.1, self.get_parameter('vo_path_rate').value):
                self.path_pub.publish(self.path)
                self.last_path_publish = now
            self.last_image = t
        except Exception as error:  # robust node: report the reason, never invent a pose
            self.fail(t, str(error))

    def publish_status(self, fields):
        status = {'estimator': 'sonar_plane_visual_odometry_v3', 'xy_std_m': float(math.sqrt(self.vo.variance)),
                  'xy_std_reference_m': float(math.sqrt(self.vo.p_ref)), 'xy_std_random_m': float(math.sqrt(self.vo.p_random)),
                  'distance_since_reference_m': float(self.vo.distance), 'systematic_error_per_m': float(self.vo.k_sys),
                  'keyframes': len(self.vo.keyframes.references), 'recovery_reason': self.landmarks.reason
                  if is_fresh(self.now(), self.last_landmark_update, 2.) else self.vo.keyframes.reason,
                  'landmark_reason': self.landmarks.reason, 'landmark_anchors': len(self.landmarks.anchors),
                  'landmark_updates': self.landmarks.updates, 'landmark_source': self.landmarks.last_source,
                  'recovery_inliers': self.vo.keyframes.inliers, 'recovered': self.vo.recovery is not None,
                  'map_revision': self.map_revision, 'claw_mask_active': bool(self.claw_extension > .02),
                  'correction_m': 0. if self.vo.recovery is None else self.vo.recovery['correction_m'],
                  'frames_processed': self.stats['processed'], 'frames_rejected': self.stats['rejected'],
                  'imu_sync_timeouts': self.stats['sync_timeouts'],
                  'heading_correction_deg': math.degrees(self.floor_heading.delta),
                  'heading_std_deg': math.degrees(math.sqrt(self.floor_heading.variance)),
                  'floor_lines_accepted': self.floor_heading.accepted, 'floor_lines_rejected': self.floor_heading.rejected}
        status['tracking_state'] = ('lost' if not fields.get('valid') else ('coasting' if fields.get('coasting') else 'tracking'))
        status.update(fields)
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    run(VisualEstimator)
