"""Mission coordinator and motion planner (the ONLY publisher of /cmd_vel, /cmd_depth
and /manipulator/goal in the advanced stack).

Each tick: build a WorldView from sensed/estimated inputs -> MissionFSM.step ->
holonomic route following -> footprint-rectangle braking-trajectory check with
explicit permissions -> one command. Every hold publishes its cause (the
responsible obstacle and constraint, a sensor/health condition, or an FSM
condition).

Localization policy (v3): motion requires VALID, FRESH odometry. Absolute
start-frame uncertainty no longer stops the vehicle (v2.4 held forever once
an inflated sigma crossed 0.6 m). Collision safety comes from fresh sonar and
camera measurements in the body frame; sigma is used where absolute pose
matters: pool-wall priors are inflated by 2 sigma and speed is reduced above
max_localization_std.
"""
from collections import deque
import json
import math
import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, Float64, String, UInt32
from std_srvs.srv import Trigger

from auv_nav_msgs.msg import TargetArray, PingerBearing, PingerEstimate, BallObservationArray, ManipulatorState
from .models import Obstacle
from .geometry import quaternion_matrix, heading, wrap_angle
from .ros_utils import PoseHistory, seconds, quaternion, from_target_message
from .mapping import OccupancyMap, avoidance_threshold
from .planning import (choose_omni_velocity, semantic_obstacles, stopping_distance, vertical_overlap, drum_exempt,
                       persistent_obstacle, age_inflation, PERSISTENT_LABELS, PERSISTENT_AFTER_GATE)
from .mission_fsm import MissionFSM, WorldView, Intent
from .guidance import RouteFollower
from .timing import is_fresh
from .runtime import run, rig
from .comms import order_labels
from .task_perception import refine_square_centre
from .vehicle import (HULL_LENGTH, HULL_WIDTH, CIRCUMSCRIBED_RADIUS, ClawState, lowest_point_base_z,
                      base_xy_for_tool, tool_world_xy, HULL_TOP_Z, HULL_BOTTOM_Z)


class AutonomyPlanner(Node):
    def __init__(self):
        super().__init__('autonomy_planner')
        defaults = {'autostart': True, 'profile': 'full_tasks', 'navigation_only': False, 'max_speed': .35,
                    'precision_speed': .12, 'braking_acceleration': .25, 'sensor_latency': .45, 'clearance_margin': .12,
                    'avoidance_min_range': 1.5, 'max_localization_std': .6, 'planner_rate': 10., 'path_lookahead': .65,
                    'camera_timeout': .8, 'inference_timeout': 1.8, 'sonar_timeout': .35, 'localization_timeout': .4,
                    'map_update_period': .15, 'pool_bounds': [-1., 24., -18.5, 31.5], 'mission_budget': 840.,
                    'golf_ball_min_depth': .35, 'require_obstacle_sonar': True,
                    'uncovered_speed': .15, 'uncertain_speed': .20, 'cruise_depth': .65,
                    'arena_gate_line_x': 11.0, 'arena_flare_band_x': [13.4, 18.3], 'arena_target_zone_xy': [21.3, 5.5],
                    'arena_target_zone_length': 8., 'arena_target_zone_width': 2., 'arena_surfacing_square_xy': [5.9, 20.3],
                    'arena_qual_gate_x': 9.7, 'arena_task_flares_beyond_gate': True,
                    'arena_gate_normal_axis': [1., 0.], 'arena_gate_normal_tolerance_deg': 15.,
                    'arena_altitude_measures_drum_floor': True, 'magnetic_gripper': True,
                    'arena_gate_search_half_width': 5.5, 'arena_flare_band_y': [-15.8, 11.8],
                    'arena_topside_xy': [-.5, .45], 'arena_listen_range': 16., 'arena_listen_range_close': 9.,
                    'arena_listen_time': 30., 'arena_task_order': 'drums_first', 'gripper_fingers': False,
                    'face_travel': True, 'face_travel_distance': 2.5,
                    'arena_orange_zone_x': [3.0, 7.0], 'arena_gate_hint_y': 0., 'arena_gate_search_first_side': 1.}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        profile = self.get_parameter('profile').value
        if self.get_parameter('navigation_only').value and profile == 'full_tasks':
            profile = 'navigation_demo'
        arena = {'gate_line_x': self.p('arena_gate_line_x'), 'flare_band_x': self.p('arena_flare_band_x'),
                 'target_zone_xy': self.p('arena_target_zone_xy'), 'target_zone_length': self.p('arena_target_zone_length'),
                 'target_zone_width': self.p('arena_target_zone_width'),
                 'surfacing_square_xy': self.p('arena_surfacing_square_xy'), 'qual_gate_x': self.p('arena_qual_gate_x'),
                 'pool_bounds': self.p('pool_bounds'), 'task_flares_beyond_gate': self.p('arena_task_flares_beyond_gate'),
                 'gate_normal_axis': self.p('arena_gate_normal_axis'),
                 'gate_normal_tolerance_deg': self.p('arena_gate_normal_tolerance_deg'),
                 'altitude_measures_drum_floor': self.p('arena_altitude_measures_drum_floor'),
                 'magnetic_gripper': self.p('magnetic_gripper'), 'gripper_fingers': self.p('gripper_fingers'),
                 'gate_search_half_width': self.p('arena_gate_search_half_width'),
                 'flare_band_y': self.p('arena_flare_band_y'), 'topside_xy': self.p('arena_topside_xy'),
                 'listen_range': self.p('arena_listen_range'), 'listen_range_close': self.p('arena_listen_range_close'),
                 'listen_time': self.p('arena_listen_time'), 'task_order': self.p('arena_task_order'),
                 'cruise_speed': self.p('max_speed'), 'orange_zone_x': self.p('arena_orange_zone_x'),
                 'gate_hint_y': self.p('arena_gate_hint_y'), 'gate_search_first_side': self.p('arena_gate_search_first_side')}
        self.camera_mounts = {name: mount for name, (_, mount, _) in rig(self, include_up=True).items()}
        arena['front_camera_x'] = float(self.camera_mounts['front'][0])
        self.fsm = MissionFSM(profile, arena, self.p('cruise_depth'), self.p('mission_budget'))
        self.grid = OccupancyMap(self.p('pool_bounds'))
        self.poses = PoseHistory()
        self.position, self.rotation, self.velocity = np.zeros(3), np.eye(3), np.zeros(2)
        self.fsm_fault_since = None
        self.pose_cov = np.eye(3) * 100
        self.odom_time = self.valid_time = self.depth_time = self.altitude_time = -1.
        self.valid, self.depth, self.altitude = False, None, None
        self.targets, self.relative, self.camera_stamps = [], {}, {}
        self.scan, self.bearing, self.bearing_time, self.association = None, None, -1., {}
        self.balls, self.mat, self.square = deque(maxlen=60), None, None
        self.manip, self.manip_time, self.flare_order_text = None, -1., None
        self.estimator_status, self.revision, self.recovery_hold_until = {}, 0, -1.
        self.estop = False
        self.follower, self.path, self.path_key, self.path_time = RouteFollower(), [], None, -1.
        self.last_map_update, self.map_height, self.display_path = -1., None, []
        self.last_command, self.hold_point, self.previous_state = np.zeros(2), None, ''
        self.pause_since, self.last_pause, self.pause_counts, self.route_replans = None, '', {}, 0
        self.avoid_was_active, self.detour_was_active = False, False
        self.mission_start = None
        self.boot = self.now()
        self.autostart = self.p('autostart')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.depth_pub = self.create_publisher(Float64, '/cmd_depth', 10)
        self.manip_pub = self.create_publisher(String, '/manipulator/goal', 10)
        self.status_pub = self.create_publisher(String, '/planner/status', 10)
        self.mission_pub = self.create_publisher(String, '/mission/status', 10)
        self.fsm_pub = self.create_publisher(String, '/mission/fsm', 50)
        self.events = self.create_publisher(String, '/planner/events', 20)
        self.map_pub = self.create_publisher(OccupancyGrid, '/mapping/occupancy', 5)
        self.path_pub = self.create_publisher(Path, '/planner/path', 5)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 30)
        self.create_subscription(Bool, '/localization/valid', self.on_valid, 10)
        self.create_subscription(String, '/localization/status', self.on_localization_status, 10)
        self.create_subscription(UInt32, '/localization/revision', self.on_revision, 10)
        self.create_subscription(Float64, '/depth_sensor', self.on_depth, 10)
        self.create_subscription(Range, '/sensors/altitude', self.on_altitude, 10)
        self.create_subscription(TargetArray, '/perception/tracked_targets', self.on_targets, 10)
        self.create_subscription(TargetArray, '/perception/relative_targets', self.on_relative, 10)
        self.create_subscription(String, '/perception/heartbeat', self.on_heartbeat, 10)
        self.create_subscription(LaserScan, '/sensors/obstacle_scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PingerBearing, '/acoustics/bearing', self.on_bearing, 10)
        self.create_subscription(String, '/acoustics/association', self.on_association, 10)
        self.create_subscription(BallObservationArray, '/perception/balls', self.on_balls, 10)
        self.create_subscription(String, '/perception/mat', self.on_mat, 10)
        self.create_subscription(String, '/perception/surfacing_square', self.on_square, 10)
        self.create_subscription(ManipulatorState, '/manipulator/state', self.on_manip, 10)
        self.create_subscription(String, '/mission/flare_order', self.on_flare_order, latched)
        self.create_subscription(Bool, '/mission/estop', self.on_estop, 10)
        self.create_service(Trigger, '/mission/start', self.srv_start)
        self.create_service(Trigger, '/mission/stop', self.srv_stop)
        self.create_service(Trigger, '/mission/abort', self.srv_abort)
        self.create_service(Trigger, '/mission/reset', self.srv_reset)
        self.create_timer(1 / max(1., self.p('planner_rate')), self.loop)
        self.create_timer(.5, self.publish_map)

    def p(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ── inputs ────────────────────────────────────────────────────────
    def on_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        try:
            rotation = quaternion_matrix(quaternion(msg.pose.pose.orientation))
        except ValueError:
            return
        covariance = np.array(msg.pose.covariance).reshape(6, 6)[:3, :3]
        if not np.isfinite([p.x, p.y, p.z, v.x, v.y]).all() or not np.isfinite(covariance).all():
            return
        if seconds(msg.header.stamp) < self.odom_time - .1:
            self.reset_maps('clock moved backwards')
            self.fsm.stop(self.now(), 'clock reset: restart the launch for a new attempt')
        self.poses.add(msg)
        self.position, self.rotation = np.array([p.x, p.y, p.z]), rotation
        self.velocity, self.pose_cov = np.array([v.x, v.y]), covariance
        self.odom_time = seconds(msg.header.stamp)

    def on_valid(self, msg):
        self.valid, self.valid_time = bool(msg.data), self.now()

    def on_localization_status(self, msg):
        try:
            self.estimator_status = json.loads(msg.data)
        except (ValueError, TypeError):
            pass

    def on_revision(self, msg):
        if msg.data == self.revision:
            return
        self.revision = msg.data
        self.recovery_hold_until = self.now() + .5
        self.reset_maps('verified localization correction (revision %d)' % msg.data)

    def reset_maps(self, reason):
        self.grid = OccupancyMap(self.p('pool_bounds'))
        self.map_height, self.last_map_update, self.path, self.display_path = None, -1., [], []
        self.targets, self.relative = [], {}
        self.follower.reset([])
        self.poses.samples.clear()
        self.events.publish(String(data=json.dumps({'event': 'maps_cleared', 'reason': reason})))

    def on_depth(self, msg):
        if np.isfinite(msg.data):
            self.depth, self.depth_time = float(msg.data), self.now()

    def on_altitude(self, msg):
        if msg.min_range <= msg.range <= msg.max_range:
            self.altitude, self.altitude_time = float(msg.range), self.now()

    def persistent_labels(self):
        """Tracks kept as obstacles after the camera loses them: the gate and the orange flare once
        the gate has been passed (before that the vehicle must still be able to cross it)."""
        return PERSISTENT_AFTER_GATE if self.fsm.task.get('navigation') else PERSISTENT_LABELS

    def on_targets(self, msg):
        if msg.header.frame_id == 'odom':
            self.targets = [from_target_message(t) for t in msg.targets]

    def on_relative(self, msg):
        for t in msg.targets:
            item = from_target_message(t)
            self.relative[(item.camera, item.track_id, item.label)] = item

    def on_heartbeat(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                self.camera_stamps = value
        except (ValueError, TypeError):
            pass

    def on_scan(self, msg):
        self.scan = msg
        try:
            if not self.localization_tracking() or self.now() - self.last_map_update < self.p('map_update_period'):
                return
            p, r, _ = self.poses.at(seconds(msg.header.stamp), .2)
            if self.map_height is None or abs(p[2] - self.map_height) > .18:
                self.grid.logodds[:] = 0.
                self.grid.observed[:] = False
                self.map_height = float(p[2])
                self.path = []
                self.follower.reset([])
            angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
            self.grid.integrate(p, r, angles, msg.ranges, msg.range_min, msg.range_max)
            self.last_map_update = self.now()
        except ValueError:
            pass

    def on_bearing(self, msg):
        if not msg.valid:
            return
        t = seconds(msg.header.stamp)
        try:
            _, rotation, _ = self.poses.at(t, .2)
        except ValueError:
            return
        world = rotation @ np.array([msg.direction.x, msg.direction.y, msg.direction.z])
        if np.linalg.norm(world[:2]) > .2:
            self.bearing, self.bearing_time = world[:2] / np.linalg.norm(world[:2]), t

    def on_association(self, msg):
        try:
            self.association = json.loads(msg.data)
        except (ValueError, TypeError):
            pass

    def on_balls(self, msg):
        if msg.header.frame_id != 'base_link':
            return
        t = seconds(msg.header.stamp)
        try:
            position, rotation, cov = self.poses.at(t, .25)
        except ValueError:
            position = rotation = None
        for b in msg.balls:
            base = np.array([b.position.x, b.position.y, b.position.z])
            record = {'label': b.label, 'context': b.context, 'colour': b.flare_colour, 'base': base.tolist(),
                      'stamp': t, 'camera': b.camera, 'confidence': b.confidence, 'xy': None, 'z': None}
            mount = self.camera_mounts.get(b.camera)
            if b.label == 'payload_ball' and mount is not None:
                record['camera_base'] = np.asarray(mount, float).tolist()
            if position is not None:
                world = position + rotation @ base
                record.update({'xy': world[:2].tolist(), 'z': float(world[2])})
                if mount is not None:
                    # camera centre at the image time: the ray camera -> ball is precise even
                    # when the size-based range of a few-pixel golf ball is not
                    record['camera_xyz'] = (position + rotation @ np.asarray(mount, float)).tolist()
            self.balls.append(record)

    def on_mat(self, msg):
        try:
            self.mat = json.loads(msg.data)
        except (ValueError, TypeError):
            pass

    def on_square(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        markers = data.get('marker_xy_base_level') or []
        if not data.get('valid') and not markers:
            return
        try:
            position, rotation, _ = self.poses.at(float(data['stamp']), .3)
        except ValueError:
            return
        yaw = heading(rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        to_odom = lambda local: position[:2] + np.array([c * local[0] - s * local[1], s * local[0] + c * local[1]])
        if data.get('valid'):
            centre = to_odom(np.array(data['centre_base_level']))
            self.square = {'centre': centre.tolist(), 'yaw': yaw + data.get('yaw_base_level', 0.),
                           'std': data.get('centre_std_m', .3), 'stamp': float(data['stamp']), 'camera': data.get('camera'),
                           'method': 'template fit (%d markers)' % int(data.get('inliers', len(markers)))}
            return
        # One marker cannot place the square, but with the previous estimate's size and
        # yaw it corrects the centre (up camera directly below a marker, where only one
        # marker is in view in the shallow end).
        previous = self.square
        if previous is None or float(data['stamp']) - previous['stamp'] > 120.:
            return
        refined = refine_square_centre(previous['centre'], previous['yaw'], [to_odom(np.asarray(m)) for m in markers])
        if refined is None:
            return
        centre, rms, matched = refined
        self.square = {'centre': centre.tolist(), 'yaw': previous['yaw'], 'std': max(.06, rms + .04),
                       'stamp': float(data['stamp']), 'camera': data.get('camera'),
                       'method': 'marker correction (%d marker%s, yaw from earlier fit)' % (matched, '' if matched == 1 else 's')}

    def on_manip(self, msg):
        self.manip = {'extension': msg.extension, 'finger_positions': list(msg.finger_positions),
                      'fingers_closed': msg.fingers_closed, 'fingers_open': msg.fingers_open, 'ball_present': msg.ball_present,
                      'visual_possession': msg.visual_possession, 'visual_check_available': msg.visual_check_available,
                      'stalled': msg.stalled, 'state': msg.state, 'last_event': msg.last_event}
        self.manip_time = self.now()

    def on_flare_order(self, msg):
        self.flare_order_text = msg.data
        self.events.publish(String(data=json.dumps({'event': 'flare_order_available', 'order': msg.data,
                                                    'navigation_complete': self.fsm.task['navigation']})))

    def on_estop(self, msg):
        if msg.data and not self.estop:
            self.fsm.estop(self.now())
        self.estop = bool(msg.data)

    def srv_start(self, request, response):
        if self.estop:
            response.success, response.message = False, 'emergency stop latched; publish false on /mission/estop first'
            return response
        self.fsm.start(self.now())
        self.mission_start = None
        response.success, response.message = True, 'mission started (%s)' % self.fsm.profile
        return response

    def srv_stop(self, request, response):
        self.fsm.stop(self.now())
        self.autostart = False
        self.publish_stop()
        response.success, response.message = True, 'mission stopped (holding)'
        return response

    def srv_abort(self, request, response):
        self.fsm.abort(self.now())
        response.success, response.message = True, 'abort: ' + self.fsm.state
        return response

    def srv_reset(self, request, response):
        self.fsm.reset()
        self.reset_maps('fresh attempt requested')
        self.mission_start = None
        response.success, response.message = True, 'reset; call /mission/start for a new attempt from the start zone'
        return response

    def publish_stop(self):
        self.pub.publish(Twist())

    # ── helpers ───────────────────────────────────────────────────────
    def localization_tracking(self):
        now = self.now()
        return self.valid and is_fresh(now, self.valid_time, self.p('localization_timeout')) and \
            is_fresh(now, self.odom_time, self.p('localization_timeout'))

    def best_gate(self, now):
        gates = [t for t in self.targets if t.label == 'gate' and t.normal is not None and t.hits >= 3 and
                 t.method in ('gate_structural_keypoints_pnp', 'gate_post_tops', 'gate_sonar_posts', 'sonar_post_pair')
                 and now - t.stamp < 30.]
        if not gates:
            return None
        return min(gates, key=lambda t: np.linalg.norm(t.position[:2] - self.position[:2]))

    def world_view(self, now):
        sigma = float(np.sqrt(max(0., np.linalg.eigvalsh(self.pose_cov[:2, :2]).max())))
        association = {}
        for key, value in (self.association.get('posterior') or {}).items():
            try:
                association[int(key)] = float(value)
            except ValueError:
                pass
        order = None
        if self.flare_order_text and self.fsm.task['navigation']:
            try:
                order = order_labels(self.flare_order_text)
            except ValueError:
                order = None
        if self.fsm.started is not None and self.mission_start is None:
            self.mission_start = now
        manip = self.manip if is_fresh(now, self.manip_time, .5) else None
        return WorldView(now=now, position=self.position.copy(), yaw=heading(self.rotation), velocity=self.velocity.copy(),
                         localization_ok=self.localization_tracking() and now >= self.recovery_hold_until, sigma=sigma,
                         depth=self.depth if is_fresh(now, self.depth_time, .5) else None,
                         altitude=self.altitude if is_fresh(now, self.altitude_time, .5) else None,
                         targets=list(self.targets), gate=self.best_gate(now),
                         balls=[b for b in self.balls if now - b['stamp'] < 3. and b['xy'] is not None],
                         balls_base=[b for b in self.balls if now - b['stamp'] < 1.],
                         relative=[t for t in self.relative.values() if now - t.stamp < .6],
                         mat=self.mat, square=self.square,
                         acoustic={'association': association, 'ambiguous': bool(self.association.get('ambiguous', True)),
                                   'bearing': self.bearing if is_fresh(now, self.bearing_time, 3.) else None},
                         manipulator=manip, flare_order=order,
                         mission_elapsed=0. if self.mission_start is None else now - self.mission_start)

    def sonar_obstacles(self, now, relative_only=False, exclude=()):
        """Obstacle-sonar returns within 4 m as body-frame point obstacles. `exclude`:
        (body xy, radius) discs whose echoes belong to an object the vehicle is permitted
        to touch (the selected coloured flare during its bump stroke)."""
        if self.scan is None:
            return []
        if relative_only:
            p, r = np.zeros(3), np.eye(3)      # latest scan in the current body frame (fresh scans only)
        else:
            try:
                p, r, _ = self.poses.at(seconds(self.scan.header.stamp), .2)
            except ValueError:
                return []
        out = []
        for i, d in enumerate(self.scan.ranges):
            if not self.scan.range_min < d < self.scan.range_max - .05:
                continue
            angle = self.scan.angle_min + i * self.scan.angle_increment
            if relative_only:
                point = np.array([d * math.cos(angle), d * math.sin(angle), 0.])
            else:
                point = self.rotation.T @ (p + r @ np.array([d * math.cos(angle), d * math.sin(angle), 0.]) - self.position)
            if np.linalg.norm(point[:2]) < 4. and not any(np.linalg.norm(point[:2] - c) < r for c, r in exclude):
                out.append(Obstacle(point[:2], .02, 0, 'sonar_return'))
        out.sort(key=lambda o: np.linalg.norm(o.position))
        return out[:120]

    def relative_obstacles(self, now, vehicle_bottom, vehicle_top, permissions, hull_bottom=None):
        """Obstacles from fresh base-frame measurements only (used while servoing on a
        relative target without valid odometry). Drums seen from directly above
        (overhead fit) are below the vehicle by construction; other drums follow the
        same permission rules as the mapped tracks (vertical test in the pool frame)."""
        out = []
        depth = self.depth or 0.
        for t in self.relative.values():
            if now - t.stamp > .6 or (t.label.endswith('drum') and t.method == 'overhead_colour_disc'):
                continue
            bottom, top = -depth + t.position[2] - t.height / 2, -depth + t.position[2] + t.height / 2
            if t.label.endswith('drum') and t.track_id and any(p.get('track_id') == t.track_id for p in permissions) and \
                    drum_exempt(t, top, permissions, vehicle_bottom, hull_bottom):
                continue
            if vertical_overlap(bottom, top, vehicle_bottom, vehicle_top):
                sigma = math.sqrt(max(0., float(np.linalg.eigvalsh(t.covariance[:2, :2]).max())))
                out.append(Obstacle(t.position[:2], t.radius + 2 * sigma, t.track_id, t.label))
        return out

    def golf_ball_obstacles(self, now, vehicle_bottom, vehicle_top, permissions):
        """Golf balls seen on flare tops (task_perception, front camera) are physical
        obstacles marking a thin flare that the 3-class detector may not resolve at range.
        Exempt only for the flare currently permitted for contact."""
        exempt = {p.get('label', '').split('_')[0] for p in permissions if p.get('kind') == 'flare_contact'}
        # A golf ball rests on an 80 cm flare: 0.6-1.0 m above the floor (white gate feet,
        # square tubes and highlights elsewhere are not flare tops).
        floor_z = None
        if self.altitude is not None and is_fresh(now, self.altitude_time, 1.) and self.depth is not None:
            floor_z = -self.depth + self.camera_mounts['down'][2] - self.altitude     # altitude from the down camera
        out = []
        for ball in self.balls:
            # Only balls identified ON a coloured flare rod (task_perception colour strip below
            # the ball): white tubes of the Surfacing Square or highlights are not flares.
            if ball['label'] != 'golf_ball' or now - ball['stamp'] > 1.5 or ball.get('colour') in exempt or \
                    ball['xy'] is None or ball.get('colour') not in ('red', 'yellow', 'blue'):
                continue
            # A ball resting on an 80 cm flare is far below the surface; "balls" near the surface
            # are Surfacing-Square markers / reflections (seen as false holds in development runs).
            if ball['z'] is not None and ball['z'] > -self.p('golf_ball_min_depth'):
                continue
            if floor_z is not None and ball['z'] is not None and not .6 <= ball['z'] - floor_z <= 1.0:
                continue
            local = self.rotation.T @ np.r_[np.asarray(ball['xy']) - self.position[:2], ball['z'] - self.position[2]]
            distance = float(np.linalg.norm(local[:2]))
            if distance > 2.5 or not vertical_overlap(ball['z'] - .03, ball['z'] + .03, vehicle_bottom, vehicle_top):
                continue
            out.append(Obstacle(local[:2], .03 + .08 * distance, 0, 'golf_ball_%s' % ball.get('colour', 'unknown')))
        return out

    def wall_observed(self, axis, limit, sigma, now):
        """Perpendicular distance to this pool wall as measured by the obstacle sonar, if
        the latest scan shows it where the start-frame prior expects it (median over
        beams within 30 deg of the wall normal, within 3 sigma + 0.3 m of the prior);
        else None. A measured wall needs no prior inflated by the ABSOLUTE position
        sigma: its echoes are already obstacles at their measured, relative positions."""
        if self.scan is None or not is_fresh(now, seconds(self.scan.header.stamp), 1.0):
            return None
        try:
            p, r, _ = self.poses.at(seconds(self.scan.header.stamp), .2)
        except ValueError:
            return None
        ranges = np.asarray(self.scan.ranges, float)
        angles = self.scan.angle_min + np.arange(len(ranges)) * self.scan.angle_increment
        directions = (r[:2, :2] @ np.vstack([np.cos(angles), np.sin(angles)]))
        normal = np.zeros(2)
        normal[axis] = 1. if limit > p[axis] else -1.
        cosine = normal @ directions
        valid = (ranges > self.scan.range_min) & (ranges < self.scan.range_max - .05) & (cosine > math.cos(math.radians(30.)))
        if np.count_nonzero(valid) < 3:
            return None
        measured = float(np.median(ranges[valid] * cosine[valid]))
        prior = abs(limit - p[axis])
        return measured if abs(measured - prior) <= 3 * sigma + .3 else None

    def wall_obstacles(self, sigma, now=None):
        xmin, xmax, ymin, ymax = self.grid.bounds
        out = []
        for axis, limit in ((0, xmin), (0, xmax), (1, ymin), (1, ymax)):
            distance = abs(self.position[axis] - limit)
            if distance > 2.5:
                continue
            if now is not None and self.wall_observed(axis, limit, sigma, now) is not None:
                continue
            for offset in np.linspace(-1.5, 1.5, 7):
                point = self.position[:2].copy()
                point[axis] = limit
                point[1 - axis] += offset
                local = self.rotation.T @ np.r_[point - self.position[:2], 0.]
                out.append(Obstacle(local[:2], .05 + 2 * sigma, 0, 'pool_wall_prior'))
        return out

    def speed_limit_for(self, motion_body, now):
        """Camera-coverage policy: full speed only toward a fresh front/back camera sector."""
        speed = float(np.linalg.norm(motion_body))
        if speed < 1e-6:
            return 1e9
        angle = math.atan2(motion_body[1], motion_body[0])
        processed = self.camera_stamps.get('_processed', {})
        front = is_fresh(now, float(processed.get('front', -100.)), self.p('inference_timeout'))
        back = is_fresh(now, float(processed.get('back', -100.)), self.p('inference_timeout'))
        if (front and abs(angle) < math.radians(60)) or (back and abs(wrap_angle(angle - math.pi)) < math.radians(60)):
            return 1e9
        return self.p('uncovered_speed')

    # ── main loop ─────────────────────────────────────────────────────
    def loop(self):
        wall_start = time.perf_counter()
        now = self.now()
        if self.autostart and now - self.boot > 3. and self.fsm.state == 'IDLE':
            self.fsm.start(now)
            self.autostart = False
        view = self.world_view(now)
        try:
            intent = self.fsm.step(view)
            self.fsm_fault_since = None
        except Exception as error:      # noqa: BLE001 - fail-safe: a mission-logic bug must not kill the node
            # Logged and published (and counted by the evaluation tools); the vehicle holds
            # position at its depth, and surfaces if the fault persists for 3 s. The claw
            # keeps its last command (the manipulator supervisor holds on missing goals).
            import traceback
            self.get_logger().error('mission FSM exception in %s: %s\n%s' % (self.fsm.state, error, traceback.format_exc()))
            self.events.publish(String(data=json.dumps({'event': 'fsm_exception', 'state': self.fsm.state,
                                                        'error': '%s: %s' % (type(error).__name__, error)})))
            if self.fsm_fault_since is None:
                self.fsm_fault_since = now
            surface = now - self.fsm_fault_since > 3.
            intent = Intent(self.fsm.state, goal=view.position[:2].copy(), yaw=view.yaw,
                            depth=0. if surface else (view.depth if view.depth is not None else self.p('cruise_depth')),
                            motion='precision',
                            hold_reason='mission logic fault (%s)%s' % (type(error).__name__,
                                                                         ': fail-safe surfacing' if surface else ''))
        for record in self.fsm.take_events():
            self.fsm_pub.publish(String(data=json.dumps(record)))
            if 'from' in record:
                self.get_logger().info('FSM %s -> %s: %s' % (record['from'], record['to'], record['reason']))
        cmd, reason, report, global_path = Twist(), intent.hold_reason, {}, False
        failures = []
        # Relative visual servo (manipulation alignment on a fresh down-camera fix of the
        # drum rim / ball): needs no odometry, so a VO dropout over the uniform mat does
        # not stop the final alignment. Speed is capped at the manipulation speed.
        servo = intent.tool_error_body is not None and intent.motion == 'manipulation'
        if not view.localization_ok and not servo:
            state = self.estimator_status.get('tracking_state', 'unknown')
            failures.append('localization %s (%s)' % (state, self.estimator_status.get('reason', 'no status')))
        if view.depth is None:
            failures.append('depth sensor stale')
        if self.p('require_obstacle_sonar') and (
                self.scan is None or not is_fresh(now, seconds(self.scan.header.stamp), self.p('sonar_timeout'))):
            failures.append('obstacle sonar stale')
        claw = ClawState(extension=view.manipulator['extension'] if view.manipulator else 0.,
                         finger=max(view.manipulator['finger_positions'] or [0.]) if view.manipulator else 0.,
                         holding_ball=bool(view.manipulator and view.manipulator.get('ball_present')),
                         magnetic=self.fsm.magnetic_gripper)
        base_z = -view.depth if view.depth is not None else self.position[2]
        vehicle_top, vehicle_bottom = base_z + HULL_TOP_Z, base_z + lowest_point_base_z(claw)
        hull_bottom = base_z + HULL_BOTTOM_Z
        yaw_now = heading(self.rotation)
        yaw_rate = 0.
        if intent.yaw is not None:
            yaw_rate = float(np.clip(1.0 * wrap_angle(intent.yaw - yaw_now), -.35, .35))
        desired_world = np.zeros(2)
        goal = None
        if intent.tool_goal is not None:
            goal = base_xy_for_tool(np.asarray(intent.tool_goal, float), intent.yaw if intent.yaw is not None else yaw_now)
        elif intent.goal is not None:
            goal = np.asarray(intent.goal, float)
        if goal is not None:
            xmin, xmax, ymin, ymax = self.grid.bounds
            goal = np.clip(goal, [xmin + .7, ymin + .7], [xmax - .7, ymax - .7])
        mode = intent.motion
        max_speed = self.p('max_speed') if intent.max_speed is None else min(self.p('max_speed'), intent.max_speed)
        if mode in ('precision', 'manipulation', 'retreat'):
            max_speed = min(max_speed, self.p('precision_speed') if mode != 'manipulation' else .08)
        if view.sigma > self.p('max_localization_std'):
            max_speed = min(max_speed, self.p('uncertain_speed'))
        if goal is not None and mode != 'hold':
            self.hold_point = None
            delta = goal - self.position[:2]
            distance = float(np.linalg.norm(delta))
            direct = intent.direct or distance < 1.5 or mode in ('manipulation', 'bump', 'retreat', 'gate')
            waypoint = goal
            if not direct:
                circles, explained = [], []
                for t in self.targets:
                    if t.label == 'gate':
                        # A gate not seen for 30 s (e.g. on the way back to the Surfacing Square) is
                        # routed around: its posts, inflated by the drift since it was mapped, are
                        # circles (a freshly seen gate is crossed by CROSS_GATE / the local planner).
                        if now - t.stamp > 30. and persistent_obstacle(t, self.persistent_labels()) and t.normal is not None:
                            tangent = np.cross([0., 0., 1.], t.normal)
                            tangent /= max(float(np.linalg.norm(tangent)), 1e-9)
                            spread = 2 * math.sqrt(max(0., float(tangent @ t.covariance @ tangent))) + age_inflation(now - t.stamp)
                            for sign in (-1., 1.):
                                circles.append(((t.position + sign * .77 * tangent)[:2], .022 + spread))
                        continue
                    if now - t.stamp > 30. and not persistent_obstacle(t, self.persistent_labels()):
                        continue
                    sigma_xy = math.sqrt(max(0., float(np.linalg.eigvalsh(t.covariance[:2, :2]).max())))
                    top = t.position[2] + t.height / 2 + 2 * math.sqrt(max(0., float(t.covariance[2, 2])))
                    if t.label.endswith('drum') and vehicle_bottom > top + .10:
                        # Entirely below the vehicle: long-range sonar echoes of this drum are
                        # explained by it and do not block the route over it.
                        explained.append((t.position[:2], t.radius + 2 * sigma_xy + .25))
                    else:
                        circles.append((t.position[:2], t.radius))
                blocked = self.grid.blocked(CIRCUMSCRIBED_RADIUS + self.p('clearance_margin'), circles, explained)
                # Inside the inflated mask (e.g. right after a drop above a drum): allow the
                # route out of a 1 m disc; the braking checks against raw obstacles still apply.
                cell = self.grid.cell(self.position[:2])
                if self.grid.inside(cell) and blocked[cell]:
                    core = self.grid.blocked(.15, circles, explained)
                    blocked = self.grid.escape_mask(blocked, self.position[:2], 1.0, core)
                key = (intent.state, tuple(np.round(goal, 1)))
                remaining = [q for q, arc in zip(self.follower.points, self.follower.arcs) if arc > self.follower.progress + .15]
                route_blocked = any(not self.grid.inside(self.grid.cell(q)) or blocked[self.grid.cell(q)] for q in remaining)
                if not self.path or self.path_key != key or route_blocked or now - self.path_time > 3.:
                    self.path = self.grid.astar(self.position[:2], goal, blocked, goal_tolerance=1.2)
                    if self.path:
                        self.path.append(goal.copy())
                    self.follower.reset(self.path)
                    self.path_key, self.path_time = key, now
                    self.route_replans += 1
                global_path = bool(self.path)
                waypoint = self.follower.waypoint(self.position[:2], self.p('path_lookahead'), self.grid, blocked)
                self.display_path = self.path
                if waypoint is None:
                    failures.append('no global route through the inflated occupancy map to (%.1f, %.1f)' % tuple(goal))
                    waypoint = self.position[:2]
            else:
                self.display_path = [self.position[:2].copy(), goal.copy()]
            to_wp = np.asarray(waypoint) - self.position[:2]
            d_wp = float(np.linalg.norm(to_wp))
            if mode in ('precision', 'manipulation', 'retreat', 'bump'):
                gain = .9 if mode != 'manipulation' else .7
                desired_world = to_wp * gain
            else:
                envelope = min(max_speed, math.sqrt(2 * self.p('braking_acceleration') * max(0., distance - .03)), .9 * distance + .02)
                desired_world = to_wp / max(d_wp, 1e-6) * envelope if d_wp > .02 else np.zeros(2)
            speed = float(np.linalg.norm(desired_world))
            if speed > max_speed:
                desired_world *= max_speed / speed
            # Heading policy (v4.0.3): on cruise transits longer than face_travel_distance the vehicle
            # faces where it goes (straight, nose first; the front camera looks along the route);
            # the state's own heading is taken over for the last metres. Large heading errors are
            # turned out first, nearly in place, then the vehicle drives straight (no arcs).
            heading_goal = intent.yaw
            if mode == 'cruise' and getattr(intent, 'face_travel', True) and self.p('face_travel') and \
                    distance > self.p('face_travel_distance') and d_wp > .3:
                # direction of the route 2 m ahead (the 0.65 m look-ahead point jitters by the
                # grid cell size), or of the goal on a direct leg
                ahead = self.follower.point_at(self.follower.progress + 2.) if global_path else goal
                to_ahead = np.asarray(ahead, float) - self.position[:2]
                if float(np.linalg.norm(to_ahead)) < .5:
                    to_ahead = to_wp
                heading_goal = math.atan2(to_ahead[1], to_ahead[0])
            if heading_goal is not None:
                yaw_rate = float(np.clip(1.0 * wrap_angle(heading_goal - yaw_now), -.35, .35))
                error = abs(wrap_angle(heading_goal - yaw_now))
                if mode not in ('manipulation',) and error > .35:
                    # 20 deg: full speed; 57 deg and more: 5 % (turn first, then go)
                    desired_world *= max(.05, 1. - (error - .35) / .65)
        elif mode == 'hold' or intent.hold_reason:
            # Station keeping at the hold point (measured odometry only).
            if self.hold_point is None or self.previous_state != intent.state:
                self.hold_point = self.position[:2].copy()
            if view.localization_ok:
                desired_world = np.clip((self.hold_point - self.position[:2]) * .6, -.06, .06)
        desired_body = (self.rotation.T @ np.r_[desired_world, 0.])[:2]
        if servo:
            desired_body = np.asarray(intent.tool_error_body, float) * .7
            speed = float(np.linalg.norm(desired_body))
            if speed > max_speed:
                desired_body *= max_speed / speed
        if self.estop or intent.state == 'ESTOP':
            failures, reason = [], 'emergency stop'
        can_move = not failures and not self.estop and intent.state not in ('IDLE', 'ESTOP', 'FINISHED', 'PREPARE')
        if failures:
            reason = '; '.join(failures)
        if can_move:
            if view.localization_ok:
                obstacles = semantic_obstacles(self.targets, self.position, self.rotation, now, vehicle_bottom, vehicle_top,
                                               intent.permissions, hull_bottom=hull_bottom,
                                               persistent_labels=self.persistent_labels())
                obstacles += self.golf_ball_obstacles(now, vehicle_bottom, vehicle_top, intent.permissions)
                exclude = []
                for p in intent.permissions:
                    if p.get('kind') == 'flare_contact' and p.get('xy') is not None:
                        centre = (self.rotation.T @ np.r_[np.asarray(p['xy'], float) - self.position[:2], 0.])[:2]
                        exclude.append((centre, float(p.get('radius', .06)) + .25))
                obstacles += self.sonar_obstacles(now, exclude=exclude) + self.wall_obstacles(view.sigma, now)
            else:
                obstacles = self.relative_obstacles(now, vehicle_bottom, vehicle_top, intent.permissions, hull_bottom)
                obstacles += self.sonar_obstacles(now, relative_only=True)
            latency = self.p('sensor_latency')
            processed = self.camera_stamps.get('_processed', {})
            if intent.camera in processed:
                latency = max(latency, max(0., now - float(processed[intent.camera])) + .25)
            claw_lowered = claw.extension > .03 or bool(intent.manipulator and intent.manipulator.get('extension', 0.) > .03)
            v, w, clear, report = choose_omni_velocity(desired_body, self.velocity, yaw_rate, obstacles, HULL_LENGTH / 2,
                                                       HULL_WIDTH / 2, self.p('clearance_margin'), max_speed,
                                                       self.p('braking_acceleration'), latency, self.last_command,
                                                       lambda m: self.speed_limit_for(m, now), allow_escape=not claw_lowered)
            if not clear:
                v, w = np.zeros(2), yaw_rate if abs(yaw_rate) > 0 else 0.
                reason = 'no collision-free braking trajectory: ' + report.get('constraint', 'all candidates blocked')
            elif np.linalg.norm(desired_body) > .04 and np.linalg.norm(v) < .01 and not reason:
                reason = 'collision planner chose to stop: nearest %s' % report.get('limiting_obstacle', '?')
            cmd.linear.x, cmd.linear.y, cmd.angular.z = float(v[0]), float(v[1]), float(w)
            self.flare_logging(now, obstacles, desired_body, report, latency)
        elif not reason:
            reason = intent.state.lower()
        if view.depth is not None:
            target_depth = view.depth if intent.depth is None else float(intent.depth)
            if intent.state not in ('IDLE', 'ESTOP'):
                self.depth_pub.publish(Float64(data=target_depth))
        if intent.manipulator is not None and not self.estop and self.fsm.profile == 'full_tasks':
            manipulator_goal = dict(intent.manipulator)
            if self.fsm.magnetic_gripper:
                manipulator_goal['magnet'] = self.fsm.magnet_enabled
            self.manip_pub.publish(String(data=json.dumps(manipulator_goal)))
        self.pub.publish(cmd)
        self.last_command = np.array([cmd.linear.x, cmd.linear.y])
        moving_states = intent.state not in ('IDLE', 'FINISHED', 'ESTOP')
        paused = bool(reason) and moving_states
        if paused:
            if self.pause_since is None:
                self.pause_since = now
            if reason != self.last_pause:
                key = reason.split(':')[0]
                self.pause_counts[key] = self.pause_counts.get(key, 0) + 1
                self.events.publish(String(data=json.dumps({'event': 'motion_hold', 'reason': reason, 'state': intent.state,
                                                            'report': report})))
        else:
            self.pause_since = None
        self.last_pause = reason if paused else ''
        if intent.event:
            self.events.publish(String(data=json.dumps({'event': intent.event, 'state': intent.state})))
        self.previous_state = intent.state
        status = {'state': intent.state, 'profile': self.fsm.profile, 'reason': reason, 'motion': mode,
                  'command': [cmd.linear.x, cmd.linear.y, cmd.angular.z], 'camera': intent.camera,
                  'speed_m_s': float(np.linalg.norm(self.velocity)), 'localization_std_m': view.sigma,
                  'localization_ok': view.localization_ok, 'tracking_state': self.estimator_status.get('tracking_state'),
                  'goal': None if goal is None else goal.tolist(), 'tool_xy': tool_world_xy(self.position, yaw_now).tolist(),
                  'position': self.position.tolist(), 'yaw': yaw_now, 'depth': view.depth, 'altitude': view.altitude,
                  'vehicle_bottom_z': vehicle_bottom, 'collision_check': report, 'pause_counts': self.pause_counts,
                  'pause_duration_s': 0. if self.pause_since is None else now - self.pause_since, 'route_replans': self.route_replans,
                  'global_path': global_path, 'tasks': self.fsm.task, 'retries': self.fsm.retries,
                  'flare_order_received': self.flare_order_text, 'mission_elapsed_s': view.mission_elapsed,
                  'map_revision': int(self.revision), 'manipulator': view.manipulator,
                  'planner_compute_ms': 1000 * (time.perf_counter() - wall_start)}
        text = String(data=json.dumps(status, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o)))
        self.status_pub.publish(text)
        self.mission_pub.publish(text)

    def flare_logging(self, now, obstacles, desired_body, report, latency):
        """Explicit flare-avoidance trigger log (distance definitions in docs/INTERFACES.md)."""
        flares = [o for o in obstacles if 'flare' in o.label]
        if not flares:
            self.avoid_was_active = False
            return
        nearest = min(flares, key=lambda o: np.linalg.norm(o.position))
        centre = float(np.linalg.norm(nearest.position))
        speed = float(np.linalg.norm(self.velocity))
        trigger = avoidance_threshold(speed, nearest.radius, CIRCUMSCRIBED_RADIUS, self.p('clearance_margin'),
                                      self.p('braking_acceleration'), latency, 0., self.p('avoidance_min_range'))
        on_path = False
        if np.linalg.norm(desired_body) > .03:
            direction = desired_body / np.linalg.norm(desired_body)
            along = float(nearest.position @ direction)
            lateral = abs(float(direction[0] * nearest.position[1] - direction[1] * nearest.position[0]))
            on_path = along > 0 and lateral < nearest.radius + HULL_WIDTH / 2 + self.p('clearance_margin') + .15
        active = on_path and centre <= trigger
        if active and not self.avoid_was_active:
            surface = centre - nearest.radius - HULL_LENGTH / 2
            self.events.publish(String(data=json.dumps({
                'event': 'flare_avoidance_started', 'label': nearest.label, 'track_id': int(nearest.track_id),
                'centre_to_axis_m': centre, 'trigger_distance_m': trigger, 'front_surface_clearance_m': surface,
                'speed_m_s': speed, 'latency_s': latency, 'stopping_distance_m': stopping_distance(speed, self.p('braking_acceleration'), latency),
                'definition': 'centre_to_axis = horizontal distance from hull centre to flare axis; trigger = max(min_range, '
                              'R_circumscribed + R_flare + margin + v*latency + v^2/(2a))'})))
        self.avoid_was_active = active

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.info.resolution = self.grid.resolution
        msg.info.height, msg.info.width = self.grid.logodds.shape
        msg.info.origin.position.x, msg.info.origin.position.y = float(self.grid.bounds[0]), float(self.grid.bounds[2])
        msg.info.origin.orientation.w = 1.
        values = np.rint(100 / (1 + np.exp(-self.grid.logodds))).astype(int)
        values[~self.grid.observed] = -1
        msg.data = values.ravel().tolist()
        self.map_pub.publish(msg)
        path = Path()
        path.header = msg.header
        for xy in self.display_path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = map(float, xy)
            pose.pose.position.z = float(self.position[2])
            pose.pose.orientation.w = 1.
            path.poses.append(pose)
        self.path_pub.publish(path)


def main():
    run(AutonomyPlanner)
