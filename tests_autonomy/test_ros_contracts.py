"""Node constructor and message-flow contracts with ROS stand-ins (no middleware).

This is not a ROS/Gazebo integration test (those are the native mission runs in
docs/VALIDATION.md). It catches entry-point, topic, frame, QoS-object and
publisher-contract errors, and checks the safety-relevant behaviour of each node
with synthetic inputs: single command publishers, truth isolation, e-stop,
communication validation, manipulator feedback, referee scoring.
"""
import copy
import importlib
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/auv_autonomy'), str(ROOT / 'src/object_detection_auv')]
from object_detection import pipeline as _pipeline  # noqa: F401  (native imports before patching)
from auv_autonomy.scenario import generate_layout
from auv_autonomy.comms import encode_order


def vector(**kwargs):
    return types.SimpleNamespace(x=kwargs.get('x', 0.), y=kwargs.get('y', 0.), z=kwargs.get('z', 0.),
                                 w=kwargs.get('w', 1.))


def stamp_of(t):
    return types.SimpleNamespace(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


class Message:
    defaults = {}

    def __init__(self, **kwargs):
        self.header = types.SimpleNamespace(stamp=stamp_of(5.), frame_id='')
        self.pose = types.SimpleNamespace(pose=types.SimpleNamespace(position=vector(), orientation=vector()),
                                          covariance=[0.] * 36)
        self.pose.position, self.pose.orientation = vector(), vector()
        self.twist = types.SimpleNamespace(twist=types.SimpleNamespace(linear=vector(), angular=vector()),
                                           covariance=[0.] * 36)
        self.transform = types.SimpleNamespace(translation=vector(), rotation=vector())
        self.normal, self.direction = vector(), vector()
        self.orientation = vector()
        self.orientation_covariance = [0.] * 9
        self.scale = vector()
        self.color = types.SimpleNamespace(r=0., g=0., b=0., a=0.)
        self.lifetime = types.SimpleNamespace(sec=0, nanosec=0)
        self.info = types.SimpleNamespace(origin=types.SimpleNamespace(position=vector(), orientation=vector()))
        self.bbox = types.SimpleNamespace(center=types.SimpleNamespace(position=vector()), size_x=0., size_y=0.)
        self.hypothesis = types.SimpleNamespace(class_id='', score=0.)
        self.linear, self.angular = vector(), vector()
        self.detections, self.results, self.targets, self.points, self.markers, self.poses = [], [], [], [], [], []
        self.data = False
        self.valid = False
        self.normal_valid = False
        self.covariance = [0.] * 9
        self.position = vector()
        self.position_covariance = [0.] * 9
        self.observed_at = stamp_of(5.)
        self.sec, self.nanosec = 0, 0
        for key, factory in self.defaults.items():
            setattr(self, key, factory())
        self.__dict__.update(kwargs)


def message_type(type_name, **defaults):
    return type(type_name, (Message,), {'defaults': defaults})


TYPES = {name: message_type(name) for name in [
    'Image', 'CameraInfo', 'Imu', 'PointCloud', 'Range', 'LaserScan', 'Odometry', 'OccupancyGrid', 'Path',
    'PoseStamped', 'TransformStamped', 'Point32', 'Float64', 'Bool', 'String', 'UInt32', 'Twist',
    'Detection2DArray', 'Detection2D', 'ObjectHypothesisWithPose', 'Marker', 'MarkerArray',
    'Target', 'TargetArray', 'HydrophoneFrame', 'PingerBearing', 'PingerEstimate', 'Time']}
TYPES['JointState'] = message_type('JointState', name=list, position=list, velocity=list, effort=list)
TYPES['BallObservation'] = message_type(
    'BallObservation', camera=str, label=str, context=str, flare_colour=str, pixel_u=float, pixel_v=float,
    pixel_radius=float, confidence=float, method=str)
TYPES['BallObservationArray'] = message_type('BallObservationArray', balls=list)
TYPES['ManipulatorState'] = message_type(
    'ManipulatorState', extension=float, extension_command=float, finger_positions=list, finger_command=float,
    fingers_closed=bool, fingers_open=bool, ball_present=bool, visual_possession=bool,
    visual_check_available=bool, stalled=bool, state=str, last_event=str)
TYPES['Range'].ULTRASOUND = 0
for i, value in enumerate(['CYLINDER', 'SPHERE', 'ADD']):
    setattr(TYPES['Marker'], value, i)


class Publisher:
    def __init__(self, msg_type, topic, qos):
        self.msg_type, self.topic, self.qos, self.messages = msg_type, topic, qos, []

    def publish(self, msg):
        assert isinstance(msg, self.msg_type), (self.topic, type(msg), self.msg_type)
        self.messages.append(msg)

    def get_subscription_count(self):
        return 1


class FakeNode:
    time = 5.
    overrides = {}

    def __init__(self, name):
        self.node_name = name
        self._parameters, self._pubs, self._subs, self.errors = {}, [], [], []

    @property
    def publishers(self):
        return tuple(self._pubs)

    def declare_parameter(self, name, default):
        self._parameters[name] = self.overrides.get(self.node_name, {}).get(name, default)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._parameters[name])

    def set_parameters(self, items):
        pass

    def create_publisher(self, msg_type, topic, qos):
        out = Publisher(msg_type, topic, qos)
        self._pubs.append(out)
        return out

    def create_subscription(self, msg_type, topic, callback, qos):
        self._subs.append((msg_type, topic, callback))
        return types.SimpleNamespace()

    def create_service(self, *args, **kwargs):
        return types.SimpleNamespace()

    def create_timer(self, *args, **kwargs):
        return types.SimpleNamespace()

    def get_clock(self):
        t = self.time
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            nanoseconds=int(t * 1e9), to_msg=lambda: TYPES['Time'](sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))))

    def get_logger(self):
        return types.SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: self.errors.append(a),
                                     warn=lambda *a, **k: self.errors.append(a),
                                     error=lambda *a, **k: self.errors.append(a))

    # test helpers
    def deliver(self, topic, msg):
        callbacks = [cb for _, t, cb in self._subs if t == topic]
        assert callbacks, '%s does not subscribe to %s' % (self.node_name, topic)
        for cb in callbacks:
            cb(msg)

    def subscribed(self):
        return {t for _, t, _ in self._subs}

    def published(self, topic):
        found = [p for p in self._pubs if p.topic == topic]
        assert found, '%s does not publish %s' % (self.node_name, topic)
        return found[0]


class Bridge:
    def imgmsg_to_cv2(self, msg, encoding='bgr8'):
        return cv2.cvtColor(msg.image, cv2.COLOR_BGR2GRAY) if encoding == 'mono8' else msg.image

    def cv2_to_imgmsg(self, image, encoding='bgr8'):
        return TYPES['Image'](image=image, encoding=encoding)


class Broadcaster:
    def __init__(self, node):
        self.messages = []

    def sendTransform(self, msg):
        self.messages.append(msg)


QOS = types.SimpleNamespace(depth=5, reliability='best_effort', durability='volatile', history='keep_last')

NODE_MODULES = ['vo_node', 'sim_sensors', 'detector_node', 'localizer_node', 'acoustic_node', 'planner_node',
                'controller', 'task_perception_node', 'manipulator_node', 'comms_node', 'sim_topside_modem',
                'evaluation_node', 'sensor_fault_injector', 'green_light_receiver', 'sim_topside_light',
                'water_effects_node']


def load_modules():
    enum = lambda *names: types.SimpleNamespace(**{n: n.lower() for n in names})
    exports = {
        'rclpy': {}, 'rclpy.node': {'Node': FakeNode},
        'rclpy.qos': {'qos_profile_sensor_data': QOS, 'QoSProfile': lambda **kw: types.SimpleNamespace(**kw),
                      'DurabilityPolicy': enum('TRANSIENT_LOCAL', 'VOLATILE'),
                      'ReliabilityPolicy': enum('RELIABLE', 'BEST_EFFORT'), 'HistoryPolicy': enum('KEEP_LAST')},
        'ament_index_python': {},
        'ament_index_python.packages': {'get_package_share_directory':
                                        lambda name: str(ROOT / 'src/object_detection_auv/object_detection')},
        'sensor_msgs': {},
        'sensor_msgs.msg': {n: TYPES[n] for n in ['Image', 'CameraInfo', 'Imu', 'PointCloud', 'Range', 'LaserScan',
                                                  'JointState']},
        'nav_msgs': {}, 'nav_msgs.msg': {n: TYPES[n] for n in ['Odometry', 'OccupancyGrid', 'Path']},
        'geometry_msgs': {}, 'geometry_msgs.msg': {n: TYPES[n] for n in ['PoseStamped', 'TransformStamped', 'Point32',
                                                                         'Twist']},
        'std_msgs': {}, 'std_msgs.msg': {n: TYPES[n] for n in ['Float64', 'Bool', 'String', 'UInt32']},
        'std_srvs': {}, 'std_srvs.srv': {'Trigger': type('Trigger', (), {})},
        'vision_msgs': {}, 'vision_msgs.msg': {n: TYPES[n] for n in ['Detection2DArray', 'Detection2D',
                                                                      'ObjectHypothesisWithPose']},
        'visualization_msgs': {}, 'visualization_msgs.msg': {n: TYPES[n] for n in ['Marker', 'MarkerArray']},
        'auv_nav_msgs': {},
        'auv_nav_msgs.msg': {n: TYPES[n] for n in ['Target', 'TargetArray', 'HydrophoneFrame', 'PingerBearing',
                                                   'PingerEstimate', 'BallObservation', 'BallObservationArray',
                                                   'ManipulatorState']},
        'builtin_interfaces': {}, 'builtin_interfaces.msg': {'Time': TYPES['Time']},
        'cv_bridge': {'CvBridge': Bridge}, 'tf2_ros': {'TransformBroadcaster': Broadcaster}}
    modules = {}
    for name, attributes in exports.items():
        modules[name] = types.ModuleType(name)
        vars(modules[name]).update(attributes)
    with patch.dict(sys.modules, modules):
        for name in list(sys.modules):
            if name.startswith('auv_autonomy.') and name.split('.')[-1] in NODE_MODULES + ['runtime', 'ros_utils']:
                del sys.modules[name]
        return {name: importlib.import_module('auv_autonomy.' + name) for name in NODE_MODULES}


MODULES = load_modules()


def odometry(t, position=(0., 0., -.65), yaw=0., velocity=(0., 0.), sigma=.04):
    odom = TYPES['Odometry']()
    odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp_of(t), 'odom', 'base_link'
    odom.pose.pose.position = vector(x=position[0], y=position[1], z=position[2])
    odom.pose.pose.orientation = vector(z=np.sin(yaw / 2), w=np.cos(yaw / 2))
    odom.pose.covariance = np.diag([sigma ** 2] * 3 + [.001] * 3).ravel().tolist()
    odom.twist.twist.linear = vector(x=velocity[0], y=velocity[1])
    return odom


def detector():
    fake = types.SimpleNamespace(process=lambda *a, **k: [])
    with patch.object(MODULES['detector_node'], 'ShapeColourPipeline', return_value=fake):
        return MODULES['detector_node'].ThreeCameraDetector()


class RosContractTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.layout = generate_layout(3, flare_order='R-B-Y')
        self.scenario = Path(self.tmp.name) / 'scenario.json'
        self.scenario.write_text(json.dumps(self.layout))
        FakeNode.overrides = {'simulated_sensors': {'scenario_file': str(self.scenario)},
                              'navigation_evaluation': {'scenario_file': str(self.scenario),
                                                        'results_file': str(Path(self.tmp.name) / 'results.json')},
                              'sim_topside_modem': {'scenario_file': str(self.scenario), 'team_delay': 1.0,
                                                    'corrupt_probability': 0., 'p_close': .99, 'loss_per_m': 0.}}
        FakeNode.time = 5.

    def tearDown(self):
        self.tmp.cleanup()

    def all_nodes(self):
        m = MODULES
        return [detector(), m['vo_node'].VisualEstimator(), m['sim_sensors'].SimulatedSensors(),
                m['localizer_node'].MetricLocalizer(), m['acoustic_node'].AcousticEstimator(),
                m['planner_node'].AutonomyPlanner(), m['controller'].MetricController(),
                m['task_perception_node'].TaskPerception(), m['manipulator_node'].ManipulatorSupervisor(),
                m['comms_node'].CommsReceiver(), m['sim_topside_modem'].TopsideModem(),
                m['evaluation_node'].Evaluation(), m['sensor_fault_injector'].SensorFaultInjector()]

    # ── structure ────────────────────────────────────────────────────
    def test_all_nodes_construct_and_command_publishers_are_unique(self):
        nodes = self.all_nodes()
        pubs = [p.topic for n in nodes for p in n.publishers]
        for topic in ['/cmd_vel', '/cmd_vel_ramped', '/cmd_depth', '/manipulator/goal', '/claw/extend_cmd',
                      '/claw/finger_cmd', '/mission/flare_order', '/localization/odom']:
            self.assertEqual(pubs.count(topic), 1, topic)
        owners = {p.topic: n.node_name for n in nodes for p in n.publishers}
        self.assertEqual(owners['/cmd_vel'], 'autonomy_planner')
        self.assertEqual(owners['/cmd_vel_ramped'], 'autonomy_controller')
        self.assertEqual(owners['/manipulator/goal'], 'autonomy_planner')

    def test_simulation_truth_reaches_only_simulation_nodes(self):
        allowed = {'simulated_sensors', 'navigation_evaluation', 'sim_topside_modem'}
        for node in self.all_nodes():
            truth = {t for t in node.subscribed() if t == '/ground_truth' or t.startswith('/sim/')}
            if node.node_name not in allowed:
                self.assertFalse(truth, (node.node_name, truth))

    # ── communication ────────────────────────────────────────────────
    def test_comms_receiver_validates_frames_and_requires_two_frames_to_replace(self):
        rx = MODULES['comms_node'].CommsReceiver()
        rx.deliver('/comms/modem_rx', TYPES['String'](data='$SAUVC,ORDER,R-B-Y*00'))   # bad checksum
        self.assertFalse(rx.published('/mission/flare_order').messages)
        rx.deliver('/comms/modem_rx', TYPES['String'](data=encode_order('R-B-Y')))
        self.assertEqual(rx.published('/mission/flare_order').messages[-1].data, 'R-B-Y')
        rx.deliver('/comms/modem_rx', TYPES['String'](data=encode_order('Y-R-B')))
        self.assertEqual(len(rx.published('/mission/flare_order').messages), 1)          # once is not enough
        rx.deliver('/comms/modem_rx', TYPES['String'](data=encode_order('Y-R-B')))
        self.assertEqual(rx.published('/mission/flare_order').messages[-1].data, 'Y-R-B')

    def test_topside_modem_transmits_only_after_navigation_is_complete(self):
        modem = MODULES['sim_topside_modem'].TopsideModem()
        modem.deliver('/ground_truth', odometry(5., (-11., 0., -.6)))
        for t in np.arange(5., 15., .5):
            FakeNode.time = t
            modem.loop()
        self.assertFalse(modem.published('/comms/modem_rx').messages)
        modem.deliver('/sim/referee/events', TYPES['String'](data=json.dumps({'event': 'navigation_complete', 't': 15.})))
        for t in np.arange(15., 25., .05):
            FakeNode.time = t
            modem.loop()
        frames = [m.data for m in modem.published('/comms/modem_rx').messages]
        self.assertTrue(frames)
        self.assertIn(encode_order('R-B-Y'), frames)

    # ── manipulator / controller safety ──────────────────────────────
    def test_manipulator_reports_measured_state_and_holds_on_estop(self):
        manip = MODULES['manipulator_node'].ManipulatorSupervisor()
        manip.loop()
        self.assertEqual(manip.published('/manipulator/state').messages[-1].state, 'FAULT')     # no joint feedback yet
        joints = TYPES['JointState'](name=['claw_extend'] + ['claw_finger_%d' % i for i in range(4)],
                                     position=[0., 0., 0., 0., 0.], velocity=[0.] * 5)
        manip.deliver('/joint_states', joints)
        manip.deliver('/claw/presence', TYPES['Bool'](data=True))
        manip.loop()
        state = manip.published('/manipulator/state').messages[-1]
        self.assertTrue(state.fingers_closed and state.ball_present)
        self.assertEqual(state.state, 'HOLDING_BALL')
        manip.deliver('/manipulator/goal', TYPES['String'](data=json.dumps({'extension': .2, 'finger': .9})))
        manip.loop()
        self.assertAlmostEqual(manip.published('/claw/extend_cmd').messages[-1].data, .2)
        count = len(manip.published('/claw/extend_cmd').messages)
        manip.deliver('/mission/estop', TYPES['Bool'](data=True))
        manip.loop()
        self.assertEqual(len(manip.published('/claw/extend_cmd').messages), count)            # no actuator command

    def test_controller_estop_zeroes_output_and_descent_respects_claw(self):
        ctrl = MODULES['controller'].MetricController()
        ctrl.deliver('/depth_sensor', TYPES['Float64'](data=1.0))
        ctrl.deliver('/cmd_depth', TYPES['Float64'](data=1.4))
        from auv_autonomy.vehicle import ClawState, lowest_point_base_z, DOWN_CAMERA_MOUNT
        rng = TYPES['Range'](range=.35, min_range=.08, max_range=8.)
        ctrl.deliver('/sensors/altitude', rng)
        # rope paid out so that the magnet + ball hang ~0.33 m below the down camera (2 cm above the floor)
        extension = .25
        below = DOWN_CAMERA_MOUNT[2] - lowest_point_base_z(ClawState(extension=extension, holding_ball=True))
        extension += .33 - below
        joints = TYPES['JointState'](name=['claw_extend'], position=[extension])
        ctrl.deliver('/joint_states', joints)
        ctrl.deliver('/claw/presence', TYPES['Bool'](data=True))
        twist = TYPES['Twist']()
        twist.linear = vector(x=.2)
        ctrl.deliver('/cmd_vel', twist)
        FakeNode.time = 5.02
        ctrl.loop()
        status = json.loads(ctrl.published('/control/status').messages[-1].data)
        self.assertIn('bottom clearance', status['hold'])                  # extended claw near the floor
        self.assertGreaterEqual(ctrl.published('/cmd_vel_ramped').messages[-1].linear.z, 0.)
        ctrl.deliver('/mission/estop', TYPES['Bool'](data=True))
        FakeNode.time = 5.04
        ctrl.loop()
        out = ctrl.published('/cmd_vel_ramped').messages[-1]
        self.assertEqual((out.linear.x, out.linear.y, out.linear.z, out.angular.z), (0., 0., 0., 0.))

    def test_controller_keeps_the_world_direction_while_the_hull_turns(self):
        # The planner converts a world velocity (+x here) into the body frame at 10 Hz while the
        # hull yaws at 0.35 rad/s (gate-search sweep). The controller output, seen in the pool
        # frame, must keep pointing along +x (straight line), not turn with the hull.
        def run(compensate):
            FakeNode.overrides['autonomy_controller'] = {'yaw_compensation': compensate}
            ctrl = MODULES['controller'].MetricController()
            t, yaw, worst = 5., 0., 0.
            for k in range(250):
                t += .02
                FakeNode.time = t
                yaw += .35 * .02
                ctrl.deliver('/localization/odom', odometry(t, (0., 0., -.6), yaw=yaw))
                ctrl.deliver('/depth_sensor', TYPES['Float64'](data=.6))
                ctrl.deliver('/cmd_depth', TYPES['Float64'](data=.6))
                ctrl.deliver('/sensors/altitude', TYPES['Range'](range=1.2, min_range=.08, max_range=8.))
                if k % 5 == 0:                                           # planner at 10 Hz
                    twist = TYPES['Twist']()
                    c, s_ = math.cos(yaw), math.sin(yaw)
                    twist.linear = vector(x=c * .3, y=-s_ * .3)          # R(-yaw) [0.3, 0]
                    twist.angular = vector(z=.35)
                    ctrl.deliver('/cmd_vel', twist)
                ctrl.loop()
                out = ctrl.published('/cmd_vel_ramped').messages[-1]
                world = np.array([math.cos(yaw) * out.linear.x - math.sin(yaw) * out.linear.y,
                                  math.sin(yaw) * out.linear.x + math.cos(yaw) * out.linear.y])
                if k > 100 and np.linalg.norm(world) > .1:              # after the acceleration ramp
                    worst = max(worst, abs(math.atan2(world[1], world[0])))
            FakeNode.overrides.pop('autonomy_controller', None)
            return worst
        compensated, uncompensated = run(True), run(False)
        self.assertLess(compensated, math.radians(1.))
        self.assertGreater(uncompensated, compensated)

    def test_controller_rises_when_descent_is_obstructed(self):
        # Commanded down, altitude permits it, but the depth does not change (the hull
        # rests on a drum rim): after 1.5 s the controller limits the depth above it.
        ctrl = MODULES['controller'].MetricController()
        ctrl.deliver('/sensors/altitude', TYPES['Range'](range=.9, min_range=.08, max_range=8.))
        t = 5.
        for k in range(150):
            t += .02
            FakeNode.time = t
            if k % 3 == 0:
                ctrl.deliver('/depth_sensor', TYPES['Float64'](data=.78))
                ctrl.deliver('/cmd_depth', TYPES['Float64'](data=.94))
                ctrl.deliver('/sensors/altitude', TYPES['Range'](range=.9, min_range=.08, max_range=8.))
            ctrl.loop()
        status = json.loads(ctrl.published('/control/status').messages[-1].data)
        self.assertIn('descent obstructed', status['hold'])
        self.assertAlmostEqual(status['obstruction_depth_m'], .70, places=2)
        self.assertGreater(ctrl.published('/cmd_vel_ramped').messages[-1].linear.z, 0.)    # rising off the obstacle

    def test_planner_idle_holds_and_estop_blocks_start(self):
        planner = MODULES['planner_node'].AutonomyPlanner()
        planner.autostart = False
        planner.deliver('/depth_sensor', TYPES['Float64'](data=.45))
        planner.loop()
        self.assertEqual(planner.fsm.state, 'IDLE')
        self.assertEqual(planner.published('/cmd_vel').messages[-1].linear.x, 0.)
        planner.deliver('/mission/estop', TYPES['Bool'](data=True))
        response = planner.srv_start(None, types.SimpleNamespace(success=None, message=''))
        self.assertFalse(response.success)
        status = json.loads(planner.published('/mission/status').messages[-1].data)
        self.assertIn('state', status)

    def test_planner_drops_the_inflated_wall_prior_when_the_sonar_sees_the_wall(self):
        # start frame of the SAUVC 2027 pool: side wall at y = -18.5 m (pool_bounds)
        planner = MODULES['planner_node'].AutonomyPlanner()
        planner.time = 10.
        for t in (9.8, 10., 10.2):
            planner.deliver('/localization/odom', odometry(t, (16.5, -16.05, -.5), yaw=-1.12, sigma=1.))
        prior = planner.wall_obstacles(1., 10.)
        self.assertTrue(prior)                                     # no scan yet: prior inflated by 2 sigma
        self.assertTrue(all(o.label == 'pool_wall_prior' and o.radius > 2. for o in prior))
        scan = TYPES['LaserScan']()
        scan.header.stamp = stamp_of(10.)
        scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max = -np.pi, np.radians(2.), .05, 6.
        angles = scan.angle_min + np.arange(180) * scan.angle_increment
        world = angles - 1.12
        with np.errstate(divide='ignore'):
            wall = np.where(np.sin(world) < -1e-6, (-18.5 + 16.05) / np.sin(world), np.inf)  # wall y = -18.5
        scan.ranges = np.clip(wall, .05, 6.).tolist()
        planner.deliver('/sensors/obstacle_scan', scan)
        self.assertAlmostEqual(planner.wall_observed(1, -18.5, 1., 10.), 2.45, places=2)
        self.assertEqual(planner.wall_obstacles(1., 10.), [])     # measured wall: its echoes are the obstacles
        # a wall echo far from where the prior expects it does not remove the prior
        scan.ranges = np.clip(wall * 2.2, .05, 6.).tolist()
        planner.deliver('/sensors/obstacle_scan', scan)
        self.assertIsNone(planner.wall_observed(1, -18.5, .3, 10.))

    def test_planner_faces_the_travel_direction_and_turns_before_driving(self):
        # v4.0.3 heading policy: a long cruise leg 90 deg to the left is driven nose first, after
        # turning (nearly) in place - no crab walk, no arc.
        from auv_autonomy.mission_fsm import Intent
        FakeNode.overrides['autonomy_planner'] = {'require_obstacle_sonar': False}
        planner = MODULES['planner_node'].AutonomyPlanner()
        FakeNode.overrides.pop('autonomy_planner', None)
        planner.autostart = False
        planner.fsm.start(1.)
        goal = np.array([0., 8.])
        planner.fsm.step = lambda view: Intent('FLARE_SEARCH', goal=goal, yaw=0., depth=.65, motion='cruise')

        def tick(t, yaw):
            planner.time = t
            planner.deliver('/localization/odom', odometry(t, (0., 0., -.65), yaw=yaw))
            planner.deliver('/localization/valid', TYPES['Bool'](data=True))
            planner.deliver('/depth_sensor', TYPES['Float64'](data=.65))
            planner.loop()
            return planner.published('/cmd_vel').messages[-1]
        for k in range(3):
            cmd = tick(10. + .1 * k, 0.)
        self.assertGreater(cmd.angular.z, .2)                                 # turning left, toward the goal
        self.assertLess(math.hypot(cmd.linear.x, cmd.linear.y), .05)          # nearly in place first
        for k in range(3):
            cmd = tick(11. + .1 * k, math.pi / 2)
        self.assertGreater(cmd.linear.x, .1)                                  # then straight ahead, nose first
        self.assertLess(abs(cmd.linear.y), .03)
        self.assertLess(abs(cmd.angular.z), .08)                              # (path grid offset only)

    def test_planner_survives_a_mission_logic_exception_and_surfaces_if_it_persists(self):
        planner = MODULES['planner_node'].AutonomyPlanner()
        planner.autostart = False
        planner.fsm.start(1.)
        planner.fsm.state = 'FLARE_SEARCH'
        def broken(view):
            raise ValueError('synthetic bug')
        planner.fsm.step = broken
        for t, expected in ((10., .8), (14., 0.)):
            planner.time = t
            planner.deliver('/depth_sensor', TYPES['Float64'](data=.8))
            planner.loop()                               # must not raise
            self.assertAlmostEqual(planner.published('/cmd_depth').messages[-1].data, expected)
            self.assertEqual(planner.published('/cmd_vel').messages[-1].linear.x, 0.)
        events = [json.loads(m.data) for m in planner.published('/planner/events').messages]
        self.assertTrue(any(e.get('event') == 'fsm_exception' and 'synthetic bug' in e.get('error', '') for e in events))

    def test_planner_corrects_the_square_from_one_up_camera_marker(self):
        planner = MODULES['planner_node'].AutonomyPlanner()
        for t in (4.8, 5., 5.2, 9.8, 10., 10.2):
            planner.deliver('/localization/odom', odometry(t, (3., 4.4, -.8), yaw=np.pi))
        front = {'stamp': 5., 'camera': 'front', 'markers': 3, 'valid': True, 'centre_base_level': [.75, 0.],
                 'yaw_base_level': 0., 'rms_m': .1, 'inliers': 3, 'centre_std_m': .2,
                 'marker_xy_base_level': [[-.3, 0.], [-.3, 1.], [-.3, -1.]]}
        planner.deliver('/perception/surfacing_square', TYPES['String'](data=json.dumps(front)))
        np.testing.assert_allclose(planner.square['centre'], [2.25, 4.4], atol=1e-6)    # 0.25 m off (truth 2.0)
        # later: one marker directly above the vehicle (base-level frame, vehicle facing -x)
        up = {'stamp': 10., 'camera': 'up', 'markers': 1, 'valid': False, 'marker_xy_base_level': [[0., 0.]]}
        planner.deliver('/perception/surfacing_square', TYPES['String'](data=json.dumps(up)))
        self.assertEqual(planner.square['camera'], 'up')
        self.assertIn('marker correction', planner.square['method'])
        np.testing.assert_allclose(planner.square['centre'], [2.0, 4.4], atol=1e-6)
        self.assertLess(planner.square['std'], .1)

    # ── referee / evaluator ──────────────────────────────────────────
    def world(self, t, robot, contacts=(), objects=None):
        data = {'t': t, 'robot': list(robot) + [0., 0., 0., 1.], 'contacts': list(contacts), 'objects': objects or {}}
        return TYPES['String'](data=json.dumps(data))

    def test_referee_scores_whole_hull_gate_pass_and_releases_order_event(self):
        ev = MODULES['evaluation_node'].Evaluation()
        gate = next(p for p in self.layout['props'] if p['kind'] == 'gate')
        normal = np.array([np.cos(gate['yaw']), np.sin(gate['yaw'])])
        z = gate['z'] + .75
        for i, along in enumerate(np.linspace(-2., 1.2, 60)):
            t = 10. + i * .2
            FakeNode.time = t
            xy = np.array([gate['x'], gate['y']]) + along * normal
            odom = odometry(t, (xy[0], xy[1], z), yaw=gate['yaw'])
            ev.deliver('/ground_truth', odom)
        self.assertTrue(ev.score['navigation'])
        events = [json.loads(m.data)['event'] for m in ev.published('/sim/referee/events').messages]
        self.assertIn('navigation_complete', events)

    def test_referee_counts_wall_touches_and_auto_aborts(self):
        ev = MODULES['evaluation_node'].Evaluation()
        ev.deliver('/ground_truth', odometry(5., (-11.7, 0., -.6)))
        FakeNode.time = 6.
        ev.deliver('/ground_truth', odometry(6., (-11., 0., -.6)))          # moving: run started
        contact = {'self': 'auv::base_link::c', 'other': 'competition_pool_model::wall_left::collision',
                   'model': 'competition_pool_model', 'depth': .01}
        t = 7.
        for _ in range(5):
            ev.deliver('/sim/world_state', self.world(t, (-11., 0., -.6), [contact]))
            t += 1.
            ev.deliver('/sim/world_state', self.world(t, (-11., 0., -.6), []))
            t += 1.
        self.assertGreaterEqual(ev.wall_ep.count, 5)
        self.assertTrue(ev.score['ended'])
        self.assertIn('automatic', ev.score['aborted'])

    def test_referee_acquisition_requires_first_release_and_ball_at_rest_in_drum(self):
        ev = MODULES['evaluation_node'].Evaluation()
        ev.deliver('/ground_truth', odometry(5., (-11.7, 0., -.6)))
        FakeNode.time = 6.
        ev.deliver('/ground_truth', odometry(6., (-11., 0., -.6)))
        drum = next(p for p in self.layout['props'] if p['kind'] == 'blue_drum')
        ev.deliver('/sim/gripper_state', TYPES['String'](data=json.dumps({'events': ['released payload_ball'],
                                                                          'attached': ''})))
        resting = [drum['x'], drum['y'], drum['z'] + .03, 0., 0., 0., 1.]
        for i in range(40):
            FakeNode.time = 7. + i * .1
            ev.deliver('/sim/world_state', self.world(7. + i * .1, (drum['x'], drum['y'], -.6), [],
                                                      {'payload_ball': resting}))
        self.assertIsNotNone(ev.score['acquisition'])
        self.assertEqual(ev.score['acquisition']['points'], 30)

    def test_referee_reacquisition_requires_physical_possession_after_zone_exit(self):
        ev = MODULES['evaluation_node'].Evaluation()
        ev.deliver('/ground_truth', odometry(5., (-11.7, 0., -.6)))
        ev.left_zone_after_drop = True
        gripper = lambda closed, distance, attached='': TYPES['String'](data=json.dumps(
            {'events': [], 'attached': attached, 'fingers_closed': closed, 'nearest_object_distance': distance}))
        for i in range(20):                                   # fingers closed but ball 5 cm away: not held
            FakeNode.time = 10. + i * .2
            ev.deliver('/sim/gripper_state', gripper(True, .05))
        self.assertFalse(ev.picked_after_exit)
        for i in range(30):                                   # ball enclosed by the closed cage for 6 s
            FakeNode.time = 20. + i * .2
            ev.deliver('/sim/gripper_state', gripper(True, .022))
        self.assertTrue(ev.picked_after_exit)
        ev.end(26., 'test')
        self.assertTrue(ev.score['reacquisition'])
        ev2 = MODULES['evaluation_node'].Evaluation()
        ev2.left_zone_after_drop, ev2.picked_after_exit = True, True
        FakeNode.time = 30.
        ev2.deliver('/sim/gripper_state', gripper(False, .30))          # dropped before the end
        ev2.end(31., 'test')
        self.assertFalse(ev2.score['reacquisition'])

    def test_referee_qualification_requires_both_passes(self):
        layout = generate_layout(5, 'qualification')
        path = Path(self.tmp.name) / 'qual.json'
        path.write_text(json.dumps(layout))
        FakeNode.overrides['navigation_evaluation'] = {'scenario_file': str(path), 'results_file': ''}
        ev = MODULES['evaluation_node'].Evaluation()
        gate = layout['props'][0]
        t = 5.
        ev.deliver('/ground_truth', odometry(t, tuple(layout['spawn'])))
        # SAUVC 2027 qualification lane: start at the shallow-end wall, pass the gate in -y, U-turn,
        # pass back in +y (the gate yaw is -pi/2: its normal points away from the start wall).
        track = [(gate['x'], y, -math.pi / 2) for y in np.linspace(gate['y'] + 2.5, gate['y'] - 1.2, 50)]
        track += [(gate['x'], y, math.pi / 2) for y in np.linspace(gate['y'] - 1.2, gate['y'] + 1.2, 50)]
        for x, y, yaw in track:
            t += .2
            FakeNode.time = t
            ev.deliver('/ground_truth', odometry(t, (x, y, -.5), yaw=yaw))
        self.assertEqual(ev.qual['passes'], 2)
        self.assertEqual(ev.qual['points'], 2)
        self.assertTrue(ev.score['ended'])

    # ── green-lamp order link (XYZ Octagon, v4.0) ───────────────────────
    def test_simulated_lamp_sends_the_order_only_after_the_navigation_event(self):
        layout = generate_layout(11)
        path = Path(self.tmp.name) / 'lamp.json'
        path.write_text(json.dumps(layout))
        FakeNode.overrides['sim_topside_light'] = {'scenario_file': str(path), 'team_delay': 4.}
        FakeNode.time = 5.
        lamp = MODULES['sim_topside_light'].TopsideLight()
        lamp.loop()
        self.assertFalse(lamp.published('/sim/topside_light').messages[-1].data)      # dark before Navigation
        FakeNode.time = 10.
        lamp.deliver('/sim/referee/events', TYPES['String'](data=json.dumps({'event': 'navigation_complete'})))
        from auv_autonomy.optical_comms import encode_order as lamp_bits, BIT_PERIOD
        bits = lamp_bits(layout['flare_order'])
        states = []
        for k in range(len(bits)):
            FakeNode.time = 14. + (k + .5) * BIT_PERIOD
            lamp.loop()
            states.append(int(lamp.published('/sim/topside_light').messages[-1].data))
        self.assertEqual(states, bits)

    def test_receiver_decodes_the_lamp_from_rendered_camera_images(self):
        from auv_autonomy.optical_comms import encode_order as lamp_bits, lamp_state
        from auv_autonomy.geometry import FRONT_OPTICAL, yaw_matrix
        from auv_autonomy.vehicle import FRONT_CAMERA_MOUNT
        render_lamp = MODULES['water_effects_node'].render_lamp
        FakeNode.overrides['green_light_receiver'] = {'cameras': ['front']}
        receiver = MODULES['green_light_receiver'].GreenLightReceiver()
        w, h = 400, 300
        k = np.array([[238.5, 0., 200.], [0., 238.5, 150.], [0., 0., 1.]])
        receiver.deliver('/front_camera/camera_info', TYPES['CameraInfo'](width=w, height=h, k=k.ravel().tolist(),
                                                                             d=[0.] * 5))
        # vehicle 10 m from the lamp (start frame), facing it; lamp 0.35 m deep facing the arena
        position, yaw = np.array([9.5, 1.2, -.7]), math.pi + math.atan2(1.2 - .45, 9.5 + .5)
        lamp = {'position': [-.5, .45, -.35], 'direction': [1., 0., 0.], 'half_angle_deg': 60.}
        rotation = yaw_matrix(yaw)
        camera = position + rotation @ np.asarray(FRONT_CAMERA_MOUNT)
        bits, rng = lamp_bits('Y-B-R'), np.random.default_rng(5)
        background = np.zeros((h, w, 3), np.uint8)
        background[:] = (25, 80, 90)
        for i, t in enumerate(np.arange(6., 26., .1)):
            FakeNode.time = t
            receiver.deliver('/localization/odom', odometry(t, tuple(position), yaw=yaw))
            frame = np.clip(background + rng.normal(0., 2.5, background.shape), 0, 255).astype(np.uint8)
            if lamp_state(bits, t, 7.):
                frame = render_lamp(frame, k, rotation @ FRONT_OPTICAL, camera, lamp)
            image = TYPES['Image'](height=h, width=w, encoding='rgb8', step=3 * w, data=frame.tobytes())
            image.header.stamp = stamp_of(t)
            receiver.deliver('/front_camera/image_raw', image)
        sent = receiver.published('/comms/modem_rx').messages
        self.assertTrue(sent)
        self.assertEqual({m.data for m in sent}, {encode_order('Y-B-R')})
        receiver.publish_status()
        status = json.loads(receiver.published('/comms/light_status').messages[-1].data)
        self.assertEqual(status['order'], 'Y-B-R')
        self.assertGreater(status['cameras']['front']['contrast'], 12.)

    # ── stress-test tooling ──────────────────────────────────────────
    def test_fault_injector_drops_and_delays_without_changing_stamps(self):
        FakeNode.overrides['sensor_fault_injector'] = {'camera': 'down', 'drop_probability': .5, 'delay': .2}
        fault = MODULES['sensor_fault_injector'].SensorFaultInjector()
        for i in range(100):
            FakeNode.time = 5. + i * .05
            image = TYPES['Image']()
            image.header.stamp = stamp_of(5. + i * .05)
            fault.deliver('/down_camera/image_raw_src', image)
        FakeNode.time = 20.
        fault.flush()
        out = fault.published('/down_camera/image_raw').messages
        self.assertTrue(20 < len(out) < 80)
        self.assertEqual(fault.stats['received'], 100)

    # ── perception / localization flow ───────────────────────────────
    def test_overhead_drum_measurements_enter_the_map_as_down_camera_tracks(self):
        loc = MODULES['localizer_node'].MetricLocalizer()
        loc._parameters['show_window'] = False
        loc.deliver('/localization/odom', odometry(5., (10., 0., -.4)))
        loc.deliver('/localization/valid', TYPES['Bool'](data=True))
        target = TYPES['Target'](label='red_drum', camera='down', method='overhead_colour_disc', confidence=.9,
                                 radius=.3, height=.3, track_id=0, hits=0, range_from_camera=.7)
        target.position = vector(x=-.1, y=.05, z=-.95)
        target.position_covariance = (np.eye(3) * .01 ** 2).ravel().tolist()
        array = TYPES['TargetArray'](targets=[target])
        array.header.stamp, array.header.frame_id = stamp_of(5.), 'base_link'
        for _ in range(3):
            loc.deliver('/perception/overhead_drums', array)
        loc.publish_map()
        tracks = loc.published('/perception/tracked_targets').messages[-1].targets
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0].camera, 'down')
        self.assertAlmostEqual(tracks[0].position.x, 9.9, places=3)

    def test_task_perception_publishes_overhead_drum_from_down_image(self):
        tp = MODULES['task_perception_node'].TaskPerception()
        f = 200 / np.tan(1.9199 / 2)
        tp.deliver('/down_camera/camera_info', TYPES['CameraInfo'](width=400, height=300,
                                                                  k=[f, 0, 200, 0, f, 150, 0, 0, 1], d=[]))
        imu = TYPES['Imu']()
        tp.deliver('/imu/data', imu)
        image = np.full((300, 400, 3), (160, 150, 20), np.uint8)
        radius = int(round(f * .3 / .7))                 # rim plane 0.7 m below, on the optical axis
        cv2.circle(image, (200, 150), radius, (10, 12, 170), -1)
        msg = TYPES['Image'](image=image)
        msg.header.stamp = stamp_of(5.)
        tp.deliver('/down_camera/image_raw', msg)
        tp.process('down')
        drums = tp.published('/perception/overhead_drums').messages[-1].targets
        self.assertEqual(len(drums), 1)
        self.assertEqual(drums[0].label, 'red_drum')
        self.assertAlmostEqual(drums[0].range_from_camera, .7, delta=.03)
        # A small red disc implies a rim ~3 m below the camera: deeper than the pool and
        # beyond the measured floor -> implausible scale, not published.
        tp.deliver('/depth_sensor', TYPES['Float64'](data=.6))
        small = np.full((300, 400, 3), (160, 150, 20), np.uint8)
        cv2.circle(small, (200, 150), int(round(f * .3 / 3.0)), (10, 12, 170), -1)
        msg = TYPES['Image'](image=small)
        msg.header.stamp = stamp_of(6.)
        tp.deliver('/down_camera/image_raw', msg)
        tp.process('down')
        self.assertEqual(len(tp.published('/perception/overhead_drums').messages[-1].targets), 0)

    def test_metric_vo_publishes_odometry_with_covariance(self):
        vo = MODULES['vo_node'].VisualEstimator()
        info = TYPES['CameraInfo'](width=800, height=600, k=[477., 0., 400., 0., 477., 300., 0., 0., 1.], d=[],
                                   distortion_model='plumb_bob')
        vo.info(info)
        rng = np.random.default_rng(14)
        gray = cv2.GaussianBlur(rng.integers(0, 255, (600, 800), dtype=np.uint8), (5, 5), 1.)
        for t, shift in [(5., 0), (5.1, -4)]:
            FakeNode.time = t
            for k in range(6):
                imu = TYPES['Imu']()
                imu.header.stamp = stamp_of(t - .04 + k * .02)
                vo.on_imu(imu)
            cloud = TYPES['PointCloud']()
            cloud.header.stamp, cloud.header.frame_id = stamp_of(t), 'down_camera_link_optical'
            cloud.points = [TYPES['Point32'](x=x, y=y, z=1.) for x in [-.3, 0., .3] for y in [-.3, 0., .3]]
            vo.on_plane(cloud)
            vo.on_depth(TYPES['Float64'](data=.6))
            image = TYPES['Image']()
            image.header.stamp = stamp_of(t)
            image.image = cv2.cvtColor(cv2.warpAffine(gray, np.float32([[1, 0, shift], [0, 1, 0]]), (800, 600)),
                                       cv2.COLOR_GRAY2BGR)
            vo.image(image)
        odom = vo.published('/localization/odom').messages[-1]
        self.assertTrue(vo.published('/localization/valid').messages[-1].data, vo.errors)
        self.assertGreater(odom.pose.covariance[0], 0.)


if __name__ == '__main__':
    unittest.main()
