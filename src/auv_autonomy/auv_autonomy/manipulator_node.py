"""Manipulator supervisor (XYZ Octagon magnetic winch; v3 caging claw): goals in, actuator
commands out, measured state back.

XYZ Octagon (`gripper_fingers: false`): /claw/extend_cmd = rope payout of the stepper winch
[m], /claw/magnet_cmd = electromagnet power, /claw/presence = hall sensor at the magnet face
(ball held). There are no finger joints: finger_positions is empty, fingers_closed is true
and fingers_open reports the released magnet (the mission treats finger conditions as met).

Interface (identical in simulation and on hardware):
  sub /manipulator/goal       std_msgs/String JSON {"extension": m, "finger": rad, "id": int}
  sub /joint_states           sensor_msgs/JointState (claw_extend, claw_finger_0..3)
  sub /claw/presence          std_msgs/Bool   palm presence switch
  sub /perception/balls       auv_nav_msgs/BallObservationArray (in_claw visual check)
  sub /mission/estop          std_msgs/Bool   (true = hold all actuators until false)
  pub /claw/extend_cmd        std_msgs/Float64 stage position command [m]
  pub /claw/finger_cmd        std_msgs/Float64 finger position command [rad]
  pub /claw/magnet_cmd        std_msgs/Bool magnetic tool enable when fitted
  pub /manipulator/state      auv_nav_msgs/ManipulatorState

In simulation /claw/* are bridged to Gazebo joint position controllers. On
hardware a driver must implement them (see docs/HARDWARE_INTERFACE.md); no
servo/serial protocol is assumed here.
"""
import json

import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

from auv_nav_msgs.msg import ManipulatorState, BallObservationArray
from .ros_utils import seconds
from .runtime import run
from .vehicle import CLAW_TRAVEL, FINGER_OPEN, FINGER_CLOSED, MAGNETIC_GRIPPER, HAS_FINGERS


class ManipulatorSupervisor(Node):
    def __init__(self):
        super().__init__('manipulator_supervisor')
        defaults = {'finger_closed_tolerance': .08, 'finger_open_threshold': .55, 'extension_tolerance': .012,
                    'stall_time': 1.2, 'joint_timeout': .5, 'presence_timeout': .5, 'visual_timeout': 1.0,
                    'magnetic_gripper': MAGNETIC_GRIPPER, 'gripper_fingers': HAS_FINGERS}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.goal = {'extension': 0., 'finger': FINGER_CLOSED, 'id': 0}
        self.magnetic = self.get_parameter('magnetic_gripper').value
        self.has_fingers = bool(self.get_parameter('gripper_fingers').value)
        self.magnet_command = True
        self.extension, self.extension_vel, self.fingers = None, 0., []
        self.joint_time, self.presence, self.presence_time = -1., False, -1.
        self.visual_time, self.visual_seen_time = -1., -1.
        self.estop = False
        self.progress_time, self.progress_value = None, None
        self.last_event = ''
        self.extend_pub = self.create_publisher(Float64, '/claw/extend_cmd', 10)
        self.finger_pub = self.create_publisher(Float64, '/claw/finger_cmd', 10)
        self.magnet_pub = self.create_publisher(Bool, '/claw/magnet_cmd', 10) if self.magnetic else None
        self.state_pub = self.create_publisher(ManipulatorState, '/manipulator/state', 10)
        self.create_subscription(String, '/manipulator/goal', self.on_goal, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20)
        self.create_subscription(Bool, '/claw/presence', self.on_presence, 10)
        self.create_subscription(BallObservationArray, '/perception/balls', self.on_balls, 10)
        self.create_subscription(Bool, '/mission/estop', lambda m: setattr(self, 'estop', bool(m.data)), 10)
        self.create_timer(.05, self.loop)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_goal(self, msg):
        try:
            goal = json.loads(msg.data)
            extension = float(np.clip(goal.get('extension', self.goal['extension']), 0., CLAW_TRAVEL))
            finger = float(np.clip(goal.get('finger', self.goal['finger']), -.02, .85))
            magnet = goal.get('magnet', self.magnet_command)
            if self.magnetic and not isinstance(magnet, bool):
                raise ValueError('magnet must be true or false')
        except (ValueError, TypeError, AttributeError):
            self.get_logger().error('invalid manipulator goal: ' + msg.data)
            return
        if extension != self.goal['extension'] or finger != self.goal['finger']:
            self.progress_time, self.progress_value = None, None
        self.goal = {'extension': extension, 'finger': finger, 'id': int(goal.get('id', 0))}
        if self.magnetic:
            self.magnet_command = magnet

    def on_joints(self, msg):
        fingers = {}
        for name, position, velocity in zip(msg.name, msg.position, list(msg.velocity) + [0.] * len(msg.name)):
            if name == 'claw_extend':
                self.extension, self.extension_vel = float(position), float(velocity)
            elif name.startswith('claw_finger_'):
                fingers[name] = float(position)
        if fingers:
            self.fingers = [fingers[k] for k in sorted(fingers)]
        self.joint_time = self.now()

    def on_presence(self, msg):
        self.presence, self.presence_time = bool(msg.data), self.now()

    def on_balls(self, msg):
        if msg.header.frame_id != 'base_link':
            return
        t = seconds(msg.header.stamp)
        # The visual check is available only when the tool point is inside the down image;
        # task_perception labels a ball at that point as context 'in_claw'.
        self.visual_time = t
        if any(b.label == 'payload_ball' and b.context == 'in_claw' and b.camera == 'down' for b in msg.balls):
            self.visual_seen_time = t

    def loop(self):
        now = self.now()
        if not self.estop:
            self.extend_pub.publish(Float64(data=float(self.goal['extension'])))
            self.finger_pub.publish(Float64(data=float(self.goal['finger'])))
            if self.magnet_pub is not None:
                self.magnet_pub.publish(Bool(data=self.magnet_command))
        state = ManipulatorState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.header.frame_id = 'base_link'
        state.extension_command, state.finger_command = float(self.goal['extension']), float(self.goal['finger'])
        joints_fresh = 0 <= now - self.joint_time < self.get_parameter('joint_timeout').value
        presence_fresh = 0 <= now - self.presence_time < self.get_parameter('presence_timeout').value
        if not joints_fresh or self.extension is None or (self.has_fingers and not self.fingers):
            state.state, state.last_event = 'FAULT', 'joint feedback stale'
            self.state_pub.publish(state)
            return
        state.extension = float(self.extension)
        fingers = self.fingers if self.has_fingers else []
        state.finger_positions = [float(f) for f in fingers]
        tol = self.get_parameter('finger_closed_tolerance').value
        if self.has_fingers:
            state.fingers_closed = bool(all(abs(f - FINGER_CLOSED) <= tol for f in fingers))
            state.fingers_open = bool(all(f >= self.get_parameter('finger_open_threshold').value for f in fingers))
        else:
            state.fingers_closed = True                         # nothing that can open or jam
            state.fingers_open = not bool(self.magnet_command)  # 'released' = magnet off
        state.ball_present = bool(self.presence and presence_fresh)
        visual_window = self.get_parameter('visual_timeout').value
        state.visual_check_available = bool(.06 <= self.extension and 0 <= now - self.visual_time < visual_window)
        state.visual_possession = bool(0 <= now - self.visual_seen_time < visual_window)
        # Stall: commanded motion that is not progressing.
        error = max([abs(self.goal['extension'] - self.extension)] +
                    [abs(self.goal['finger'] - f) / 10. for f in fingers])
        moving = error > self.get_parameter('extension_tolerance').value
        if moving:
            value = self.extension + sum(fingers) / 10.
            if self.progress_value is None or abs(value - self.progress_value) > .004:
                self.progress_time, self.progress_value = now, value
            state.stalled = bool(now - self.progress_time > self.get_parameter('stall_time').value)
        else:
            self.progress_time, self.progress_value = None, None
        if state.stalled:
            state.state = 'FAULT'
            event = 'stalled: extension %.3f/%.3f fingers %s' % (self.extension, self.goal['extension'],
                                                                   np.round(fingers, 2).tolist())
        elif moving:
            state.state, event = 'MOVING', ''
        elif state.ball_present and (state.fingers_closed or self.magnetic):
            state.state, event = 'HOLDING_BALL', 'holding ball'
        elif state.fingers_closed:
            state.state, event = 'EMPTY', 'closed without ball'
        else:
            state.state, event = 'IDLE', 'open' if state.fingers_open else ''
        if event and event != self.last_event:
            self.get_logger().info('manipulator: ' + event)
        self.last_event = event or self.last_event
        state.last_event = self.last_event
        self.state_pub.publish(state)


def main():
    run(ManipulatorSupervisor)
