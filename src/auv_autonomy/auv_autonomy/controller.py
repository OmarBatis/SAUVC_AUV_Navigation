"""Single authoritative velocity/depth controller (advanced stack).

  sub /cmd_vel (planner intent, body frame), /cmd_depth (positive down),
      /depth_sensor, /sensors/altitude, /localization/odom, /joint_states,
      /mission/estop (Bool, reliable/volatile QoS; true latches zero output until false)
  pub /cmd_vel_ramped (geometry_msgs/Twist to the Gazebo VelocityControl
      plugin or a vehicle thruster mixer), /control/status

Omnidirectional: surge, sway and heave plus yaw rate. Translation uses a
Euclidean acceleration limit that matches the planner's braking rollouts.

Straight lines while turning (v4.0): the planner's horizontal command is a WORLD direction
expressed in the body frame at the time it was planned (10 Hz). While the vehicle yaws, the
controller rotates both that command and its own ramped velocity by the yaw change measured
since then (odometry; between odometry messages the commanded yaw rate is integrated), so the
velocity keeps its direction in the pool. Without this the ramped body-frame velocity turned
with the hull and the vehicle drove arcs whenever it changed heading while moving (gate-search
heading sweep, alignment turns).
Descent is limited by the LOWEST vehicle point (claw extension, open fingers,
carried ball), not just the hull. The emergency stop latches zero output.
"""
import json

import numpy as np
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String, UInt32
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range, JointState
from nav_msgs.msg import Odometry

from .geometry import quaternion_matrix, heading, wrap_angle
from .ros_utils import quaternion, seconds
from .guidance import ramp_vector
from .runtime import run
from .vehicle import ClawState, lowest_point_base_z, DOWN_CAMERA_MOUNT


class MetricController(Node):
    def __init__(self):
        super().__init__('autonomy_controller')
        defaults = {'braking_acceleration': .25, 'forward_acceleration': .20, 'yaw_acceleration': .5,
                    'max_heave': .15, 'bottom_clearance': .06, 'command_timeout': .4, 'depth_timeout': .4,
                    'obstruction_time': 1.5, 'obstruction_hold': 30., 'obstruction_rise': .08,
                    'yaw_compensation': True}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.command, self.command_time = Twist(), -1.
        self.ramped = np.zeros(4)
        self.depth, self.depth_time, self.depth_rate = None, -1., 0.
        self.target, self.target_time = None, -1.
        self.altitude, self.altitude_time = None, -1.
        self.rotation, self.odom_time = None, -1.
        self.yaw_estimate, self.loop_yaw, self.command_yaw = 0., None, None
        self.claw = ClawState()
        self.declare_parameter('down_mount', list(DOWN_CAMERA_MOUNT))
        self.down_mount_z = float(self.get_parameter('down_mount').value[2])
        self.obstructed_since, self.obstruction = None, None      # (depth, time) of a blocked descent
        self.estop, self.revision, self.last, self.last_status = False, 0, self.now(), -1.
        self.pub = self.create_publisher(Twist, '/cmd_vel_ramped', 10)
        self.status_pub = self.create_publisher(String, '/control/status', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Float64, '/cmd_depth', self.on_target, 10)
        self.create_subscription(Float64, '/depth_sensor', self.on_depth, 10)
        self.create_subscription(Range, '/sensors/altitude', self.on_altitude, 10)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 10)
        self.create_subscription(UInt32, '/localization/revision', self.on_revision, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        # ball held on the magnet (hall sensor): the ball hangs below the magnet face
        self.create_subscription(Bool, '/claw/presence', self.on_presence, 10)
        self.create_subscription(Bool, '/mission/estop', self.on_estop, 10)
        self.create_timer(.02, self.loop)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, msg):
        if np.isfinite([msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z]).all():
            self.command, self.command_time = msg, self.now()
            self.command_yaw = self.yaw_estimate          # heading the planner converted the command with

    def current_yaw(self, now, dt):
        """Measured heading when the odometry is fresh, else integrated commanded yaw rate."""
        if self.rotation is not None and 0 <= now - self.odom_time < .25:
            self.yaw_estimate = heading(self.rotation)
        else:
            self.yaw_estimate = wrap_angle(self.yaw_estimate + float(self.ramped[3]) * dt)
        return self.yaw_estimate

    @staticmethod
    def rotate(vector, angle):
        c, s_ = np.cos(angle), np.sin(angle)
        return np.array([c * vector[0] - s_ * vector[1], s_ * vector[0] + c * vector[1]])

    def on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self.ramped[:] = 0.
            self.publish_stop()
            self.get_logger().error('EMERGENCY STOP latched: thrust commands zeroed')

    def on_revision(self, msg):
        if msg.data != self.revision:
            self.revision, self.rotation, self.command_time = msg.data, None, -1.

    def on_depth(self, msg):
        if np.isfinite(msg.data) and msg.data >= 0:
            now = self.now()
            dt = now - self.depth_time
            if self.depth is not None and .005 < dt < .3:
                alpha = 1 - np.exp(-dt / .18)
                self.depth_rate = (1 - alpha) * self.depth_rate + alpha * float(np.clip((msg.data - self.depth) / dt, -.5, .5))
            self.depth, self.depth_time = msg.data, now

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        try:
            rotation = quaternion_matrix(quaternion(msg.pose.pose.orientation))
        except ValueError:
            return
        # The heading is used by the control loop (yaw compensation of the command and of the
        # ramped velocity at the loop rate; this callback used to rotate the ramped velocity at
        # the odometry rate only, and not the held planner command).
        self.rotation, self.odom_time = rotation, seconds(msg.header.stamp)

    def on_target(self, msg):
        if np.isfinite(msg.data):
            self.target, self.target_time = float(np.clip(msg.data, 0, 1.6)), self.now()

    def on_altitude(self, msg):
        if msg.min_range <= msg.range <= msg.max_range:
            self.altitude, self.altitude_time = float(msg.range), self.now()

    def on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == 'claw_extend':
                self.claw.extension = float(position)
            elif name == 'claw_finger_0':
                self.claw.finger = float(position)

    def on_presence(self, msg):
        self.claw.holding_ball = bool(msg.data)

    def publish_stop(self):
        self.pub.publish(Twist())

    def loop(self):
        now = self.now()
        dt, self.last = now - self.last, now
        if self.estop:
            self.ramped[:] = 0.
            self.publish_stop()
            return
        if not 0 < dt < .25:
            self.ramped[:] = 0.
            self.publish_stop()
            return
        desired = np.zeros(4)
        hold = ''
        yaw = self.current_yaw(now, dt)
        if self.loop_yaw is not None and self.get_parameter('yaw_compensation').value:
            # keep the ramped horizontal velocity fixed in the pool frame while the hull turns
            self.ramped[:2] = self.rotate(self.ramped[:2], -wrap_angle(yaw - self.loop_yaw))
        self.loop_yaw = yaw
        if 0 <= now - self.command_time < self.get_parameter('command_timeout').value:
            desired[:] = [self.command.linear.x, self.command.linear.y, self.command.linear.z, self.command.angular.z]
            if self.command_yaw is not None and self.get_parameter('yaw_compensation').value:
                desired[:2] = self.rotate(desired[:2], -wrap_angle(yaw - self.command_yaw))
        else:
            hold = 'command stale'
        if self.depth is None or not 0 <= now - self.depth_time < self.get_parameter('depth_timeout').value:
            desired[:] = 0.
            hold = 'depth stale'
        else:
            target = self.target
            if self.obstruction is not None:
                depth_limit, since = self.obstruction
                if now - since > self.get_parameter('obstruction_hold').value or \
                        (target is not None and target < depth_limit - .15):
                    self.obstruction = None                     # planner asked for a clearly shallower depth
                elif target is not None:
                    target = min(target, depth_limit)
                    hold = 'descent obstructed at %.2f m: holding above' % (depth_limit + self.get_parameter('obstruction_rise').value)
            if target is not None and 0 <= now - self.target_time < .5:
                error = self.depth - target
                desired[2] = float(np.clip(.9 * error + .30 * self.depth_rate, -self.get_parameter('max_heave').value,
                                           self.get_parameter('max_heave').value))
                if abs(error) < .012 and abs(self.depth_rate) < .025:
                    desired[2] = 0.
            if self.depth < .005 and desired[2] > 0:
                desired[2] = 0.
            # Blocked descent: commanded down but the depth does not increase -> something
            # under the vehicle (a drum rim, a prop) is carrying it. Rise and do not descend
            # below that depth again for obstruction_hold seconds (rule 9.7: contact time and
            # repeated touches abort the attempt).
            if self.ramped[2] < -.03 and self.depth_rate < .01:
                self.obstructed_since = now if self.obstructed_since is None else self.obstructed_since
                if now - self.obstructed_since > self.get_parameter('obstruction_time').value:
                    self.obstruction = (max(0., self.depth - self.get_parameter('obstruction_rise').value), now)
                    self.obstructed_since = None
                    self.get_logger().warning('descent obstructed at %.2f m: rising' % self.depth)
            else:
                self.obstructed_since = None
            lowest_below_camera = self.down_mount_z - lowest_point_base_z(self.claw)   # altitude is from the down camera
            if self.altitude is not None and 0 <= now - self.altitude_time < .35:
                if self.altitude - lowest_below_camera < self.get_parameter('bottom_clearance').value and desired[2] < 0:
                    desired[2], hold = 0., 'bottom clearance (lowest point incl. claw)'
            elif desired[2] < 0:
                desired[2], hold = 0., 'no altitude: descent blocked'
        braking = self.get_parameter('braking_acceleration').value
        increasing = np.linalg.norm(desired[:2]) > np.linalg.norm(self.ramped[:2]) + 1e-5 and desired[:2] @ self.ramped[:2] >= 0
        acceleration = min(braking, self.get_parameter('forward_acceleration').value) if increasing else braking
        self.ramped[:2] = ramp_vector(self.ramped[:2], desired[:2], acceleration, dt)
        limits = np.array([braking, self.get_parameter('yaw_acceleration').value])
        self.ramped[2:] += np.clip(desired[2:] - self.ramped[2:], -limits * dt, limits * dt)
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = map(float, self.ramped)
        self.pub.publish(msg)
        if now - self.last_status > .2:
            self.status_pub.publish(String(data=json.dumps({
                'desired': [float(v) for v in desired], 'ramped': self.ramped.tolist(), 'command_age_s': now - self.command_time,
                'depth_rate_m_s': self.depth_rate, 'depth_error_m': None if self.target is None or self.depth is None
                else self.depth - self.target, 'hold': hold, 'claw_extension_m': self.claw.extension, 'estop': self.estop,
                'obstruction_depth_m': None if self.obstruction is None else self.obstruction[0]})))
            self.last_status = now


def main():
    run(MetricController)
