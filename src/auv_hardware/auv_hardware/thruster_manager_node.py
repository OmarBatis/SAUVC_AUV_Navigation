"""Thruster manager (vehicle): body-velocity command -> thruster pulses (XYZ Octagon: eight).

  sub /cmd_vel_ramped     geometry_msgs/Twist (body: surge x, sway y, heave z [m/s], yaw rate z [rad/s])
      /localization/odom  measured body velocity (twist) for feedback
      /imu/data           attitude (pitch hold) and yaw rate
      /mission/estop      Bool: true -> zero thrust immediately (latched until false)
      /hardware/status    String JSON from stm32_bridge (zero thrust unless the hub is ARMED)
  pub /thrusters/pulses   std_msgs/UInt16MultiArray (us, one per thruster, config order)
      /thrusters/thrust   std_msgs/Float32MultiArray (N, after saturation and slew limiting)
      /thrusters/status   String JSON (wrench request, saturation, timeouts)

Failsafes: command older than `command_timeout` -> neutral; e-stop -> neutral and
controller reset; slew limit on every thrust (smooth acceleration).
"""
import json
import math

import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32MultiArray, String, UInt16MultiArray

from .thruster_allocation import Allocator, ThrustCurve, SlewLimiter, default_layout, layout_from_config, pulses
from .velocity_control import VelocityController, AxisGains, AXES, DEFAULT_GAINS


def _quat_to_pitch(q):
    x, y, z, w = q
    s = 2. * (w * y - z * x)
    return math.asin(max(-1., min(1., s)))


def _quat_to_roll(q):
    x, y, z, w = q
    return math.atan2(2. * (w * x + y * z), 1. - 2. * (x * x + y * y))


class ThrusterManager(Node):
    def __init__(self):
        super().__init__('thruster_manager')
        defaults = {'thrusters': '', 'controlled_dof': ['surge', 'sway', 'heave', 'roll', 'pitch', 'yaw'],
                    'command_timeout': .3, 'rate': 50., 'slew_rate_n_per_s': 80., 'velocity_feedback': True,
                    'thrust_curve_us': [1100, 1200, 1300, 1400, 1475, 1525, 1600, 1700, 1800, 1900],
                    'thrust_curve_n': [-40., -28., -15.5, -5., 0., 0., 6.5, 19., 35., 51.5]}
        for axis in AXES:
            g = DEFAULT_GAINS[axis]
            defaults['gains_' + axis] = [g.linear_drag, g.quadratic_drag, g.kp, g.ki, g.integral_limit]
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        raw = self.get_parameter('thrusters').value
        self.thrusters = layout_from_config(json.loads(raw)) if raw else default_layout()
        self.allocator = Allocator(self.thrusters, tuple(self.get_parameter('controlled_dof').value))
        self.curve = ThrustCurve(list(zip(self.get_parameter('thrust_curve_us').value,
                                          self.get_parameter('thrust_curve_n').value)))
        gains = {}
        for axis in AXES:
            values = [float(v) for v in self.get_parameter('gains_' + axis).value]
            if len(values) != 5:
                raise ValueError('gains_%s: [linear_drag, quadratic_drag, kp, ki, integral_limit]' % axis)
            gains[axis] = AxisGains(*values)
        self.controller = VelocityController(feedback=bool(self.get_parameter('velocity_feedback').value))
        self.controller.gains.update(gains)
        self.slew = SlewLimiter(len(self.thrusters), self.get_parameter('slew_rate_n_per_s').value)
        self.command, self.command_time = None, -1.
        self.measured, self.measured_time = {}, -1.
        self.pitch, self.pitch_rate, self.yaw_rate = 0., 0., None
        self.roll, self.roll_rate = 0., 0.
        self.estop, self.hub_armed = False, False
        self.pulse_pub = self.create_publisher(UInt16MultiArray, '/thrusters/pulses', 10)
        self.thrust_pub = self.create_publisher(Float32MultiArray, '/thrusters/thrust', 10)
        self.status_pub = self.create_publisher(String, '/thrusters/status', 10)
        self.create_subscription(Twist, '/cmd_vel_ramped', self.on_command, 10)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(Bool, '/mission/estop', self.on_estop, 10)
        self.create_subscription(String, '/hardware/status', self.on_hub, 10)
        self.create_timer(1. / self.get_parameter('rate').value, self.loop)
        self.get_logger().info('thruster allocation: %d thrusters, controlled %s, groups %s' % (
            len(self.thrusters), self.allocator.controlled, self.allocator.groups))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, msg):
        self.command = {'surge': msg.linear.x, 'sway': msg.linear.y, 'heave': msg.linear.z, 'yaw': msg.angular.z}
        self.command_time = self.now()

    def on_odom(self, msg):
        t = msg.twist.twist.linear
        self.measured = {'surge': t.x, 'sway': t.y, 'heave': t.z}
        self.measured_time = self.now()

    def on_imu(self, msg):
        o = msg.orientation
        if msg.orientation_covariance[0] >= 0:
            self.pitch = _quat_to_pitch([o.x, o.y, o.z, o.w])
            self.roll = _quat_to_roll([o.x, o.y, o.z, o.w])
        self.pitch_rate, self.yaw_rate = msg.angular_velocity.y, msg.angular_velocity.z
        self.roll_rate = msg.angular_velocity.x

    def on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self.stop('e-stop')

    def on_hub(self, msg):
        try:
            self.hub_armed = json.loads(msg.data).get('state') == 'ARMED'
        except (ValueError, AttributeError):
            self.hub_armed = False

    def stop(self, reason):
        self.controller.reset()
        self.slew.reset()
        self.publish(np.zeros(len(self.thrusters)), {'reason': reason})

    def publish(self, thrusts, info):
        self.thrust_pub.publish(Float32MultiArray(data=[float(t) for t in thrusts]))
        self.pulse_pub.publish(UInt16MultiArray(data=pulses(self.thrusters, thrusts, self.curve)))
        self.status_pub.publish(String(data=json.dumps(info)))

    def loop(self):
        now = self.now()
        if self.estop:
            return self.stop('e-stop latched')
        if self.command is None or now - self.command_time > self.get_parameter('command_timeout').value:
            return self.stop('no fresh /cmd_vel_ramped')
        if not self.hub_armed:
            # Never wind up integrators against a disarmed hub.
            return self.stop('hub not armed')
        measured = dict(self.measured) if now - self.measured_time < .3 else {}
        if self.yaw_rate is not None:
            measured['yaw'] = self.yaw_rate
        wrench = self.controller.wrench(now, self.command, measured, self.pitch, self.pitch_rate, self.roll, self.roll_rate)
        thrusts, scale = self.allocator.thrusts(wrench)
        smooth = self.slew(thrusts, now)
        self.publish(smooth, {'reason': 'running', 'wrench': {k: round(v, 2) for k, v in wrench.items()},
                              'saturation_scale': [round(float(s), 3) for s in scale],
                              'feedback_axes': sorted(measured)})


def main():
    import rclpy
    rclpy.init()
    node = ThrusterManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop('shutdown')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
