"""Claw servo driver (vehicle, v3 servo claw ONLY): autonomy claw commands -> hub servo pulses.

The XYZ Octagon does not use it: its ball winch (stepper rope + electromagnet) runs on the
STM32 hub itself and stm32_bridge publishes the rope payout (winch:=true). Do not start both
(they would both publish `claw_extend` on /joint_states).

  sub /claw/extend_cmd   Float64 stage extension [m] (0 = stowed, 0.40 max)
      /claw/finger_cmd   Float64 finger angle [rad] (0 = closed cage)
  pub /claw/servo_us     UInt16MultiArray [channel, pulse_us] -> stm32_bridge -> SERVO frame
      /joint_states      claw_extend, claw_finger_0..3: modelled servo positions (a hobby
                         servo has no position output; the model moves at the calibrated
                         servo speed so the manipulator supervisor sees motion/stall timing
                         like in simulation). Replace with measured positions if the servos
                         have feedback (e.g. Dynamixel / analog feedback servos).
The palm presence switch comes from the hub (/claw/presence, stm32_bridge).
Calibration (docs/MANIPULATION.md): pulses at both ends of each axis and the speed.
"""
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, UInt16MultiArray


class ClawServos(Node):
    def __init__(self):
        super().__init__('claw_servo_driver')
        defaults = {'extend_channel': 0, 'finger_channel': 1, 'extend_us': [1000, 2000], 'extend_range_m': [0., .40],
                    'finger_us': [1100, 1900], 'finger_range_rad': [0., 1.2], 'extend_speed_m_s': .12,
                    'finger_speed_rad_s': 2.5, 'rate': 50.}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.goal = {'extend': 0., 'finger': 0.}
        self.position = dict(self.goal)
        self.servo_pub = self.create_publisher(UInt16MultiArray, '/claw/servo_us', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(Float64, '/claw/extend_cmd', lambda m: self.goal.update(extend=float(m.data)), 10)
        self.create_subscription(Float64, '/claw/finger_cmd', lambda m: self.goal.update(finger=float(m.data)), 10)
        self.create_timer(1. / self.get_parameter('rate').value, self.loop)

    def pulse(self, axis, value):
        lo, hi = self.get_parameter('%s_range_%s' % (axis, 'm' if axis == 'extend' else 'rad')).value
        us0, us1 = self.get_parameter('%s_us' % axis).value
        fraction = float(np.clip((value - lo) / (hi - lo), 0., 1.))
        return int(round(us0 + fraction * (us1 - us0)))

    def loop(self):
        dt = 1. / self.get_parameter('rate').value
        for axis, speed in (('extend', 'extend_speed_m_s'), ('finger', 'finger_speed_rad_s')):
            step = self.get_parameter(speed).value * dt
            self.position[axis] += float(np.clip(self.goal[axis] - self.position[axis], -step, step))
            channel = self.get_parameter('%s_channel' % axis).value
            self.servo_pub.publish(UInt16MultiArray(data=[int(channel), self.pulse(axis, self.goal[axis])]))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['claw_extend'] + ['claw_finger_%d' % i for i in range(4)]
        msg.position = [self.position['extend']] + [self.position['finger']] * 4
        self.joint_pub.publish(msg)


def main():
    import rclpy
    rclpy.init()
    node = ClawServos()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
