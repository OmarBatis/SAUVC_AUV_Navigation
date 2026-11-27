#!/usr/bin/env python3
"""Integration check of the thruster chain without hardware.

Start the vehicle stack with the hub in loopback first, e.g.
    ros2 launch auv_bringup robot.launch.py mode:=thrusters hub_port:=loopback hydrophones:=false
then run this script. It arms the hub through /hardware/arm, commands surge / sway /
yaw / heave on /cmd_vel_ramped, checks the six pulses and the hub state, then the
e-stop latch and the command timeout. Exit code 0 = all checks passed.
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String, UInt16MultiArray
from std_srvs.srv import SetBool


class Check(Node):
    def __init__(self):
        super().__init__('thruster_chain_check')
        self.pulses, self.hub = None, {}
        self.cmd = self.create_publisher(Twist, '/cmd_vel_ramped', 10)
        self.estop = self.create_publisher(Bool, '/mission/estop', 10)
        self.create_subscription(UInt16MultiArray, '/thrusters/pulses', lambda m: setattr(self, 'pulses', list(m.data)), 10)
        self.create_subscription(String, '/hardware/status', lambda m: setattr(self, 'hub', json.loads(m.data)), 10)
        self.arm = self.create_client(SetBool, '/hardware/arm')

    def spin_for(self, seconds, twist=None):
        end = time.time() + seconds
        while time.time() < end:
            if twist is not None:
                self.cmd.publish(twist)
            rclpy.spin_once(self, timeout_sec=.05)


def main():
    rclpy.init()
    node = Check()
    results = []

    def check(name, ok, detail=''):
        results.append(ok)
        print('%s %s %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)

    node.spin_for(3.)
    check('hub status received', bool(node.hub), node.hub.get('state', ''))
    if not node.arm.wait_for_service(timeout_sec=5.):
        check('arm service available', False)
        return 1
    future = node.arm.call_async(SetBool.Request(data=True))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
    node.spin_for(1.)
    check('hub armed', node.hub.get('state') == 'ARMED', node.hub.get('state', ''))
    cases = {'surge': (.3, 0., 0., 0.), 'sway': (0., .3, 0., 0.), 'yaw': (0., 0., 0., .3), 'heave': (0., 0., .15, 0.)}
    observed = {}
    for name, (x, y, z, r) in cases.items():
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z, t.angular.z = x, y, z, r
        node.spin_for(2.5, t)
        observed[name] = (list(node.pulses or []), list(node.hub.get('pulses', [])))
        horizontal, vertical = observed[name][0][:4], observed[name][0][4:]
        if len(observed[name][0]) != 6:
            check('%s -> six thruster pulses' % name, False, str(observed[name][0]))
            continue
        if name == 'heave':
            ok = all(p > 1525 for p in vertical) and all(1475 <= p <= 1525 for p in horizontal)
        else:
            ok = any(abs(p - 1500) > 25 for p in horizontal) and all(1475 <= p <= 1525 for p in vertical)
        check('%s -> thruster pulses' % name, ok, str(observed[name][0]))
        check('%s -> hub applies them (slew-limited)' % name,
              len(observed[name][1]) == 6 and observed[name][1] != [1500] * 6 and
              all(abs(a - c) <= 60 for a, c in zip(observed[name][1], observed[name][0])), str(observed[name][1]))
    surge, sway = observed['surge'][0][:4], observed['sway'][0][:4]
    check('surge and sway use different thruster patterns', surge != sway)
    node.spin_for(1.)                     # no command: timeout -> neutral
    check('command timeout -> neutral pulses', node.pulses == [1500] * 6, str(node.pulses))
    t = Twist()
    t.linear.x = .3
    node.spin_for(1.5, t)
    node.estop.publish(Bool(data=True))
    node.spin_for(1., t)
    check('e-stop -> hub ESTOP', node.hub.get('state') == 'ESTOP', node.hub.get('state', ''))
    check('e-stop -> neutral outputs', node.hub.get('pulses') == [1500] * 6 and node.pulses == [1500] * 6,
          '%s %s' % (node.hub.get('pulses'), node.pulses))
    node.estop.publish(Bool(data=False))
    node.spin_for(.5)
    print('%d/%d checks passed' % (sum(results), len(results)))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
