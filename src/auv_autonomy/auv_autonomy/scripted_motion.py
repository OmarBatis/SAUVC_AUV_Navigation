"""Module-test motion source: drives a fixed waypoint pattern WITHOUT the mission planner.

Used by the localization / perception test modes (auv_bringup simulation.launch.py
mode:=localization): the vehicle follows a square or a lawnmower at constant depth
using its OWN odometry, so the evaluator's truth comparison measures the estimator,
not the planner. Publishes /cmd_vel (body frame) and /cmd_depth like the planner;
the controller, e-stop and timeouts are unchanged. Works on the real vehicle too.
"""
import math

import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, String

from .geometry import heading, quaternion_matrix
from .runtime import run

PATTERNS = {
    'square': [(4., 0.), (4., 4.), (0., 4.), (0., 0.)],
    'lawnmower': [(3., -2.), (6., -2.), (6., 2.), (9., 2.), (9., -2.), (12., -2.), (12., 2.), (0., 0.)],
    'line': [(10., 0.), (0., 0.)],
}


class ScriptedMotion(Node):
    def __init__(self):
        super().__init__('scripted_motion')
        for key, value in {'pattern': 'square', 'speed': .25, 'depth': .7, 'loops': 2, 'tolerance': .25,
                           'start_delay': 8.}.items():
            self.declare_parameter(key, value)
        self.points = [np.array(p) for p in PATTERNS[self.get_parameter('pattern').value]]
        self.index, self.loop, self.pose, self.start = 0, 0, None, None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.depth = self.create_publisher(Float64, '/cmd_depth', 10)
        self.status = self.create_publisher(String, '/scripted_motion/status', 10)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 10)
        self.create_timer(.1, self.step)

    def on_odom(self, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (np.array([p.x, p.y]), heading(quaternion_matrix([o.x, o.y, o.z, o.w])))

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.start = self.start or now
        self.depth.publish(Float64(data=float(self.get_parameter('depth').value)))
        if self.pose is None or now - self.start < self.get_parameter('start_delay').value or \
                self.loop >= self.get_parameter('loops').value:
            self.cmd.publish(Twist())
            return
        xy, yaw = self.pose
        goal = self.points[self.index]
        delta = goal - xy
        if np.linalg.norm(delta) < self.get_parameter('tolerance').value:
            self.index = (self.index + 1) % len(self.points)
            self.loop += self.index == 0
            self.status.publish(String(data='waypoint %d loop %d' % (self.index, self.loop)))
            return
        speed = min(self.get_parameter('speed').value, .5 * float(np.linalg.norm(delta)) + .05)
        world = delta / np.linalg.norm(delta) * speed
        c, s = math.cos(yaw), math.sin(yaw)
        msg = Twist()
        msg.linear.x, msg.linear.y = c * world[0] + s * world[1], -s * world[0] + c * world[1]
        msg.angular.z = float(np.clip(-yaw, -.3, .3))          # hold the start heading
        self.cmd.publish(msg)


def main():
    run(ScriptedMotion)
