"""SIMULATION ONLY: camera fault injection for targeted stress tests.

Relays <camera>_camera/image_raw_src -> <camera>_camera/image_raw with a random
drop probability, an added transport delay and an optional burst outage.
Timestamps are never altered (a delayed frame arrives late with its true stamp,
exactly like a slow camera pipeline).
"""
from collections import deque

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .runtime import run


class SensorFaultInjector(Node):
    def __init__(self):
        super().__init__('sensor_fault_injector')
        defaults = {'camera': 'down', 'drop_probability': 0., 'delay': 0., 'outage_start': -1., 'outage_duration': 0.,
                    'seed': 0}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        camera = self.get_parameter('camera').value
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value) + 99)
        self.queue = deque()
        self.stats = {'received': 0, 'dropped': 0, 'outage': 0}
        self.pub = self.create_publisher(Image, '/%s_camera/image_raw' % camera, qos_profile_sensor_data)
        self.create_subscription(Image, '/%s_camera/image_raw_src' % camera, self.on_image, qos_profile_sensor_data)
        self.create_timer(.005, self.flush)
        self.create_timer(10., lambda: self.get_logger().info('camera faults %s: %s' % (camera, self.stats)))
        self.start = None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        now = self.now()
        if self.start is None:
            self.start = now
        self.stats['received'] += 1
        t0, d = self.get_parameter('outage_start').value, self.get_parameter('outage_duration').value
        if t0 >= 0 and t0 <= now - self.start < t0 + d:
            self.stats['outage'] += 1
            return
        if self.rng.random() < self.get_parameter('drop_probability').value:
            self.stats['dropped'] += 1
            return
        self.queue.append((now + self.get_parameter('delay').value, msg))

    def flush(self):
        now = self.now()
        while self.queue and self.queue[0][0] <= now:
            self.pub.publish(self.queue.popleft()[1])


def main():
    run(SensorFaultInjector)
