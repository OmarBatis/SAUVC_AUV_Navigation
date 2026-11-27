"""SIMULATION ONLY: the team's top-side acoustic modem in the starting zone.

After the simulated referee announces Navigation complete (the evaluator saw
the vehicle physically pass the gate), the 'team' transmits the attempt's flare
order. Each transmission crosses a modelled acoustic link (range-dependent
loss, latency, occasional corruption) and arrives on /comms/modem_rx, exactly
where a real modem driver would publish received frames.

Modes: auto (order from the private scenario, released only after the
referee event) or manual (frames typed by the operator on /comms/topside_tx).
"""
import json
from pathlib import Path

import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .comms import encode_order, normalise_order
from .runtime import run


class TopsideModem(Node):
    def __init__(self):
        super().__init__('sim_topside_modem')
        defaults = {'scenario_file': '', 'mode': 'auto', 'team_delay': 8.0, 'period': 4.0, 'max_transmissions': 30,
                    'p_close': .98, 'loss_per_m': .025, 'corrupt_probability': .05, 'bitrate_bps': 100.,
                    'topside_xy': [-11.875, 0.], 'seed': 0}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.mode = self.get_parameter('mode').value
        self.order = None
        scenario = self.get_parameter('scenario_file').value
        if self.mode == 'auto' and scenario:
            self.hidden = json.loads(Path(scenario).read_text()).get('flare_order')
        else:
            self.hidden = None
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value) + 4242)
        self.robot = None
        self.release_time, self.sent, self.next_send = None, 0, None
        self.in_flight = []
        self.rx_pub = self.create_publisher(String, '/comms/modem_rx', 10)
        self.log_pub = self.create_publisher(String, '/sim/comms_log', 10)
        self.create_subscription(Odometry, '/ground_truth', self.on_truth, 10)
        self.create_subscription(String, '/sim/referee/events', self.on_referee, 10)
        self.create_subscription(String, '/comms/topside_tx', self.on_operator, 10)
        self.create_timer(.05, self.loop)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        p = msg.pose.pose.position
        self.robot = np.array([p.x, p.y, p.z])

    def on_referee(self, msg):
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        if event.get('event') == 'navigation_complete' and self.release_time is None and self.mode == 'auto':
            self.order = self.hidden
            self.release_time = self.now()
            self.next_send = self.release_time + self.get_parameter('team_delay').value
            self.log('referee informed team after navigation; team will transmit %s' % self.order)

    def on_operator(self, msg):
        try:
            self.order = normalise_order(msg.data)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        self.sent, self.next_send = 0, self.now()
        self.log('operator queued order %s' % self.order)

    def log(self, text):
        self.get_logger().info(text)
        self.log_pub.publish(String(data=json.dumps({'t': self.now(), 'event': text})))

    def loop(self):
        now = self.now()
        for item in list(self.in_flight):
            if now >= item[0]:
                self.rx_pub.publish(String(data=item[1]))
                self.in_flight.remove(item)
        if self.order is None or self.next_send is None or now < self.next_send:
            return
        if self.sent >= self.get_parameter('max_transmissions').value:
            return
        self.sent += 1
        self.next_send = now + self.get_parameter('period').value
        frame = encode_order(self.order)
        distance = float(np.linalg.norm(self.robot[:2] - np.array(self.get_parameter('topside_xy').value))) if self.robot is not None else 20.
        p = float(np.clip(self.get_parameter('p_close').value - self.get_parameter('loss_per_m').value * distance, .05, .99))
        if self.rng.random() > p:
            self.log('transmission %d lost (range %.1f m, p=%.2f)' % (self.sent, distance, p))
            return
        if self.rng.random() < self.get_parameter('corrupt_probability').value:
            index = int(self.rng.integers(1, len(frame) - 3))
            frame = frame[:index] + chr((ord(frame[index]) + 1 - 32) % 94 + 32) + frame[index + 1:]
        latency = .3 + 8 * len(frame) / self.get_parameter('bitrate_bps').value + distance / 1500.
        self.in_flight.append((now + latency, frame))
        self.log('transmission %d sent (range %.1f m, latency %.2f s)' % (self.sent, distance, latency))


def main():
    run(TopsideModem)
