"""SIMULATION ONLY: the team's top-side green lamp in the starting zone.

After the simulated referee announces Navigation complete (the evaluator saw the vehicle
physically pass the gate), the 'team' switches the lamp to the attempt's flare order after
`team_delay` seconds (time to hear the order and press the button) and repeats the frame
(optical_comms: ON = 1, OFF = 0) until the end of the run. The lamp state is published on
/sim/topside_light; the simulated camera chain (water_effects) renders the lamp into the
vehicle's images. The vehicle decodes it with green_light_receiver - exactly the path of the
real lamp. Modes: auto (order from the private scenario, released only after the referee
event) or manual (order typed by the operator: ros2 run auv_autonomy send_flare_order R-B-Y,
on /comms/topside_tx).
"""
import json
from pathlib import Path

from rclpy.node import Node
from std_msgs.msg import Bool, String

from .comms import normalise_order
from .optical_comms import encode_order, lamp_state, BIT_PERIOD
from .runtime import run


class TopsideLight(Node):
    def __init__(self):
        super().__init__('sim_topside_light')
        defaults = {'scenario_file': '', 'mode': 'auto', 'team_delay': 10.0, 'bit_period': BIT_PERIOD, 'rate': 50.}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.mode = self.get_parameter('mode').value
        scenario = self.get_parameter('scenario_file').value
        self.hidden = json.loads(Path(scenario).read_text()).get('flare_order') if self.mode == 'auto' and scenario else None
        self.bits, self.start, self.state = None, None, False
        self.pub = self.create_publisher(Bool, '/sim/topside_light', 10)
        self.log_pub = self.create_publisher(String, '/sim/comms_log', 10)
        self.create_subscription(String, '/sim/referee/events', self.on_referee, 10)
        self.create_subscription(String, '/comms/topside_tx', self.on_operator, 10)
        self.create_timer(1. / max(5., self.get_parameter('rate').value), self.loop)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, text):
        self.get_logger().info(text)
        self.log_pub.publish(String(data=json.dumps({'t': self.now(), 'event': text})))

    def on_referee(self, msg):
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        if event.get('event') == 'navigation_complete' and self.start is None and self.mode == 'auto' and self.hidden:
            self.bits = encode_order(self.hidden)
            self.start = self.now() + self.get_parameter('team_delay').value
            self.log('referee informed the team after navigation; lamp sends %s from t=%.1f (bits %s)' % (
                self.hidden, self.start, ''.join(map(str, self.bits))))

    def on_operator(self, msg):
        try:
            order = normalise_order(msg.data)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        self.bits, self.start = encode_order(order), self.now()
        self.log('operator set the lamp to %s' % order)

    def loop(self):
        state = False
        if self.bits is not None:
            state = lamp_state(self.bits, self.now(), self.start, self.get_parameter('bit_period').value)
        if state != self.state:
            self.state = state
        self.pub.publish(Bool(data=bool(state)))


def main():
    run(TopsideLight)
