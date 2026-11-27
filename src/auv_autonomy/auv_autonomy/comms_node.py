"""Vehicle-side communication receiver (hardware and simulation).

  sub /comms/modem_rx      std_msgs/String  raw frames from the underwater modem driver
  pub /mission/flare_order std_msgs/String  validated order 'R-B-Y' (transient local)
  pub /comms/status        std_msgs/String  JSON counters and last reason

The receiver never invents or preloads an order. The mission FSM uses it only
after Navigation is complete. A later, different order replaces the accepted
one only after two consecutive identical valid frames (team correction).
"""
import json

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

from .comms import decode_frame
from .runtime import run


class CommsReceiver(Node):
    def __init__(self):
        super().__init__('comms_receiver')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.order_pub = self.create_publisher(String, '/mission/flare_order', latched)
        self.status_pub = self.create_publisher(String, '/comms/status', 10)
        self.create_subscription(String, '/comms/modem_rx', self.on_frame, 20)
        self.accepted, self.candidate = None, None
        self.counts = {'frames': 0, 'valid': 0, 'rejected': 0}
        self.reason, self.accepted_at = 'no frame received', None
        self.create_timer(1.0, self.publish_status)

    def on_frame(self, msg):
        self.counts['frames'] += 1
        now = self.get_clock().now().nanoseconds * 1e-9
        try:
            order = decode_frame(msg.data)
        except ValueError as error:
            self.counts['rejected'] += 1
            self.reason = 'rejected: ' + str(error)
            self.get_logger().warning('comms frame rejected (%s): %r' % (error, msg.data))
            return
        self.counts['valid'] += 1
        if self.accepted is None or (order != self.accepted and self.candidate == order):
            self.accepted, self.accepted_at, self.candidate = order, now, None
            self.order_pub.publish(String(data=order))
            self.reason = 'accepted flare order ' + order
            self.get_logger().info(self.reason)
        elif order != self.accepted:
            self.candidate = order
            self.reason = 'different order %s received once; awaiting confirmation' % order
        else:
            self.candidate = None
            self.reason = 'repeat of accepted order'

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps(dict(self.counts, accepted=self.accepted,
                                                             accepted_at=self.accepted_at, reason=self.reason))))


def main():
    run(CommsReceiver)
