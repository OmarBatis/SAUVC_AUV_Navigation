"""Operator tool: queue a flare order on the top-side modem.

  ros2 run auv_autonomy send_flare_order R-B-Y

In simulation (sim_topside_modem mode:=manual) the frame is transmitted over
the modelled acoustic link. On hardware, a top-side modem driver should
subscribe to /comms/topside_tx and transmit the encoded frame.
"""
import sys
import time

import rclpy
from std_msgs.msg import String

from .comms import encode_order, normalise_order


def main():
    if len(sys.argv) < 2:
        print('usage: send_flare_order R-B-Y')
        raise SystemExit(2)
    order = normalise_order(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node('send_flare_order')
    publisher = node.create_publisher(String, '/comms/topside_tx', 10)
    for _ in range(10):
        if publisher.get_subscription_count():
            break
        rclpy.spin_once(node, timeout_sec=.2)
    publisher.publish(String(data=order))
    print('queued %s as frame %s' % (order, encode_order(order)))
    time.sleep(.3)
    node.destroy_node()
    rclpy.shutdown()
