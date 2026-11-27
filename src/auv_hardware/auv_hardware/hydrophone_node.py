"""Hydrophone capture board driver (vehicle): serial chunks -> /acoustics/pcm.

  pub /acoustics/pcm       auv_nav_msgs/HydrophoneFrame (channel-major float, deskewed)
      /comms/modem_rx      String: text lines of the 38 kHz on/off-keyed link decoded on the
                           board (flare order frames, checked by comms_receiver)
      /acoustics/link      String JSON (captures, text lines, dropped, CRC errors)
The acoustic_estimator (auv_autonomy) does the frequency check (45 kHz +- tolerance),
SNR, onset time differences, bearing and confidence; this node only moves samples.
port:='' disables the node with an error (no simulated pings on the vehicle).
"""
import json

from rclpy.node import Node
from std_msgs.msg import String
from auv_nav_msgs.msg import HydrophoneFrame

from .protocol import Decoder
from .hydrophone_link import CaptureAssembler, TEXT


class HydrophoneDriver(Node):
    def __init__(self):
        super().__init__('hydrophone_driver')
        self.declare_parameter('port', '/dev/ttyACM1')
        self.declare_parameter('baud', 2000000)
        name = self.get_parameter('port').value
        if not name:
            raise RuntimeError('hydrophone_driver needs the capture board serial port')
        import serial
        self.port = serial.Serial(name, int(self.get_parameter('baud').value), timeout=0)
        self.decoder, self.assembler, self.captures, self.lines = Decoder(), CaptureAssembler(), 0, 0
        self.pub = self.create_publisher(HydrophoneFrame, '/acoustics/pcm', 10)
        self.text_pub = self.create_publisher(String, '/comms/modem_rx', 10)
        self.link_pub = self.create_publisher(String, '/acoustics/link', 10)
        self.create_timer(.005, self.poll)
        self.create_timer(1., self.report)

    def poll(self):
        waiting = self.port.in_waiting
        if not waiting:
            return
        for kind, payload in self.decoder.feed(self.port.read(waiting)):
            if kind == TEXT:
                self.text_pub.publish(String(data=payload.decode('ascii', errors='replace')))
                self.lines += 1
                continue
            capture = self.assembler.feed(kind, payload)
            if capture is None:
                continue
            msg = HydrophoneFrame()
            # Stamp = host receive time minus the transfer delay is not known precisely;
            # the bearing uses only time DIFFERENCES between channels of one capture.
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.sample_rate = capture['sample_rate']
            msg.channels, msg.samples_per_channel = capture['pcm'].shape
            msg.samples = capture['pcm'].ravel().astype(float).tolist()
            self.pub.publish(msg)
            self.captures += 1

    def report(self):
        self.link_pub.publish(String(data=json.dumps({'captures': self.captures, 'text_lines': self.lines,
                                                      'dropped': self.assembler.dropped,
                                                      'crc_errors': self.decoder.errors})))


def main():
    import rclpy
    rclpy.init()
    node = HydrophoneDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
