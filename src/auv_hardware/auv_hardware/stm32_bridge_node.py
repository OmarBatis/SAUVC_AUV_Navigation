"""Serial bridge to the STM32 thruster/sensor hub (vehicle).

  sub /thrusters/pulses   UInt16MultiArray (us) from thruster_manager
      /mission/estop      Bool: true -> ESTOP frame (hub latches neutral until DISARM)
      /claw/servo_us      UInt16MultiArray [channel, us] optional servo outputs (camera tilt)
      /claw/extend_cmd    Float64 rope payout [m] of the XYZ Octagon ball winch (WINCH frame)
      /claw/magnet_cmd    Bool electromagnet power (WINCH frame)
  srv /hardware/arm       std_srvs/SetBool (true = ARM, false = DISARM)
  pub /hardware/status    String JSON {state, battery_v, kill_switch_open, leak, low_battery, rx_errors,
                          link_age_s, pulses}
      /hardware/battery   sensor_msgs/BatteryState
      /mission/estop      Bool true when the hub reports the kill switch open or a leak (the
                          autonomy stops and holds its claw; the kill switch also cuts power)
      /claw/presence      Bool ball held: hall sensor at the magnet face (status flag bit 4)
      /joint_states       sensor_msgs/JointState `claw_extend` = winch rope payout from the hub's
                          step count (winch:=true)
      /depth_sensor       Float64 depth [m, positive down] from the hub's pressure sensor
                          (MS5837/Bar30 on the STM32 I2C): (p - p_surface) / (rho g); p_surface
                          is averaged over the first 2 s (vehicle at the surface) unless set

Link supervision: frames at `rate` (THRUST when pulses are fresh, PING otherwise);
pulses older than `pulse_timeout` are replaced by neutral. The hub falls back to
neutral by itself after 250 ms without a valid frame (firmware), so a crashed or
unplugged computer stops the thrusters.

port:=loopback (or '') runs against the in-process firmware model (hub_model.HubModel):
bench/CI loopback with the same frames. A configured device that cannot be opened is
an error (the node never pretends to drive hardware).
"""
import json
import struct
import time

from rclpy.node import Node
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, Float64, String, UInt16MultiArray
from std_srvs.srv import SetBool

from .protocol import (DISARM, ESTOP, SERVO, STATUS, SENSORS, Decoder, frame, thrust_frame, arm_frame,
                       parse_status, winch_frame)
from .hub_model import HubModel


class LoopbackPort:
    """Serial-port stand-in backed by the firmware model (1 ms ticks per write/read). The model
    runs on `clock` - the node's ROS clock - so that with simulated time (Gazebo at 0.25x real
    time) its 250 ms link timeout is measured in the same time base as the bridge's 50 Hz timer;
    on wall time it would see 150 ms gaps between frames and latch FAILSAFE."""
    def __init__(self, channels, clock=None):
        self.clock = clock or time.monotonic
        self.hub, self.pending, self.last = HubModel(channels), bytearray(), self.clock()

    def write(self, data):
        self._advance()
        self.hub.receive(bytes(data))

    def read(self, size=1):
        self._advance()
        self.pending += self.hub.status()
        out, self.pending = bytes(self.pending[:size]), self.pending[size:]
        return out

    @property
    def in_waiting(self):
        return 64

    def _advance(self):
        now = self.clock()
        steps = int((now - self.last) * 1000)
        if steps > 0:
            for _ in range(min(steps, 1000)):
                self.hub.tick(1)
            self.last = now


class Stm32Bridge(Node):
    def __init__(self):
        super().__init__('stm32_bridge')
        for key, value in {'port': '/dev/ttyACM0', 'baud': 115200, 'rate': 50., 'channels': 8,
                           'pulse_timeout': .25, 'battery_cells': 4, 'publish_depth': True,
                           'water_density': 997., 'surface_pressure_pa': 0., 'auto_arm': False,
                           'winch': True, 'winch_max_m': .80}.items():
            self.declare_parameter(key, value)
        self.channels = int(self.get_parameter('channels').value)
        self.port = self.open_port(self.get_parameter('port').value)
        self.decoder = Decoder()
        self.pulses, self.pulses_time, self.seq = [1500] * self.channels, -1., 0
        self.status, self.status_time, self.estop_sent = {}, -1., False
        self.status_pub = self.create_publisher(String, '/hardware/status', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/hardware/battery', 10)
        self.estop_pub = self.create_publisher(Bool, '/mission/estop', 10)
        self.depth_pub = self.create_publisher(Float64, '/depth_sensor', 10)
        self.presence_pub = self.create_publisher(Bool, '/claw/presence', 10)
        self.surface_samples, self.surface = [], float(self.get_parameter('surface_pressure_pa').value) or None
        self.create_subscription(UInt16MultiArray, '/thrusters/pulses', self.on_pulses, 10)
        self.create_subscription(Bool, '/mission/estop', self.on_estop, 10)
        self.create_subscription(UInt16MultiArray, '/claw/servo_us', self.on_servo, 10)
        self.winch = bool(self.get_parameter('winch').value)
        self.winch_target, self.magnet = 0., True
        if self.winch:
            self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
            self.create_subscription(Float64, '/claw/extend_cmd', self.on_extend, 10)
            self.create_subscription(Bool, '/claw/magnet_cmd', self.on_magnet, 10)
        self.create_service(SetBool, '/hardware/arm', self.on_arm)
        self.create_timer(1. / self.get_parameter('rate').value, self.loop)

    def open_port(self, name):
        if name and name != 'loopback':
            try:
                import serial
                return serial.Serial(name, int(self.get_parameter('baud').value), timeout=0)
            except Exception as error:      # missing pyserial or device: refuse to pretend
                raise RuntimeError('cannot open %s: %s (use port:="" for the loopback model)' % (name, error))
        self.get_logger().warning('port "%s": LOOPBACK with the firmware model (no hardware)' % name)
        return LoopbackPort(self.channels, clock=self.now)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pulses(self, msg):
        if len(msg.data) != self.channels:
            self.get_logger().error('expected %d pulses, got %d' % (self.channels, len(msg.data)),
                                    throttle_duration_sec=2.)
            return
        self.pulses, self.pulses_time = [int(v) for v in msg.data], self.now()

    def on_estop(self, msg):
        if msg.data and not self.estop_sent:
            self.port.write(frame(ESTOP))
            self.estop_sent = True
        elif not msg.data:
            self.estop_sent = False

    def on_servo(self, msg):
        if len(msg.data) == 2:
            self.port.write(frame(SERVO, struct.pack('<BH', int(msg.data[0]), int(msg.data[1]))))

    def on_extend(self, msg):
        self.winch_target = min(max(0., float(msg.data)), float(self.get_parameter('winch_max_m').value))

    def on_magnet(self, msg):
        self.magnet = bool(msg.data)

    def on_arm(self, request, response):
        if request.data:
            self.pulses = [1500] * self.channels       # arming requires neutral commands
            self.port.write(thrust_frame(self.seq, self.pulses))
            self.port.write(arm_frame())
            response.message = 'ARM requested (hub accepts only with kill switch closed, no leak, neutral pulses)'
        else:
            self.port.write(frame(DISARM))
            response.message = 'DISARM sent'
        response.success = True
        return response

    def on_sensors(self, pressure_pa, temperature_cdeg, leak_raw):
        if self.surface is None:
            self.surface_samples.append(pressure_pa)
            if len(self.surface_samples) >= 40:              # ~2 s at 20 Hz, vehicle at the surface
                self.surface = sum(self.surface_samples) / len(self.surface_samples)
            return
        if self.get_parameter('publish_depth').value:
            depth = (pressure_pa - self.surface) / (self.get_parameter('water_density').value * 9.80665)
            self.depth_pub.publish(Float64(data=max(0., float(depth))))

    def loop(self):
        now = self.now()
        self.seq = (self.seq + 1) & 0xFFFF
        fresh = now - self.pulses_time <= self.get_parameter('pulse_timeout').value
        if fresh:
            self.port.write(thrust_frame(self.seq, self.pulses))
        else:
            self.port.write(thrust_frame(self.seq, [1500] * self.channels))
        if self.winch:
            self.port.write(winch_frame(self.winch_target, self.magnet))
        waiting = getattr(self.port, 'in_waiting', 0)
        if waiting:
            for kind, payload in self.decoder.feed(self.port.read(waiting)):
                if kind == STATUS:
                    self.status, self.status_time = parse_status(payload), now
                elif kind == SENSORS and len(payload) >= 8:
                    self.on_sensors(*struct.unpack_from('<IhH', payload))
        if not self.status:
            return
        if self.get_parameter('auto_arm').value and isinstance(self.port, LoopbackPort) and \
                self.status.get('state') == 'DISARMED' and not self.estop_sent:
            self.port.write(arm_frame())           # loopback bench only: arm the firmware model
        status = dict(self.status, link_age_s=round(now - self.status_time, 3), commanded_fresh=fresh,
                      host_rx_errors=self.decoder.errors)
        self.status_pub.publish(String(data=json.dumps(status)))
        battery = BatteryState()
        battery.header.stamp = self.get_clock().now().to_msg()
        battery.voltage = float(status['battery_v'])
        battery.current = float(status['current_a'])
        battery.present = True
        self.battery_pub.publish(battery)
        self.presence_pub.publish(Bool(data=bool(status.get('claw_presence'))))
        if self.winch and 'winch_m' in status:
            joints = JointState()
            joints.header.stamp = self.get_clock().now().to_msg()
            joints.name, joints.position, joints.velocity = ['claw_extend'], [float(status['winch_m'])], [0.]
            self.joint_pub.publish(joints)
        if status['kill_switch_open'] or status['leak']:
            self.estop_pub.publish(Bool(data=True))


def main():
    import rclpy
    rclpy.init()
    node = Stm32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.port.write(frame(DISARM))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
