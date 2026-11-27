"""SIMULATION ONLY: measurement generation from simulator truth. Never launch on hardware.

Truth (/ground_truth + the private scenario) is used ONLY here (and in the
evaluator) to synthesize sensor messages with noise:
  /depth_sensor            pressure depth (positive down), sigma 3 mm
  /sensors/bottom_points   9 down-looking ranges in the down-camera optical frame
                           (floor, drum rims, drum interiors), sigma 4 mm
  /sensors/altitude        median bottom range
  /sensors/obstacle_scan   360 deg horizontal sonar (pool walls, gate posts/bars,
                           flares, drums, Surfacing-Square markers), sigma 1 cm
  /acoustics/pcm           two-channel 192 kHz PCM (Octagon hydrophone pair), image-source multipath
Fault injection parameters support the targeted stress tests.
"""
import json
from pathlib import Path

import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from sensor_msgs.msg import PointCloud, Range, LaserScan
from geometry_msgs.msg import Point32

from auv_nav_msgs.msg import HydrophoneFrame
from .scenario import bottom_returns, horizontal_scan, floor_z
from .acoustics import synthesize, HYDROPHONES
from . import pool
from .geometry import quaternion_matrix
from .ros_utils import seconds, quaternion
from .runtime import rig, run


class SimulatedSensors(Node):
    def __init__(self):
        super().__init__('simulated_sensors')
        defaults = {'scenario_file': '', 'acoustic_multipath': True, 'acoustic_reflection': .12,
                    'acoustic_interference_hz': 0., 'acoustic_interference_level': 0., 'acoustic_dropout': .05,
                    'sonar_dropout': 0., 'sonar_noise': .01, 'sensor_rate': 20.,
                    # Sensor-suite options (docs/HARDWARE.md): the low-cost vehicle has no
                    # scanning obstacle sonar and no bottom-looking sonars (floor_plane_prior).
                    'obstacle_sonar': True, 'bottom_ranging': True}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.layout = json.loads(Path(self.get_parameter('scenario_file').value).read_text())
        self.rig = rig(self)
        self.last_ping, self.last_sensor = -1., -1.
        self.rng = np.random.default_rng(int(self.layout['seed']) + 23)
        source = self.layout.get('pinger_position')
        self.source = None if source is None else np.array(source)
        self.source_floor = None if source is None else floor_z(source[0], source[1])
        self.declare_parameter('hydrophone_positions', HYDROPHONES.ravel().tolist())
        self.array = np.array(self.get_parameter('hydrophone_positions').value, float).reshape(-1, 3)
        self.depth_pub = self.create_publisher(Float64, '/depth_sensor', 10)
        self.bottom_pub = self.create_publisher(PointCloud, '/sensors/bottom_points', 10)
        self.alt_pub = self.create_publisher(Range, '/sensors/altitude', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/sensors/obstacle_scan', 10)
        self.pcm_pub = self.create_publisher(HydrophoneFrame, '/acoustics/pcm', 10)
        self.create_subscription(Odometry, '/ground_truth', self.measure, 20)

    def measure(self, msg):
        t = seconds(msg.header.stamp)
        if t < self.last_sensor:
            self.last_sensor = self.last_ping = -1.
        if t - self.last_sensor < 1. / self.get_parameter('sensor_rate').value - 1e-6:
            return
        self.last_sensor = t
        p = msg.pose.pose.position
        position = np.array([p.x, p.y, p.z])
        rotation = quaternion_matrix(quaternion(msg.pose.pose.orientation))
        self.depth_pub.publish(Float64(data=float(max(0., -position[2] + self.rng.normal(0, .003)))))
        optical, mount, frame = self.rig['down']
        points = bottom_returns(position, rotation, optical, mount, self.rng, self.layout)
        if not self.get_parameter('bottom_ranging').value:
            points = np.zeros((0, 3))
        cloud = PointCloud()
        cloud.header.stamp, cloud.header.frame_id = msg.header.stamp, frame
        cloud.points = [Point32(x=float(x), y=float(y), z=float(z)) for x, y, z in points]
        if self.get_parameter('bottom_ranging').value:
            self.bottom_pub.publish(cloud)
        if len(points):
            alt = Range()
            alt.header, alt.radiation_type = cloud.header, Range.ULTRASOUND
            alt.field_of_view, alt.min_range, alt.max_range = .56, .08, 8.
            alt.range = float(np.median(points[:, 2]))
            self.alt_pub.publish(alt)
        if self.get_parameter('obstacle_sonar').value and self.rng.random() >= self.get_parameter('sonar_dropout').value:
            angles = np.linspace(-np.pi, np.pi, 181)
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = msg.header.stamp, 'base_link'
            scan.angle_min, scan.angle_max, scan.angle_increment = -np.pi, np.pi, float(angles[1] - angles[0])
            scan.scan_time, scan.range_min, scan.range_max = .05, .08, 6.
            scan.ranges = horizontal_scan(position, rotation, self.layout, angles, rng=self.rng,
                                          noise=self.get_parameter('sonar_noise').value).astype(float).tolist()
            self.scan_pub.publish(scan)
        if self.source is not None and t - self.last_ping >= 1.:
            self.last_ping = t
            distance = np.linalg.norm(self.source - position)
            f_int = self.get_parameter('acoustic_interference_hz').value
            interference = (f_int, self.get_parameter('acoustic_interference_level').value) if f_int > 0 else None
            samples = synthesize(self.source, position, rotation, frequency=self.layout.get('pinger_frequency_hz', 45000.),
                                 snr_db=max(6., 30. - distance * .8), rng=self.rng,
                                 reflection=self.get_parameter('acoustic_reflection').value,
                                 enabled=bool(self.rng.random() >= self.get_parameter('acoustic_dropout').value),
                                 floor_z=self.source_floor, multipath=self.get_parameter('acoustic_multipath').value,
                                 interference=interference, array=self.array, walls=pool.wall_limits())
            out = HydrophoneFrame()
            out.header.stamp, out.header.frame_id = msg.header.stamp, 'base_link'
            out.sample_rate, out.channels, out.samples_per_channel = 192000., samples.shape[0], samples.shape[1]
            out.samples = samples.ravel().astype(float).tolist()
            self.pcm_pub.publish(out)


def main():
    run(SimulatedSensors)
