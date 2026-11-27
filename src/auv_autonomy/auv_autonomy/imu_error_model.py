"""SIMULATION ONLY: relays /imu/data_sim -> /imu/data with consumer-AHRS errors.

Gazebo's IMU reports the exact world attitude. The error model (heading drift, tilt
bias, rate/acceleration noise) is in ahrs_model.py; its per-run parameters are the
`environment.imu` entry of the private scenario (None = pass-through).
"""
import json
from pathlib import Path

from rclpy.node import Node
from sensor_msgs.msg import Imu

from .ahrs_model import AhrsErrors
from .geometry import quaternion_matrix, matrix_quaternion
from .ros_utils import seconds
from .runtime import imu_qos, run


class ImuErrorModel(Node):
    def __init__(self):
        super().__init__('imu_error_model')
        self.declare_parameter('scenario_file', '')
        layout = json.loads(Path(self.get_parameter('scenario_file').value).read_text())
        params = (layout.get('environment') or {}).get('imu')
        self.errors = None if params is None else AhrsErrors(params, int(layout['seed']))
        self.pub = self.create_publisher(Imu, '/imu/data', imu_qos())
        self.create_subscription(Imu, '/imu/data_sim', self.on_imu, imu_qos())
        self.get_logger().info('IMU model: %s' % ('perfect (pass-through)' if params is None else params['profile']))

    def on_imu(self, msg):
        if self.errors is None or msg.orientation_covariance[0] < 0:
            self.pub.publish(msg)
            return
        o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        rotation, omega, accel = self.errors.apply(seconds(msg.header.stamp), quaternion_matrix([o.x, o.y, o.z, o.w]),
                                                   [w.x, w.y, w.z], [a.x, a.y, a.z])
        q = matrix_quaternion(rotation)
        o.x, o.y, o.z, o.w = map(float, q)
        w.x, w.y, w.z = map(float, omega)
        a.x, a.y, a.z = map(float, accel)
        self.pub.publish(msg)


def main():
    run(ImuErrorModel)
