"""Floor plane from the pressure depth and a surveyed pool-depth profile (vehicle software).

Low-cost alternative to bottom-looking range sensors: the visual odometry, the
floor-contact ranging of props and task perception need the floor plane under the
down camera. A competition pool floor is flat or a known slope (rulebook arena
diagram: 1.28 m at the qualification gates sloping to 2 m in the main arena), so

    altitude = floor_depth(x, y) - vehicle_depth

with floor_depth a piecewise-linear profile along one odometry axis (`floor_profile_axis`
x or y; SAUVC 2027: y, the pool's length), knots `floor_profile_x` (start frame, metres
along that axis) and `floor_profile_depth` (metres), surveyed on site: drop the depth
sensor to the floor at a few stations, or read the pool drawings. The node
publishes the same messages as bottom-looking sonars: 9 floor points on the rays of
a 3 x 3 pattern in the down-camera optical frame (/sensors/bottom_points) and the
median range (/sensors/altitude).

Limits (docs/LOCALIZATION.md): the profile does not see drums (30 cm tall) or other
objects under the vehicle, and its error (survey + slope) enters the VO scale; the
uncertainty `floor_profile_sigma` is reported in the altitude message.
"""
import math

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point32
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud, Range
from std_msgs.msg import Float64

from .geometry import quaternion_matrix, yaw_matrix, heading
from .ros_utils import seconds
from .runtime import imu_qos, rig, run
from .floor_model import floor_points

class FloorPlanePrior(Node):
    def __init__(self):
        super().__init__('floor_plane_prior')
        defaults = {'floor_profile_x': [0., 30.], 'floor_profile_depth': [2.0, 2.0], 'floor_profile_sigma': .05,
                    'floor_profile_axis': 'y', 'rate': 20.}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.optical, self.mount, self.frame = rig(self)['down']
        self.profile_x = [float(v) for v in self.get_parameter('floor_profile_x').value]
        self.profile_depth = [float(v) for v in self.get_parameter('floor_profile_depth').value]
        if len(self.profile_x) != len(self.profile_depth) or len(self.profile_x) < 2 or \
                any(b <= a for a, b in zip(self.profile_x, self.profile_x[1:])):
            raise ValueError('floor_profile_x must be increasing and match floor_profile_depth')
        self.depth = self.attitude = None
        self.xy, self.yaw, self.last = np.zeros(2), 0., -1.
        self.points_pub = self.create_publisher(PointCloud, '/sensors/bottom_points', qos_profile_sensor_data)
        self.altitude_pub = self.create_publisher(Range, '/sensors/altitude', 10)
        self.create_subscription(Float64, '/depth_sensor', self.on_depth, 10)
        self.create_subscription(Odometry, '/localization/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, imu_qos())

    def on_depth(self, msg):
        if math.isfinite(msg.data) and msg.data >= 0:
            self.depth = float(msg.data)

    def on_odom(self, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        self.xy = np.array([p.x, p.y])
        self.yaw = heading(quaternion_matrix([o.x, o.y, o.z, o.w]))

    def on_imu(self, msg):
        if msg.orientation_covariance[0] < 0 or self.depth is None:
            return
        t = seconds(msg.header.stamp)
        if t - self.last < 1. / self.get_parameter('rate').value - 1e-6 and t >= self.last:
            return
        self.last = t
        o = msg.orientation
        rotation = quaternion_matrix([o.x, o.y, o.z, o.w])
        # Roll and pitch from the AHRS; heading from the odometry (pool axes): the IMU's own
        # heading reference is arbitrary.
        level = yaw_matrix(self.yaw) @ yaw_matrix(-heading(rotation)) @ rotation
        points = floor_points(self.depth, level, self.optical, self.mount, self.profile_x, self.profile_depth, self.xy,
                              axis=self.get_parameter('floor_profile_axis').value)
        cloud = PointCloud()
        cloud.header.stamp, cloud.header.frame_id = msg.header.stamp, self.frame
        cloud.points = [Point32(x=float(x), y=float(y), z=float(z)) for x, y, z in points]
        self.points_pub.publish(cloud)
        if len(points):
            out = Range()
            out.header = cloud.header
            out.radiation_type, out.field_of_view, out.min_range, out.max_range = Range.ULTRASOUND, .56, .08, 8.
            out.range = float(np.median(points[:, 2]))
            self.altitude_pub.publish(out)


def main():
    run(FloorPlanePrior)
