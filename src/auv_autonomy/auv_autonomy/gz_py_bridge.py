"""Optional Python ROS 2 <-> Gazebo Transport bridge (simulation only).

The production launch uses ``ros_gz_bridge`` with ``config/bridge.yaml``.
This fallback reads the SAME YAML format and reproduces the ros_gz message
conversions for the topic types used by this project. It exists so the
complete stack can run where ``ros_gz_bridge`` is not installed (for example
the conda-packaged ROS 2 Humble + Gazebo Harmonic validation environment).
It needs the ``gz.transport13`` / ``gz.msgs10`` Python bindings.

It never invents data: every ROS message is a converted Gazebo message and
every Gazebo command is a converted ROS message.
"""
import os
import sys
import threading

import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo, Imu, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, Bool, String

GZ_PIXEL_FORMATS = {1: ('mono8', 1, np.uint8), 3: ('rgb8', 3, np.uint8), 4: ('rgba8', 4, np.uint8),
                    5: ('bgra8', 4, np.uint8), 8: ('bgr8', 3, np.uint8), 13: ('32FC1', 1, np.float32)}


def _stamp(header):
    return Time(sec=int(header.stamp.sec), nanosec=int(header.stamp.nsec))


def _header_value(header, key, default=''):
    for item in header.data:
        if item.key == key and len(item.value):
            return item.value[0]
    return default


def _ros_header(ros_header, gz_header):
    ros_header.stamp = _stamp(gz_header)
    ros_header.frame_id = _header_value(gz_header, 'frame_id')


def gz_to_ros_imu(msg):
    out = Imu()
    _ros_header(out.header, msg.header)
    o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
    out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = o.x, o.y, o.z, o.w
    out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = w.x, w.y, w.z
    out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = a.x, a.y, a.z
    for name in ('orientation_covariance', 'angular_velocity_covariance', 'linear_acceleration_covariance'):
        values = list(getattr(msg, name).data)
        if len(values) == 9:
            setattr(out, name, [float(v) for v in values])
    return out


def gz_to_ros_image(msg):
    out = Image()
    _ros_header(out.header, msg.header)
    fmt = GZ_PIXEL_FORMATS.get(int(msg.pixel_format_type))
    if fmt is None:
        raise ValueError('unsupported Gazebo pixel format %d' % msg.pixel_format_type)
    out.encoding, channels, dtype = fmt
    out.height, out.width = int(msg.height), int(msg.width)
    out.is_bigendian = 0
    out.step = int(msg.step) if msg.step else out.width * channels * np.dtype(dtype).itemsize
    out.data = bytes(msg.data)
    return out


def gz_to_ros_camera_info(msg):
    out = CameraInfo()
    _ros_header(out.header, msg.header)
    out.width, out.height = int(msg.width), int(msg.height)
    if msg.HasField('distortion'):
        model = int(msg.distortion.model)
        out.distortion_model = {0: 'plumb_bob', 1: 'rational_polynomial', 2: 'equidistant'}.get(model, 'plumb_bob')
        out.d = [float(v) for v in msg.distortion.k]
    k = list(msg.intrinsics.k)
    if len(k) == 9:
        out.k = [float(v) for v in k]
    p = list(msg.projection.p)
    if len(p) == 12:
        out.p = [float(v) for v in p]
    r = list(msg.rectification_matrix)
    if len(r) == 9:
        out.r = [float(v) for v in r]
    return out


def gz_to_ros_odometry(msg):
    out = Odometry()
    _ros_header(out.header, msg.header)
    out.child_frame_id = _header_value(msg.header, 'child_frame_id')
    p, q = msg.pose.position, msg.pose.orientation
    out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = p.x, p.y, p.z
    out.pose.pose.orientation.x, out.pose.pose.orientation.y = q.x, q.y
    out.pose.pose.orientation.z, out.pose.pose.orientation.w = q.z, q.w
    lv, av = msg.twist.linear, msg.twist.angular
    out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = lv.x, lv.y, lv.z
    out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = av.x, av.y, av.z
    return out


def gz_to_ros_clock(msg):
    out = Clock()
    out.clock = Time(sec=int(msg.sim.sec), nanosec=int(msg.sim.nsec))
    return out


def gz_to_ros_joint_state(msg):
    out = JointState()
    _ros_header(out.header, msg.header)
    for joint in msg.joint:
        out.name.append(joint.name)
        axis = joint.axis1
        out.position.append(float(axis.position))
        out.velocity.append(float(axis.velocity))
        out.effort.append(float(axis.force))
    return out


def gz_to_ros_float64(msg):
    return Float64(data=float(msg.data))


def gz_to_ros_bool(msg):
    return Bool(data=bool(msg.data))


def gz_to_ros_string(msg):
    return String(data=str(msg.data))


class _Converters:
    """ROS type, gz type, gz module/class, and direction-specific converters."""
    def __init__(self):
        from gz.msgs10 import (imu_pb2, image_pb2, camera_info_pb2, odometry_pb2, clock_pb2,
                               twist_pb2, double_pb2, boolean_pb2, stringmsg_pb2, model_pb2)
        self.gz_types = {
            'gz.msgs.IMU': imu_pb2.IMU, 'gz.msgs.Image': image_pb2.Image,
            'gz.msgs.CameraInfo': camera_info_pb2.CameraInfo, 'gz.msgs.Odometry': odometry_pb2.Odometry,
            'gz.msgs.Clock': clock_pb2.Clock, 'gz.msgs.Twist': twist_pb2.Twist,
            'gz.msgs.Double': double_pb2.Double, 'gz.msgs.Boolean': boolean_pb2.Boolean,
            'gz.msgs.StringMsg': stringmsg_pb2.StringMsg, 'gz.msgs.Model': model_pb2.Model,
        }
        self.ros_types = {
            'sensor_msgs/msg/Imu': Imu, 'sensor_msgs/msg/Image': Image,
            'sensor_msgs/msg/CameraInfo': CameraInfo, 'nav_msgs/msg/Odometry': Odometry,
            'rosgraph_msgs/msg/Clock': Clock, 'geometry_msgs/msg/Twist': Twist,
            'std_msgs/msg/Float64': Float64, 'std_msgs/msg/Bool': Bool, 'std_msgs/msg/String': String,
            'sensor_msgs/msg/JointState': JointState,
        }
        self.to_ros = {
            ('gz.msgs.IMU', 'sensor_msgs/msg/Imu'): gz_to_ros_imu,
            ('gz.msgs.Image', 'sensor_msgs/msg/Image'): gz_to_ros_image,
            ('gz.msgs.CameraInfo', 'sensor_msgs/msg/CameraInfo'): gz_to_ros_camera_info,
            ('gz.msgs.Odometry', 'nav_msgs/msg/Odometry'): gz_to_ros_odometry,
            ('gz.msgs.Clock', 'rosgraph_msgs/msg/Clock'): gz_to_ros_clock,
            ('gz.msgs.Model', 'sensor_msgs/msg/JointState'): gz_to_ros_joint_state,
            ('gz.msgs.Double', 'std_msgs/msg/Float64'): gz_to_ros_float64,
            ('gz.msgs.Boolean', 'std_msgs/msg/Bool'): gz_to_ros_bool,
            ('gz.msgs.StringMsg', 'std_msgs/msg/String'): gz_to_ros_string,
        }
        self.to_gz = {
            ('geometry_msgs/msg/Twist', 'gz.msgs.Twist'): self.ros_twist_to_gz,
            ('std_msgs/msg/Float64', 'gz.msgs.Double'): self.ros_float64_to_gz,
            ('std_msgs/msg/Bool', 'gz.msgs.Boolean'): self.ros_bool_to_gz,
            ('std_msgs/msg/String', 'gz.msgs.StringMsg'): self.ros_string_to_gz,
        }

    def ros_twist_to_gz(self, msg):
        out = self.gz_types['gz.msgs.Twist']()
        out.linear.x, out.linear.y, out.linear.z = msg.linear.x, msg.linear.y, msg.linear.z
        out.angular.x, out.angular.y, out.angular.z = msg.angular.x, msg.angular.y, msg.angular.z
        return out

    def ros_float64_to_gz(self, msg):
        out = self.gz_types['gz.msgs.Double']()
        out.data = float(msg.data)
        return out

    def ros_bool_to_gz(self, msg):
        out = self.gz_types['gz.msgs.Boolean']()
        out.data = bool(msg.data)
        return out

    def ros_string_to_gz(self, msg):
        out = self.gz_types['gz.msgs.StringMsg']()
        out.data = str(msg.data)
        return out


class GzPyBridge(Node):
    def __init__(self):
        super().__init__('gz_py_bridge')
        self.declare_parameter('config_file', '')
        # Camera intrinsics do not change during a run; forwarding every CameraInfo costs
        # as much Python time as the image itself. Throttled by message (simulation) time.
        self.declare_parameter('camera_info_rate', 2.0)
        from gz.transport13 import Node as GzNode
        self.gz = GzNode()
        self.conv = _Converters()
        self.lock = threading.Lock()
        self.counts = {}
        entries = yaml.safe_load(open(self.get_parameter('config_file').value)) or []
        self.keep = []
        for entry in entries:
            ros_topic, gz_topic = entry['ros_topic_name'], entry['gz_topic_name']
            ros_type, gz_type = entry['ros_type_name'], entry['gz_type_name']
            direction = entry.get('direction', 'BIDIRECTIONAL')
            if direction in ('GZ_TO_ROS', 'BIDIRECTIONAL'):
                self._gz_to_ros(gz_topic, gz_type, ros_topic, ros_type, int(entry.get('publisher_queue', 10)))
            if direction in ('ROS_TO_GZ', 'BIDIRECTIONAL'):
                self._ros_to_gz(ros_topic, ros_type, gz_topic, gz_type, int(entry.get('subscriber_queue', 10)))
        self.create_timer(10.0, self._report)

    def _gz_to_ros(self, gz_topic, gz_type, ros_topic, ros_type, depth):
        converter = self.conv.to_ros.get((gz_type, ros_type))
        if converter is None:
            self.get_logger().error('unsupported GZ_TO_ROS pair %s -> %s' % (gz_type, ros_type))
            return
        qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        publisher = self.create_publisher(self.conv.ros_types[ros_type], ros_topic, qos)

        period = 1.0 / max(1e-3, float(self.get_parameter('camera_info_rate').value)) \
            if gz_type == 'gz.msgs.CameraInfo' else 0.
        last = [-1e9]

        def callback(msg, publisher=publisher, converter=converter, topic=ros_topic):
            try:
                if period > 0.:
                    stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                    if last[0] - .5 < stamp < last[0] + period:
                        return
                    last[0] = stamp
                publisher.publish(converter(msg))
                with self.lock:
                    self.counts[topic] = self.counts.get(topic, 0) + 1
            except Exception as error:  # pragma: no cover - logged diagnostic
                self.get_logger().warning('%s conversion failed: %s' % (topic, error), throttle_duration_sec=5.)
        if not self.gz.subscribe(self.conv.gz_types[gz_type], gz_topic, callback):
            self.get_logger().error('gz subscribe failed: ' + gz_topic)
        self.keep.append(callback)

    def _ros_to_gz(self, ros_topic, ros_type, gz_topic, gz_type, depth):
        converter = self.conv.to_gz.get((ros_type, gz_type))
        if converter is None:
            self.get_logger().error('unsupported ROS_TO_GZ pair %s -> %s' % (ros_type, gz_type))
            return
        publisher = self.gz.advertise(gz_topic, self.conv.gz_types[gz_type])

        def callback(msg, publisher=publisher, converter=converter):
            publisher.publish(converter(msg))
        self.create_subscription(self.conv.ros_types[ros_type], ros_topic, callback, depth)
        self.keep.append((publisher, callback))

    def _report(self):
        with self.lock:
            summary = ', '.join('%s=%d' % item for item in sorted(self.counts.items()))
        self.get_logger().info('bridged message counts: ' + (summary or 'none yet'))


def main():
    rclpy.init()
    node = GzPyBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        # gz-transport's Python bindings can crash in their static destructors after a
        # signal-driven shutdown; everything is flushed here, so exit without them.
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
