import copy
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64,Bool,String
from tf2_ros import TransformBroadcaster
from .geometry import quaternion_matrix,matrix_quaternion,yaw_matrix,heading
from .ros_utils import seconds,quaternion,broadcast_odometry
from .timing import is_fresh


class OpenVINSAdapter(Node):
    """Normalize the co-located IMU/base pose and constrain reported Z by pressure.

    OpenVINS retains its own internal estimator; this adapter does not fuse a
    second copy of the raw IMU. Hardware IMU/base extrinsics must be configured.
    """
    def __init__(self):
        super().__init__("openvins_adapter")
        self.declare_parameter("imu_in_base_xyz",[0.,0.,0.])
        self.declare_parameter("imu_to_base_xyzw",[0.,0.,0.,1.])
        self.mount = np.array(self.get_parameter("imu_in_base_xyz").value)
        self.r_base_imu = quaternion_matrix(self.get_parameter("imu_to_base_xyzw").value)
        self.depth,self.depth_time,self.last = None,-1.,-1.
        self.origin,self.reference = None,None
        self.pub = self.create_publisher(Odometry,"/localization/odom",10)
        self.valid = self.create_publisher(Bool,"/localization/valid",10)
        self.status = self.create_publisher(String,"/localization/status",10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry,"/ov_msckf/odomimu",self.odom,10)
        self.create_subscription(Float64,"/depth_sensor",self.on_depth,10)
        self.create_timer(0.1,self.watchdog)

    def on_depth(self,msg):
        if np.isfinite(msg.data) and msg.data>=0:
            self.depth = float(msg.data)
            self.depth_time = self.get_clock().now().nanoseconds*1e-9

    def watchdog(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if not is_fresh(now,self.last,.3):
            self.valid.publish(Bool(data=False))

    def odom(self,msg):
        now = self.get_clock().now().nanoseconds*1e-9
        t = seconds(msg.header.stamp)
        if self.depth is None or not is_fresh(now,t,.3) or not is_fresh(now,self.depth_time,.3):
            self.valid.publish(Bool(data=False))
            return
        try:
            r_world_imu = quaternion_matrix(quaternion(msg.pose.pose.orientation))
            r_world_base = r_world_imu@self.r_base_imu.T
            p = msg.pose.pose.position
            base_position = np.array([p.x,p.y,p.z])-r_world_base@self.mount
            if self.reference is None:
                self.reference = yaw_matrix(-heading(r_world_base))
                self.origin = base_position.copy()
            position = self.reference@(base_position-self.origin)
            position[2] = -self.depth
            rotation = self.reference@r_world_base
            out = copy.deepcopy(msg)
            out.header.frame_id,out.child_frame_id = "odom","base_link"
            out.pose.pose.position.x,out.pose.pose.position.y,out.pose.pose.position.z = map(float,position)
            q = matrix_quaternion(rotation)
            out.pose.pose.orientation.x,out.pose.pose.orientation.y,out.pose.pose.orientation.z,out.pose.pose.orientation.w = map(float,q)
            covariance = np.asarray(msg.pose.covariance).reshape(6,6).copy()
            transform = np.zeros((6,6))
            transform[:3,:3] = transform[3:,3:] = self.reference
            covariance = transform@covariance@transform.T
            covariance[2,:] = covariance[:,2] = 0
            covariance[2,2] = 0.02**2
            out.pose.covariance = covariance.ravel().tolist()
            # Upstream fast_state_propagate reports local IMU-frame velocity.
            v = msg.twist.twist.linear
            body_v = self.r_base_imu@np.array([v.x,v.y,v.z])
            angular = msg.twist.twist.angular
            body_w = self.r_base_imu@np.array([angular.x,angular.y,angular.z])
            body_v -= np.cross(body_w,self.mount)
            out.twist.twist.linear.x,out.twist.twist.linear.y,out.twist.twist.linear.z = map(float,body_v)
            out.twist.twist.angular.x,out.twist.twist.angular.y,out.twist.twist.angular.z = map(float,body_w)
            ok = np.isfinite(covariance).all() and max(covariance[0,0],covariance[1,1])<0.25
            self.pub.publish(out)
            broadcast_odometry(self.tf,out)
            self.valid.publish(Bool(data=bool(ok)))
            self.status.publish(String(data="openvins: tracking" if ok else "openvins: covariance too large"))
            self.last = t
        except ValueError:
            self.valid.publish(Bool(data=False))


def main(args=None):
    from .runtime import run
    run(OpenVINSAdapter)
