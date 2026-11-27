from collections import deque
import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from auv_nav_msgs.msg import Target as TargetMsg
from .models import Target,CLASS_IDS
from .geometry import quaternion_matrix,matrix_quaternion


def seconds(stamp):
    return float(stamp.sec)+float(stamp.nanosec)*1e-9


def stamp(seconds_value):
    ns = int(round(float(seconds_value)*1e9))
    return TimeMsg(sec=ns//1000000000,nanosec=ns%1000000000)


def quaternion(q):
    return np.array([q.x,q.y,q.z,q.w],dtype=float)


def target_message(target):
    out = TargetMsg()
    out.observed_at = stamp(target.stamp)
    out.track_id,out.hits = int(target.track_id),min(65535,int(target.hits))
    out.class_id,out.label = CLASS_IDS[target.label],target.label
    out.confidence = float(target.confidence)
    out.range_from_camera = float(target.range_from_camera)
    out.position.x,out.position.y,out.position.z = map(float,target.position)
    out.position_covariance = target.covariance.ravel().tolist()
    out.normal_valid = target.normal is not None
    if out.normal_valid:
        out.normal.x,out.normal.y,out.normal.z = map(float,target.normal)
    out.radius,out.height = float(target.radius),float(target.height)
    out.method,out.camera = target.method,target.camera
    return out


def from_target_message(msg):
    normal = [msg.normal.x,msg.normal.y,msg.normal.z] if msg.normal_valid else None
    return Target(msg.label,[msg.position.x,msg.position.y,msg.position.z],
                  np.array(msg.position_covariance).reshape(3,3),seconds(msg.observed_at),
                  msg.confidence,msg.radius,msg.height,normal,msg.method,msg.camera,
                  msg.track_id,msg.hits,msg.range_from_camera)


class PoseHistory:
    def __init__(self,maxlen=400):
        self.samples = deque(maxlen=maxlen)

    def add(self,msg):
        t = seconds(msg.header.stamp)
        p = msg.pose.pose.position
        try:
            r = quaternion_matrix(quaternion(msg.pose.pose.orientation))
        except ValueError:
            return
        covariance = np.asarray(msg.pose.covariance,dtype=float).reshape(6,6)[:3,:3]
        if not np.isfinite([p.x,p.y,p.z]).all() or not np.isfinite(covariance).all():
            return
        if self.samples and t < self.samples[-1][0]-0.01:
            self.samples.clear()
        self.samples.append((t,np.array([p.x,p.y,p.z]),r,covariance))

    def at(self,t,tolerance=0.15):
        if not self.samples:
            raise ValueError("No odometry")
        before = next((s for s in reversed(self.samples) if s[0]<=t),None)
        after = next((s for s in self.samples if s[0]>=t),None)
        if before is None or after is None:
            near = min(self.samples,key=lambda s:abs(s[0]-t))
            if abs(near[0]-t)>tolerance:
                raise ValueError("Odometry and image timestamps differ")
            return near[1:]
        if t-before[0]>tolerance or after[0]-t>tolerance:
            raise ValueError("Odometry interpolation gap")
        if after[0]-before[0]<1e-6:
            return before[1:]
        f = (t-before[0])/(after[0]-before[0])
        q0,q1 = matrix_quaternion(before[2]),matrix_quaternion(after[2])
        if np.dot(q0,q1)<0:
            q1 = -q1
        q = (1-f)*q0+f*q1
        return ((1-f)*before[1]+f*after[1],quaternion_matrix(q),
                (1-f)*before[3]+f*after[3])


def broadcast_odometry(broadcaster,msg):
    tf = TransformStamped()
    tf.header = msg.header
    tf.child_frame_id = msg.child_frame_id
    tf.transform.translation.x = msg.pose.pose.position.x
    tf.transform.translation.y = msg.pose.pose.position.y
    tf.transform.translation.z = msg.pose.pose.position.z
    tf.transform.rotation = msg.pose.pose.orientation
    broadcaster.sendTransform(tf)
