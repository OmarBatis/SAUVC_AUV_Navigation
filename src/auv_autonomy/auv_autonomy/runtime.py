import numpy as np
import rclpy
import copy
from rclpy.qos import qos_profile_sensor_data
from .geometry import FRONT_OPTICAL,DOWN_OPTICAL,UP_OPTICAL,yaw_matrix
from .vehicle import FRONT_CAMERA_MOUNT,DOWN_CAMERA_MOUNT,BACK_CAMERA_MOUNT,UP_CAMERA_MOUNT


def latest_sensor_qos():
    profile=copy.copy(qos_profile_sensor_data)
    profile.depth=1
    return profile


def imu_qos():
    """Best-effort IMU stream with a deep queue: a node busy with an image (tens of
    milliseconds) must not lose the 200 Hz samples needed for attitude interpolation."""
    profile=copy.copy(qos_profile_sensor_data)
    profile.depth=400
    return profile


def rig(node, include_up=False):
    output={}
    # Defaults: XYZ Octagon mounts (vehicle.py); the launch files pass the URDF values.
    cameras=[('front',FRONT_OPTICAL,list(FRONT_CAMERA_MOUNT)),('down',DOWN_OPTICAL,list(DOWN_CAMERA_MOUNT)),
             ('back',yaw_matrix(np.pi)@FRONT_OPTICAL,list(BACK_CAMERA_MOUNT))]
    if include_up:cameras.append(('up',UP_OPTICAL,list(UP_CAMERA_MOUNT)))
    for name,rotation,mount in cameras:
        node.declare_parameter(name+'_rotation',rotation.ravel().tolist())
        node.declare_parameter(name+'_mount',mount)
        r=np.array(node.get_parameter(name+'_rotation').value).reshape(3,3)
        t=np.array(node.get_parameter(name+'_mount').value)
        if not np.allclose(r.T@r,np.eye(3),atol=1e-5) or np.linalg.det(r)<.99:
            raise ValueError('Invalid camera rotation: '+name)
        output[name]=(r,t,'camera_link_optical' if name=='front' else name+'_camera_link_optical')
    return output


def run(node_type):
    rclpy.init()
    node=None
    try:
        node=node_type()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():raise
    finally:
        if node is not None:
            if rclpy.ok() and hasattr(node,'publish_stop'):node.publish_stop()
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
