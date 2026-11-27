#!/usr/bin/env python3
"""Run on the target ROS installation after building, before starting Gazebo."""
import importlib
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory, get_package_prefix, PackageNotFoundError
from auv_nav_msgs.msg import Target, TargetArray, HydrophoneFrame, PingerBearing, PingerEstimate, BallObservationArray, ManipulatorState  # noqa: F401
from cv_bridge import CvBridge  # noqa: F401

NODES = ['vo_node', 'detector_node', 'localizer_node', 'acoustic_node', 'planner_node', 'controller', 'task_perception_node',
         'manipulator_node', 'comms_node', 'sim_sensors', 'sim_topside_modem', 'sensor_fault_injector', 'evaluation_node',
         'detection_viewer', 'green_light_receiver', 'sim_topside_light']
for name in NODES:
    importlib.import_module('auv_autonomy.' + name)
for package in ['auv_autonomy', 'auv_planar_sim', 'object_detection', 'auv_gz_plugins', 'xacro', 'robot_state_publisher',
                'xyz_octagon_1_line_assembly']:
    get_package_share_directory(package)
model = Path(get_package_share_directory('object_detection')) / 'weights/shape3_from_best4.torchscript'
if not model.is_file():
    raise FileNotFoundError(model)
sim = Path(get_package_share_directory('auv_planar_sim'))
robot = sim / 'urdf/auv_octagon.urdf.xacro'
mesh = Path(get_package_share_directory('xyz_octagon_1_line_assembly')) / 'meshes/sim/octagon_body.dae'
if not robot.is_file() or not mesh.is_file():
    raise RuntimeError('XYZ Octagon robot or body mesh missing from the install. Rebuild the workspace.')
if not (sim / 'models/sauvc_pool_2027/model.sdf').is_file() or not (sim / 'worlds/sauvc_2027.world').is_file():
    raise RuntimeError('SAUVC 2027 competition pool missing from the install. Rebuild the workspace.')
viewer = Path(get_package_prefix('auv_autonomy')) / 'lib/auv_autonomy/detection_viewer'
if not os.access(viewer, os.X_OK):
    raise FileNotFoundError(f'Camera viewer missing at {viewer}. Rebuild the auv_autonomy package.')
plugins = Path(get_package_prefix('auv_gz_plugins')) / 'lib/auv_gz_plugins'
missing = [p for p in ('SauvcHydrodynamicBody', 'SauvcCagingGripper', 'SauvcWorldMonitor', 'SauvcJointStateRate')
           if not (plugins / ('lib%s.so' % p)).is_file()]
if missing:
    raise FileNotFoundError('Gazebo systems not built: %s' % ', '.join(missing))
if str(plugins) not in os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''):
    print('NOTE: GZ_SIM_SYSTEM_PLUGIN_PATH does not list %s yet; the launch file adds it.' % plugins)
bridges = []
try:
    get_package_share_directory('ros_gz_bridge')
    bridges.append('ros_gz_bridge (bridge:=ros_gz, default)')
except PackageNotFoundError:
    pass
try:
    importlib.import_module('gz.transport13')
    importlib.import_module('gz.msgs10')
    bridges.append('python gz-transport bindings (bridge:=python)')
except ImportError:
    pass
if not bridges:
    raise RuntimeError('No Gazebo-ROS bridge: install ros-humble-ros-gzharmonic, or python3-gz-transport13 + python3-gz-msgs10')
print('ROS nodes, Gazebo systems, three-class YOLO, XYZ Octagon robot, SAUVC 2027 pool and detection viewer are available.')
print('Bridges available: ' + '; '.join(bridges))
