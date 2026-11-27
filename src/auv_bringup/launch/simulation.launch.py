"""SAUVC simulation entry point (Gazebo Harmonic + the complete vehicle software).

    ros2 launch auv_bringup simulation.launch.py                        # full attempt, random layout
    ros2 launch auv_bringup simulation.launch.py mode:=qualification
    ros2 launch auv_bringup simulation.launch.py mode:=navigation       # navigation demo (no task claims)
    ros2 launch auv_bringup simulation.launch.py mode:=perception       # sensors + perception + mapping, parked
    ros2 launch auv_bringup simulation.launch.py mode:=localization pattern:=lawnmower
    ros2 launch auv_bringup simulation.launch.py mode:=thrusters        # + thruster allocation + STM32 hub model
    ros2 launch auv_bringup simulation.launch.py suite:=low_cost        # no scanning sonar, floor from depth + survey

Every argument of `auv_autonomy simulation.launch.py` can be added unchanged, e.g.
seed:=1007 water:=turbid imu_model:=poor headless:=true bridge:=python camera_profile:=ci.
Module test modes:
  perception    the full sensor chain (water/camera model, detector, colour, ranging, map,
                pinger bearings, square markers) with the vehicle parked in the start zone
                (no mission). Watch RViz / `ros2 topic echo /perception/tracked_targets`.
  localization  no mission planner: scripted_motion drives `pattern` (square | lawnmower |
                line) on the vehicle's own odometry; /evaluation/localization reports the
                error against simulation truth.
  thrusters     full mission + auv_hardware thruster_manager + stm32_bridge against the
                firmware model (loopback): the same ROS -> serial -> firmware chain as the
                real vehicle runs on the simulated commands (the Gazebo vehicle itself is
                still moved by its velocity plugin).
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODES = {
    'full': {'profile': 'full_tasks'},
    'qualification': {'profile': 'qualification'},
    'navigation': {'profile': 'navigation_demo'},
    'perception': {'profile': 'full_tasks', 'autostart': 'false'},
    'localization': {'profile': 'navigation_demo', 'mission': 'false'},
    'thrusters': {'profile': 'full_tasks'},
}
SUITES = {'reference': {}, 'low_cost': {'obstacle_sonar': 'false', 'bottom_ranging': 'prior'}}



def _drop_opencv_qt_environment():
    """The pip opencv-python wheel sets QT_QPA_PLATFORM_PLUGIN_PATH / QT_QPA_FONTDIR to its own
    bundled Qt when imported. Child processes (Gazebo GUI, RViz) built against the system Qt then
    abort ("Could not load the Qt platform plugin xcb ... cv2/qt/plugins"). Remove such values
    before any process is started."""
    for key in ('QT_QPA_PLATFORM_PLUGIN_PATH', 'QT_QPA_FONTDIR', 'QT_PLUGIN_PATH'):
        if 'cv2' in os.environ.get(key, ''):
            del os.environ[key]


def configure(context):
    _drop_opencv_qt_environment()
    value = lambda key: LaunchConfiguration(key).perform(context)
    mode, suite = value('mode'), value('suite')
    if mode not in MODES:
        raise ValueError('mode must be one of %s' % sorted(MODES))
    if suite not in SUITES:
        raise ValueError('suite must be reference or low_cost')
    autonomy = Path(get_package_share_directory('auv_autonomy'))
    arguments = dict(MODES[mode], **SUITES[suite])
    # Explicit command-line values win over the mode defaults.
    for key in list(arguments):
        if key in context.launch_configurations and key not in ('mode', 'suite'):
            arguments[key] = context.launch_configurations[key]
    actions = [LogInfo(msg='[auv_bringup] simulation mode=%s suite=%s %s' % (mode, suite, arguments)),
               IncludeLaunchDescription(PythonLaunchDescriptionSource(str(autonomy / 'launch/simulation.launch.py')),
                                        launch_arguments=list(arguments.items()))]
    sim_time = {'use_sim_time': True}
    if mode == 'localization':
        actions.append(Node(package='auv_autonomy', executable='scripted_motion', output='screen',
                            parameters=[{'pattern': value('pattern'), 'loops': int(value('loops'))}, sim_time]))
    if mode == 'thrusters':
        hardware = Path(get_package_share_directory('auv_hardware'))
        config = str(hardware / 'config/thrusters.yaml')
        actions += [
            Node(package='auv_hardware', executable='thruster_manager', output='screen', parameters=[config, sim_time]),
            Node(package='auv_hardware', executable='stm32_bridge', output='screen',
                 parameters=[config, {'port': 'loopback', 'auto_arm': True, 'publish_depth': False,
                                      'winch': False}, sim_time])]   # Gazebo owns the winch joint in simulation
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='full', description=' | '.join(MODES)),
        DeclareLaunchArgument('suite', default_value='reference',
                              description='reference (scanning sonar + bottom sonars) | low_cost (cameras, IMU, depth, hydrophones)'),
        DeclareLaunchArgument('pattern', default_value='square', description='localization mode: square | lawnmower | line'),
        DeclareLaunchArgument('loops', default_value='2', description='localization mode: pattern repetitions'),
        OpaqueFunction(function=configure)])
