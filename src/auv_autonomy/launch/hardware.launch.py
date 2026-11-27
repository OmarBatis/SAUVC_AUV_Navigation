"""Vehicle launch: autonomy processing nodes only (no simulator, no truth consumers).

    ros2 launch auv_autonomy hardware.launch.py profile:=full_tasks autostart:=false

Hardware drivers are EXTERNAL and must provide the interfaces in
docs/INTERFACES.md (cameras + calibrated camera_info, IMU, depth, bottom ranges,
2-channel hydrophone PCM, winch rope payout + magnet + hall sensor (stm32_bridge),
thruster mixer consuming /cmd_vel_ramped, e-stop). The flare order arrives over the
team's green lamp: green_light_receiver reads it from the front / back cameras.
See docs/HARDWARE_INTERFACE.md for what must be written for the team's electronics.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROFILES = ('full_tasks', 'navigation_demo', 'qualification')


def configure(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    truth = lambda key: value(key).strip().lower() in ('1', 'true', 'yes', 'on')
    profile = value('profile')
    if profile not in PROFILES:
        raise ValueError('profile must be one of %s' % (PROFILES,))
    params = [value('config'), value('cameras'), value('acoustics'), {'use_sim_time': False}]
    # Same restart policy as the simulation: perception, mapping, acoustics, manipulator
    # supervision and control may restart; the planner (mission state) and the odometry
    # (frame continuity) do not.
    restartable = {'three_camera_detector', 'metric_localizer', 'acoustic_estimator', 'task_perception',
                   'manipulator_supervisor', 'autonomy_controller', 'comms_receiver', 'green_light_receiver'}
    node = lambda executable, extra=None: Node(package='auv_autonomy', executable=executable, output='screen',
                                               respawn=executable in restartable, respawn_delay=2.0,
                                               parameters=params + ([extra] if extra else []))
    colour = {'colour_method': value('colour_method')}
    if value('colour_model'):
        colour['colour_model'] = value('colour_model')     # refit for your pool: scripts/fit_colour_model.py
    actions = [
        node('three_camera_detector', dict({'show_window': False}, **colour)),
        node('metric_localizer', {'show_window': truth('show_window'),
                                  'gate_profile': 'qualification' if profile == 'qualification' else 'navigation'}),
        node('autonomy_planner', {'autostart': truth('autostart'), 'profile': profile,
                                  'require_obstacle_sonar': truth('require_obstacle_sonar'),
                                  'magnetic_gripper': True, 'gripper_fingers': False,
                                  'arena_task_order': value('task_order'),
                                  # a floor PRIOR (depth + survey) does not measure inside a drum
                                  'arena_altitude_measures_drum_floor': value('bottom_ranging') == 'sonar'}),
        node('autonomy_controller'),
        node('manipulator_supervisor', {'magnetic_gripper': True, 'gripper_fingers': False}),
    ]
    if profile != 'qualification':
        actions += [node('acoustic_estimator'), node('task_perception', colour)]
    if profile == 'full_tasks':
        actions += [node('comms_receiver'), node('green_light_receiver')]
    odometry = value('odometry')
    if odometry == 'sonar_vo':
        actions.append(node('visual_estimator'))
    elif odometry == 'openvins':
        if not value('vio_config'):
            raise ValueError('Supply a hardware-calibrated OpenVINS vio_config')
        actions += [Node(package='ov_msckf', executable='run_subscribe_msckf', namespace='ov_msckf', output='screen',
                         parameters=[{'config_path': value('vio_config'), 'use_sim_time': False}]),
                    node('openvins_adapter')]
    elif odometry != 'external':
        raise ValueError('odometry: sonar_vo, openvins, or external')
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('auv_autonomy'))
    defaults = {'config': str(share / 'config/autonomy.yaml'), 'cameras': str(share / 'config/cameras.yaml'),
                'acoustics': str(share / 'config/acoustics.yaml'), 'profile': 'full_tasks', 'autostart': 'false',
                'odometry': 'sonar_vo', 'vio_config': '', 'show_window': 'false', 'require_obstacle_sonar': 'true',
                'bottom_ranging': 'sonar', 'colour_method': 'water_contrast', 'colour_model': '',
                'task_order': 'drums_first'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] +
                             [OpaqueFunction(function=configure)])
