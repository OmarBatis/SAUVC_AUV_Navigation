"""Real vehicle entry point (Jetson + STM32 hub).

    ros2 launch auv_bringup robot.launch.py                     # full stack; arm + start by service
    ros2 launch auv_bringup robot.launch.py profile:=qualification
    ros2 launch auv_bringup robot.launch.py mode:=sensors       # drivers only: check rates, calibrate
    ros2 launch auv_bringup robot.launch.py mode:=thrusters      # thruster manager + hub only (bench, teleop)
    ros2 launch auv_bringup robot.launch.py mode:=dry_run       # full stack, hub never armed (in-water checks)

Start of an attempt (docs/DEPLOYMENT.md): vehicle at the surface in the starting zone,
kill switch closed, then
    ros2 service call /hardware/arm std_srvs/srv/SetBool "{data: true}"
    ros2 service call /mission/start std_srvs/srv/Trigger
The same autonomy executables and topics as in simulation (docs/SIM_TO_REAL.md);
only the drivers differ: cameras (v4l2_camera), IMU (`imu_launch`: the team's AHRS
driver), STM32 hub (eight thrusters, ball winch + electromagnet + hall sensor, pressure,
leak, kill switch, battery), 2-channel hydrophone board. The flare order comes from the
team's green lamp in the starting zone (green_light_receiver on the cameras).
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODES = ('full', 'sensors', 'thrusters', 'dry_run')


def _truth(text):
    return str(text).strip().lower() in ('1', 'true', 'yes', 'on')


def configure(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    mode = value('mode')
    if mode not in MODES:
        raise ValueError('mode must be one of %s' % (MODES,))
    bringup = Path(get_package_share_directory('auv_bringup'))
    hardware = Path(get_package_share_directory('auv_hardware'))
    autonomy = Path(get_package_share_directory('auv_autonomy'))
    robot_config = value('robot_config') or str(bringup / 'config/robot.yaml')
    config = yaml.safe_load(Path(robot_config).read_text())
    thrusters = value('thrusters_config') or str(hardware / 'config/thrusters.yaml')
    calibration_dir = Path(value('calibration_dir') or str(bringup / 'config'))
    actions = [LogInfo(msg='[auv_bringup] robot mode=%s profile=%s config=%s' % (mode, value('profile'), robot_config))]

    # ── drivers ──
    try:
        get_package_share_directory('v4l2_camera')
        have_v4l2 = True
    except PackageNotFoundError:
        have_v4l2 = False
    for name, cam in (config.get('cameras') or {}).items():
        if not cam.get('device'):
            continue
        if not have_v4l2:
            actions.append(LogInfo(msg='[auv_bringup] WARNING: v4l2_camera not installed '
                                       '(sudo apt install ros-humble-v4l2-camera); %s camera not started' % name))
            continue
        actions.append(Node(package='v4l2_camera', executable='v4l2_camera_node', name=name + '_camera',
                            output='screen', parameters=[{
                                'video_device': cam['device'], 'image_size': [int(cam['width']), int(cam['height'])],
                                'camera_frame_id': 'camera_link_optical' if name == 'front' else name + '_camera_link_optical',
                                'camera_info_url': 'file://' + str(calibration_dir / cam.get('calibration', name + '.yaml')),
                                'output_encoding': 'rgb8'}],
                            remappings=[('image_raw', '/%s_camera/image_raw' % name),
                                        ('camera_info', '/%s_camera/camera_info' % name)]))
    if value('imu_launch'):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(value('imu_launch'))))
    else:
        actions.append(LogInfo(msg='[auv_bringup] imu_launch not given: /imu/data (with orientation, >= 100 Hz) '
                                   'must come from your AHRS driver'))
    hub = {'port': value('hub_port')}
    actions.append(Node(package='auv_hardware', executable='stm32_bridge', output='screen', respawn=True,
                        respawn_delay=1.0, parameters=[thrusters, hub]))
    if mode != 'sensors':
        actions.append(Node(package='auv_hardware', executable='thruster_manager', output='screen', respawn=True,
                            respawn_delay=1.0, parameters=[thrusters]))
    if _truth(value('hydrophones')) and mode != 'thrusters':
        actions.append(Node(package='auv_hardware', executable='hydrophone_driver', output='screen', respawn=True,
                            parameters=[thrusters, {'port': value('hydrophone_port')}]))
    if value('bottom_ranging') == 'prior' and mode != 'thrusters':
        # robot.yaml also holds launch settings (cameras) that are not ROS parameters, so the
        # node's own block is passed as a dict (a params file must hold only ros__parameters blocks).
        prior = ((config.get('floor_plane_prior') or {}).get('ros__parameters') or {})
        actions.append(Node(package='auv_autonomy', executable='floor_plane_prior', output='screen', respawn=True,
                            parameters=[str(autonomy / 'config/cameras.yaml'), dict(prior)]))

    # ── autonomy (identical executables to the simulation) ──
    if mode in ('full', 'dry_run'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(autonomy / 'launch/hardware.launch.py')),
            launch_arguments=[('profile', value('profile')), ('autostart', 'false'), ('odometry', value('odometry')),
                              ('require_obstacle_sonar', value('obstacle_sonar')),
                              ('bottom_ranging', value('bottom_ranging')),
                              ('colour_method', value('colour_method')), ('colour_model', value('colour_model')),
                              ('task_order', value('task_order'))]))
    if mode == 'dry_run':
        actions.append(LogInfo(msg='[auv_bringup] dry_run: never call /hardware/arm; thrusters stay neutral'))
    return actions


def generate_launch_description():
    args = {'mode': ('full', ' | '.join(MODES)),
            'profile': ('full_tasks', 'full_tasks | qualification | navigation_demo'),
            'robot_config': ('', 'config/robot.yaml of auv_bringup by default'),
            'thrusters_config': ('', 'auv_hardware config/thrusters.yaml by default'),
            'calibration_dir': ('', 'directory with front.yaml, down.yaml ... camera calibrations'),
            'imu_launch': ('', 'launch file of the AHRS driver publishing /imu/data'),
            'hub_port': ('/dev/ttyACM0', 'STM32 thruster hub serial port'),
            'hydrophones': ('true', 'start the hydrophone capture board driver'),
            'hydrophone_port': ('/dev/ttyACM1', 'hydrophone board serial port'),
            'bottom_ranging': ('prior', 'prior (depth + surveyed pool profile) | sonar (external bottom sonar driver)'),
            'obstacle_sonar': ('false', 'true only if a scanning sonar driver publishes /sensors/obstacle_scan'),
            'odometry': ('sonar_vo', 'sonar_vo | openvins | external'),
            'colour_method': ('water_contrast', 'colour after YOLO: water_contrast (fitted model) | hue_ranges (v3.1 hue votes)'),
            'colour_model': ('', 'colour model JSON; the shipped one is fitted on simulator views - refit it '
                                 'for your pool (docs/CALIBRATION.md section 4)'),
            'task_order': ('drums_first', 'drums_first | flares_first')}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()] +
                             [OpaqueFunction(function=configure)])
