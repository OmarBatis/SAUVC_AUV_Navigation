"""Advanced SAUVC simulation: SAUVC 2027 competition pool (rulebook v2027.4.1, Figure 5),
randomized rule-sized props, XYZ Octagon task robot (8 thrusters, 2 hydrophones, magnetic
winch, green-light order link).

    ros2 launch auv_autonomy simulation.launch.py profile:=full_tasks
    ros2 launch auv_autonomy simulation.launch.py profile:=navigation_demo
    ros2 launch auv_autonomy simulation.launch.py profile:=qualification

The ORIGINAL simulator (ros2 launch auv_planar_sim simulation.launch.py) and the
original manager FSM are untouched. This launch runs exactly ONE mission
coordinator (autonomy_planner, which owns the mission FSM and is the only
publisher of /cmd_vel, /cmd_depth and /manipulator/goal) and exactly ONE
authoritative motion controller (autonomy_controller -> /cmd_vel_ramped ->
Gazebo VelocityControl).

Simulation truth (the private scenario file, /ground_truth, /sim/*) is given
ONLY to the measurement simulator, the simulated top-side modem, the camera
fault injector (no truth, only frames) and the referee/evaluator.
"""
import datetime
import json
import os
import subprocess
from pathlib import Path
from platform import release
import xml.etree.ElementTree as ET

import yaml
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROFILES = ('full_tasks', 'navigation_demo', 'qualification')
CAMERA_PROFILES = {
    # Resolution / rates of the simulated cameras (xacro arguments).
    'default': {'cam_width': '800', 'cam_height': '600', 'down_width': '800', 'down_height': '600',
                'front_rate': '30', 'down_rate': '30', 'back_rate': '20', 'up_rate': '10', 'imu_rate': '200'},
    # Reduced rendering/compute load for software rendering (llvmpipe) validation runs.
    # The down camera keeps 15 Hz: tile-period aliasing analysis requires >= 15 Hz at
    # 0.35 m/s (docs/LOCALIZATION.md). Front 6 Hz still exceeds the 5 Hz detector budget.
    # Front 10 Hz: the green-light order decoder needs >= 2.5 frames per 0.4 s bit.
    'ci': {'cam_width': '400', 'cam_height': '300', 'down_width': '400', 'down_height': '300',
           'front_rate': '10', 'down_rate': '15', 'back_rate': '5', 'up_rate': '2', 'imu_rate': '100'},
}

ARGUMENTS = {
    'seed': ('random', 'layout seed (integer) or random'),
    'profile': ('full_tasks', 'full_tasks | navigation_demo | qualification'),
    'autostart': ('true', 'start the mission automatically (else call /mission/start)'),
    'headless': ('false', 'run Gazebo server only with headless rendering'),
    'rviz': ('true', 'start RViz (ignored when headless)'),
    'detector_windows': ('true', 'open front, rear and down detection previews (ignored when headless)'),
    'show_window': ('false', 'OpenCV debug windows of the localizer (ignored when headless)'),
    'graphics': ('auto', 'auto (software in WSL) | software (Mesa llvmpipe) | native'),
    'evaluate': ('true', 'write the referee/evaluation results file (the referee always runs)'),
    'camera_profile': ('default', 'default (800x600, 30/30/20/10 Hz) | ci (400x300, 6/15/3/2 Hz, no shadows, IMU 100 Hz)'),
    'bridge': ('ros_gz', 'ros_gz (ros_gz_bridge parameter_bridge) | python (gz-transport python bridge)'),
    'odometry': ('sonar_vo', 'sonar_vo | openvins'),
    'flare_order': ('', 'hidden order held by the simulated team/referee, e.g. R-B-Y; empty = random'),
    'comms_mode': ('auto', 'auto (team transmits after Navigation) | manual (ros2 run auv_autonomy send_flare_order R-B-Y)'),
    'comms_link': ('light', 'light (team green lamp, ON = 1 / OFF = 0, camera receiver) | acoustic (v3 modem model)'),
    'team_delay': ('10.0', 'seconds between the navigation event and the first lamp frame (team reaction)'),
    'listen_time': ('', 'seconds the vehicle waits for the lamp at each listening point (default 30, 120 with comms_mode:=manual)'),
    'task_order': ('drums_first', 'drums_first | flares_first (order after the gate)'),
    'front_tilt': ('0.0', 'front camera tilt on the SG90 holder [rad], + = down'),
    'acoustic_multipath': ('true', 'image-source multipath in the acoustic simulator'),
    'acoustic_interference_hz': ('0', 'continuous interferer frequency (0 = off)'),
    'acoustic_interference_level': ('0', 'interferer amplitude relative to the direct path'),
    'acoustic_dropout': ('0.05', 'probability that a ping is missed'),
    'sonar_dropout': ('0', 'probability that an obstacle-sonar scan is missed'),
    'fault_camera': ('', 'camera for fault injection: front | down | back | up (empty = none)'),
    'fault_drop': ('0', 'random frame drop probability'),
    'fault_delay': ('0', 'added frame transport delay [s]'),
    'fault_outage_start': ('-1', 'outage start [s after first frame], -1 = none'),
    'fault_outage_duration': ('0', 'outage duration [s]'),
    'floor_texture': ('original', 'original | plain (low-texture stress test only)'),
    'fault_gripper': ('false', 'stress test: no grasp engagement after the first release (re-grasp failure path)'),
    'light_scale': ('1.0', 'scene light scale (lighting stress test only)'),
    'extra_obstacle': ('false', 'stress test: unmapped grey column (no detector class) on the gate-to-mat route'),
    'water': ('pool', 'camera water/light model: pool (nominal, randomized per seed) | turbid | dim | clear (Gazebo render unchanged)'),
    'imu_model': ('ahrs', 'IMU errors: ahrs (consumer AHRS heading drift, randomized per seed) | poor | perfect'),
    'start_yaw_error_deg': ('3', 'hand-placement heading error in the start zone, uniform +- this value'),
    'obstacle_sonar': ('true', 'scanning obstacle sonar fitted (false = low-cost suite: cameras + priors only)'),
    'bottom_ranging': ('sonar', 'floor plane from bottom-looking sonars (sonar) or depth + surveyed pool profile (prior)'),
    'mission': ('true', 'run the mission planner (false: module tests drive the vehicle, e.g. scripted_motion)'),
    'run_dir': ('', 'directory for scenario/world/results (default ~/.ros/sauvc_runs/<time>_seed<seed>)'),
    'results_file': ('', 'evaluation JSON (default <run_dir>/results.json)'),
    'gz_verbose': ('2', 'Gazebo verbosity 0..4'),
    'detector_rate': ('', 'camera frames processed per simulated second (default: 5 with camera_profile:=ci)'),
    'colour_method': ('water_contrast', 'colour after YOLO: water_contrast (fitted model) | hue_ranges (v3.1 hue votes)'),
    'recover_blue_flares': ('true', 'confirm blue flare proposals from a white-balanced pass in simulated water'),
    'colour_model': ('', 'colour model JSON (default: the shipped object_detection/config/colour_model.json, '
                         'colour_model_no_water.json with water:=clear)'),
}


def _truth(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _drop_opencv_qt_environment():
    """The pip opencv-python wheel sets QT_QPA_PLATFORM_PLUGIN_PATH / QT_QPA_FONTDIR to its own
    bundled Qt when imported. Child processes (Gazebo GUI, RViz) built against the system Qt then
    abort ("Could not load the Qt platform plugin xcb ... cv2/qt/plugins"). Remove such values
    before any process is started."""
    for key in ('QT_QPA_PLATFORM_PLUGIN_PATH', 'QT_QPA_FONTDIR', 'QT_PLUGIN_PATH'):
        if 'cv2' in os.environ.get(key, ''):
            del os.environ[key]


def configure(context):
    from auv_autonomy.scenario import generate_layout, write_world
    from auv_autonomy.environment import apply_environment
    _drop_opencv_qt_environment()
    value = lambda key: LaunchConfiguration(key).perform(context)
    from auv_autonomy import pool
    share = Path(get_package_share_directory('auv_autonomy'))
    sim = Path(get_package_share_directory('auv_planar_sim'))
    body_mesh = Path(get_package_share_directory('xyz_octagon_1_line_assembly')) / 'meshes/sim/octagon_body.dae'
    if not body_mesh.is_file():
        raise FileNotFoundError(f'XYZ Octagon body mesh missing at {body_mesh}. Build the workspace '
                                '(scripts/build_octagon_sim_mesh.py regenerates it from the CAD export).')
    if not (sim / 'models/sauvc_pool_2027/model.sdf').is_file():
        raise FileNotFoundError('Competition pool model missing (scripts/generate_pool_model.py), rebuild the workspace.')
    plugin_dir = Path(get_package_prefix('auv_gz_plugins')) / 'lib' / 'auv_gz_plugins'

    profile = value('profile')
    if profile not in PROFILES:
        raise ValueError('profile must be one of %s' % (PROFILES,))
    camera_profile = value('camera_profile')
    if camera_profile not in CAMERA_PROFILES:
        raise ValueError('camera_profile must be default or ci')
    headless = _truth(value('headless'))
    rviz = _truth(value('rviz')) and not headless
    detector_windows = _truth(value('detector_windows')) and not headless
    graphics = value('graphics')
    if graphics not in ('auto', 'software', 'native'):
        raise ValueError('graphics must be auto, software or native')
    wsl = 'microsoft' in release().lower() or bool(os.environ.get('WSL_DISTRO_NAME'))
    software = graphics == 'software' or (graphics == 'auto' and wsl)
    graphics_env = {'LIBGL_ALWAYS_SOFTWARE': 'true', 'GALLIUM_DRIVER': 'llvmpipe'} if software else {}
    qualification = profile == 'qualification'

    layout = generate_layout(value('seed'), 'qualification' if qualification else 'full',
                             flare_order=value('flare_order') or None, extra_obstacle=_truth(value('extra_obstacle')))
    apply_environment(layout, water=value('water'), imu=value('imu_model'),
                      start_yaw_error_deg=float(value('start_yaw_error_deg')))
    water = layout['environment']['water'] is not None
    imu_errors = layout['environment']['imu'] is not None
    run_dir = Path(value('run_dir') or os.path.expanduser(
        '~/.ros/sauvc_runs/%s_seed%d' % (datetime.datetime.now().strftime('%Y%m%d_%H%M%S'), layout['seed'])))
    run_dir.mkdir(parents=True, exist_ok=True)
    scenario = run_dir / 'scenario.json'          # PRIVATE simulation truth
    scenario.write_text(json.dumps(layout, indent=2))
    results = value('results_file') or str(run_dir / 'results.json')

    mappings = dict(CAMERA_PROFILES[camera_profile], body_mesh=str(body_mesh),
                    render_winch_rope=str(not headless).lower(), front_tilt=value('front_tilt'))
    if _truth(value('fault_gripper')):
        mappings['grip_fault_no_reengage'] = 'true'
    description = xacro.process_file(str(sim / 'urdf/auv_octagon.urdf.xacro'), mappings=mappings).toxml()
    robot = ET.fromstring(description)
    body = robot.find("./link[@name='base_link']/visual/geometry/mesh")
    if body is None or body.get('filename') != f'file://{body_mesh}':
        raise RuntimeError('The installed robot does not select the XYZ Octagon body mesh. Rebuild this workspace.')
    mount_parameters = {}
    for name in ('front', 'down', 'back', 'up'):
        joint = 'camera_joint' if name == 'front' else name + '_camera_joint'
        origin = robot.find("./joint[@name='%s']/origin" % joint)
        mount_parameters[name + '_mount'] = [float(axis) for axis in origin.attrib['xyz'].split()]
    (run_dir / 'robot.urdf').write_text(description)
    conversion = subprocess.run(['gz', 'sdf', '-p', str(run_dir / 'robot.urdf')], capture_output=True, text=True)
    if conversion.returncode != 0 or '<model' not in conversion.stdout:
        raise RuntimeError('URDF -> SDF conversion failed (gz sdf -p): ' + conversion.stderr[-2000:])
    (run_dir / 'robot.sdf').write_text(conversion.stdout)
    world = run_dir / 'world.sdf'
    write_world(sim / 'worlds/sauvc_2027.world', sim / 'models', world, layout, robot_sdf=conversion.stdout,
                camera_profile=camera_profile, floor_texture=value('floor_texture'),
                light_scale=float(value('light_scale')))
    print(f'[sauvc] robot=XYZ Octagon mesh={body_mesh.name} pool=SAUVC 2027 (rulebook {pool.RULEBOOK_VERSION}) '
          f'profile={profile} seed={layout["seed"]} run_dir={run_dir}')
    # Arena priors in the vehicle's start frame from the VENUE (published layout measured on
    # site), never from the randomized props: the same values autonomy.yaml holds for the
    # nominal starting zone.
    spawn_xy, nominal_yaw = layout['spawn'][:2], float(layout.get('nominal_yaw', 0.))
    priors = pool.start_frame_priors(spawn_xy, nominal_yaw)
    floor_axis, floor_s, floor_d = pool.floor_profile_start_frame(spawn_xy, nominal_yaw)
    arena = {k: v for k, v in priors.items() if k.startswith('arena_') or k == 'pool_bounds'}
    arena.pop('arena_orange_zone_x', None)
    comms_link = value('comms_link')
    if comms_link not in ('light', 'acoustic'):
        raise ValueError('comms_link must be light or acoustic')

    fault_camera = value('fault_camera').strip()
    if fault_camera and fault_camera not in ('front', 'down', 'back', 'up'):
        raise ValueError('fault_camera must be front, down, back or up')
    bridge_entries = yaml.safe_load((share / 'config/bridge.yaml').read_text())
    # Simulated sensor chain (simulation only):
    #   Gazebo image -> [water_effects] -> [sensor_fault_injector] -> /<camera>_camera/image_raw
    #   Gazebo IMU   -> [imu_error_model] -> /imu/data
    cameras = ('front', 'down', 'back', 'up')
    # The camera chain runs through water_effects when the water model is on, and also in
    # clear water for the full task run: the team's green lamp is drawn there.
    lamp = profile == 'full_tasks' and comms_link == 'light'
    chain = water or lamp
    for entry in bridge_entries:
        for camera in cameras:
            if entry['ros_topic_name'] == '/%s_camera/image_raw' % camera:
                if chain:
                    entry['ros_topic_name'] = '/%s_camera/image_render' % camera
                elif camera == fault_camera:
                    entry['ros_topic_name'] += '_src'
        if imu_errors and entry['ros_topic_name'] == '/imu/data':
            entry['ros_topic_name'] = '/imu/data_sim'
    bridge_file = run_dir / 'bridge.yaml'
    bridge_file.write_text(yaml.safe_dump(bridge_entries, sort_keys=False))

    resource_path = os.pathsep.join(p for p in [str(sim / 'models'), str(sim.parent),
                                                os.environ.get('GZ_SIM_RESOURCE_PATH', '')] if p)
    plugin_path = os.pathsep.join(p for p in [str(plugin_dir), os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')] if p)
    gz_command = ['gz', 'sim', '-r', '-v', value('gz_verbose')]
    if headless:
        gz_command += ['-s', '--headless-rendering']
    gz_command.append(str(world))
    actions = [ExecuteProcess(cmd=gz_command, output='screen', name='gazebo',
                              additional_env={'GZ_SIM_RESOURCE_PATH': resource_path,
                                              'GZ_SIM_SYSTEM_PLUGIN_PATH': plugin_path, **graphics_env},
                              on_exit=[Shutdown(reason='Gazebo exited')])]

    if value('bridge') == 'ros_gz':
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
                            parameters=[{'config_file': str(bridge_file)}], output='screen'))
    elif value('bridge') == 'python':
        actions.append(Node(package='auv_autonomy', executable='gz_py_bridge', name='gz_py_bridge',
                            parameters=[{'config_file': str(bridge_file)}], output='screen'))
    else:
        raise ValueError('bridge must be ros_gz or python')

    sim_time = {'use_sim_time': True}
    camera_params = [str(share / 'config/cameras.yaml'), mount_parameters, sim_time]
    obstacle_sonar = _truth(value('obstacle_sonar'))
    bottom_ranging = value('bottom_ranging')
    if bottom_ranging not in ('sonar', 'prior'):
        raise ValueError('bottom_ranging must be sonar or prior')
    rate = value('detector_rate') or ('5.0' if camera_profile == 'ci' else '')
    detector_rate = {'detector_total_rate': float(rate)} if rate else {}
    colour = {'colour_method': value('colour_method')}
    if value('colour_model'):
        colour['colour_model'] = value('colour_model')
    elif not water:
        # water:=clear shows the bare Gazebo render (no water veil, which a real camera always
        # sees); the default model was fitted on water views only, this one on views with and
        # without water (docs/VALIDATION.md 4.4).
        colour['colour_model'] = str(Path(get_package_share_directory('object_detection')) /
                                     'config/colour_model_no_water.json')
    detector_rate.update(colour)
    detector_rate['recover_blue_flares'] = (
        water and colour['colour_method'] == 'water_contrast' and _truth(value('recover_blue_flares')))
    if camera_profile == 'ci':
        detector_rate['cpu_threads'] = 1      # leave CPU for rendering/estimation on small machines
    params = [str(share / 'config/autonomy.yaml'), str(share / 'config/acoustics.yaml'), *camera_params]
    # Nodes that may be restarted after a crash without corrupting the mission: perception,
    # mapping, acoustics, manipulator supervision, motion control and the simulated
    # sensors. NOT restarted: the planner (mission state; it has its own fail-safe for
    # mission-logic exceptions), the odometry (frame continuity) and the referee.
    restartable = {'three_camera_detector', 'metric_localizer', 'acoustic_estimator', 'task_perception',
                   'manipulator_supervisor', 'autonomy_controller', 'comms_receiver', 'simulated_sensors',
                   'water_effects', 'imu_error_model', 'sim_topside_modem', 'sensor_fault_injector',
                   'floor_plane_prior', 'green_light_receiver', 'sim_topside_light'}
    single_thread = {'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1'}
    node = lambda executable, extra=None, base=None, name=None: Node(
        package='auv_autonomy', executable=executable, output='screen', name=name,
        respawn=executable in restartable, respawn_delay=2.0,
        additional_env=single_thread if executable in ('water_effects', 'imu_error_model') else None,
        parameters=(params if base is None else base) + ([extra] if extra else []))

    actions += [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description}, sim_time]),
        # ── simulation-only processes (truth consumers) ──
        node('simulated_sensors', {
            'scenario_file': str(scenario), 'acoustic_multipath': _truth(value('acoustic_multipath')),
            'acoustic_interference_hz': float(value('acoustic_interference_hz')),
            'acoustic_interference_level': float(value('acoustic_interference_level')),
            'acoustic_dropout': float(value('acoustic_dropout')), 'sonar_dropout': float(value('sonar_dropout')),
            'obstacle_sonar': obstacle_sonar, 'bottom_ranging': bottom_ranging == 'sonar'},
            base=camera_params),
        node('evaluate_autonomy', {'scenario_file': str(scenario),
                                   'results_file': results if _truth(value('evaluate')) else ''}, base=[sim_time]),
        # ── vehicle software (identical executables on hardware) ──
        node('three_camera_detector', dict({'show_window': False}, **detector_rate)),
        node('metric_localizer', {'show_window': _truth(value('show_window')) and not headless,
                                  'gate_profile': 'qualification' if qualification else 'navigation'}),
        node('autonomy_controller'),
        node('manipulator_supervisor', {'magnetic_gripper': True, 'gripper_fingers': False}),
    ]
    if _truth(value('mission')):
        actions.append(node('autonomy_planner', dict(arena, **{
            'autostart': _truth(value('autostart')), 'profile': profile, 'magnetic_gripper': True,
            'gripper_fingers': False, 'require_obstacle_sonar': obstacle_sonar,
            'arena_task_order': value('task_order'),
            # comms_mode:=manual - YOU switch the lamp (ros2 run auv_autonomy send_flare_order R-B-Y):
            # the vehicle waits up to 2 x listen_time at its listening points before the flares
            'arena_listen_time': float(value('listen_time')) if value('listen_time') else
            (120. if value('comms_mode') == 'manual' else 30.),
            # a floor PRIOR does not measure inside a drum
            'arena_altitude_measures_drum_floor': bottom_ranging == 'sonar'})))
    if not qualification:
        actions += [node('acoustic_estimator', {k: arena[k] for k in ('arena_target_zone_xy',)}),
                    node('task_perception', dict(colour, magnetic_gripper=True))]
    if profile == 'full_tasks':
        if comms_link == 'light':
            actions += [
                node('sim_topside_light', {'scenario_file': str(scenario), 'mode': value('comms_mode'),
                                           'team_delay': float(value('team_delay'))}, base=[sim_time]),
                node('green_light_receiver', {'arena_topside_xy': arena['arena_topside_xy']})]
        else:
            actions.append(node('sim_topside_modem', {'scenario_file': str(scenario), 'mode': value('comms_mode'),
                                                      'seed': int(layout['seed'])}, base=[sim_time]))
        actions.append(node('comms_receiver', base=[sim_time]))
    if bottom_ranging == 'prior':
        # Vehicle-side floor model: the competition pool's depth profile "surveyed" along the
        # pool length (odometry frame: origin at the spawn point, pool-aligned axes).
        actions.append(node('floor_plane_prior', {'floor_profile_axis': floor_axis, 'floor_profile_x': floor_s,
                                                  'floor_profile_depth': floor_d}))
    if chain:
        for camera in cameras:
            actions.append(node('water_effects', {
                'scenario_file': str(scenario), 'camera': camera,
                'output_topic': '/%s_camera/image_raw%s' % (camera, '_src' if camera == fault_camera else '')},
                base=camera_params, name='water_effects_' + camera))
    if imu_errors:
        actions.append(node('imu_error_model', {'scenario_file': str(scenario)}, base=[sim_time]))
    if fault_camera:
        actions.append(node('sensor_fault_injector', {
            'camera': fault_camera, 'drop_probability': float(value('fault_drop')), 'delay': float(value('fault_delay')),
            'outage_start': float(value('fault_outage_start')), 'outage_duration': float(value('fault_outage_duration')),
            'seed': int(layout['seed'])}, base=[sim_time]))

    odometry = value('odometry')
    if odometry == 'sonar_vo':
        actions.append(node('visual_estimator', {'magnetic_gripper': True}))
    elif odometry == 'openvins':
        actions += [
            Node(package='ov_msckf', executable='run_subscribe_msckf', namespace='ov_msckf', output='screen',
                 parameters=[{'config_path': str(share / 'config/openvins_sim/estimator_config.yaml')}, sim_time]),
            node('openvins_adapter')]
    else:
        raise ValueError('odometry must be sonar_vo or openvins')

    if rviz or detector_windows:
        actions.append(Node(package='auv_autonomy', executable='detection_viewer', output='screen',
                            arguments=['--window'] if detector_windows else [], additional_env=graphics_env))
    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(share / 'rviz/autonomy.rviz')], parameters=[sim_time],
                            additional_env=graphics_env))
    _drop_opencv_qt_environment()      # again: nothing imported above may leave OpenCV's Qt path behind
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(key, default_value=default, description=text)
         for key, (default, text) in ARGUMENTS.items()] + [OpaqueFunction(function=configure)])
