#!/usr/bin/env python3
"""Structural checks that do not require a ROS installation.

* every Python file parses; package.xml / YAML / shell syntax
* XYZ Octagon: camera, hydrophone and winch transforms in the expanded simulation xacro match
  the code's constants (vehicle.py, acoustics.py, cameras.yaml, acoustics.yaml)
* the green-lamp frame of the top-side firmware equals optical_comms (orders, bit period)
* simulator truth isolation: /ground_truth, /sim/* topics, the private scenario
  file and the pinger identity appear ONLY in the simulation-only modules
* the advanced simulation launch starts exactly one mission coordinator and one
  motion controller, none of the original controller/FSM processes, and the
  hardware launch starts no simulation-only process
"""
import ast
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy.acoustics import HYDROPHONES, SOUND_SPEED  # noqa: E402
from auv_autonomy.geometry import FRONT_OPTICAL, DOWN_OPTICAL, UP_OPTICAL, yaw_matrix  # noqa: E402
from auv_autonomy import vehicle, optical_comms  # noqa: E402

PACKAGE = ROOT / 'src/auv_autonomy'
MODULES = PACKAGE / 'auv_autonomy'
# Simulation-only modules: may read truth (never launched by hardware.launch.py).
SIM_ONLY = {'sim_sensors.py', 'evaluation_node.py', 'sim_topside_modem.py', 'sensor_fault_injector.py', 'scenario.py',
            'gz_py_bridge.py', 'underwater_optics.py', 'water_profiles.py', 'water_effects_node.py', 'ahrs_model.py', 'imu_error_model.py',
            'environment.py', 'pool.py', 'sim_topside_light.py'}
SIM_EXECUTABLES = {'simulated_sensors', 'evaluate_autonomy', 'sim_topside_modem', 'sensor_fault_injector', 'gz_py_bridge',
                   'water_effects', 'imu_error_model', 'sim_topside_light'}
OCTAGON_XACRO = ROOT / 'src/simple_auv_simulation/urdf/auv_octagon.urdf.xacro'
LAMP_FIRMWARE = ROOT / 'firmware/topside_green_light/topside_green_light.ino'
HARDWARE_PACKAGE = ROOT / 'src/auv_hardware/auv_hardware'
ROBOT_LAUNCH = ROOT / 'src/auv_bringup/launch/robot.launch.py'
TRUTH_PATTERNS = [r"['\"]/ground_truth['\"]", r"['\"]/sim/", r"scenario_file", r"pinger_drum", r"pinger_position",
                  r"from \.scenario import", r"import scenario", r"/model/auv/odometry"]


def rpy(text):
    r, p, y = map(float, text.split())
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    return yaw_matrix(y) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])


def expand_xacro(path):
    """The simulation robot is a xacro (macros, arguments): expand it like the launch file does
    (pip install xacro works without ROS). The mesh path is irrelevant for the checks."""
    try:
        import xacro
    except ImportError:
        raise SystemExit('check_autonomy: needs the xacro module (pip install xacro, or source ROS 2)')
    document = xacro.process_file(str(path), mappings={'body_mesh': '/dev/null'})
    return ET.fromstring(document.toxml())


def executables(launch_text):
    return re.findall(r"node\('([a-z_]+)'", launch_text) + re.findall(r"executable='([A-Za-z0-9_.]+)'", launch_text)


def main():
    python_files = 0
    for path in list(PACKAGE.rglob('*.py')) + list((ROOT / 'scripts').glob('*.py')) + list((ROOT / 'tests_autonomy').glob('*.py')) + \
            list((ROOT / 'src/auv_hardware').rglob('*.py')) + list((ROOT / 'src/auv_bringup').rglob('*.py')):
        ast.parse(path.read_text(), filename=str(path))
        python_files += 1
    for path in ROOT.glob('src/*/package.xml'):
        ET.parse(path)
    for path in (ROOT / 'scripts').glob('*.sh'):
        subprocess.run(['bash', '-n', str(path)], check=True)
    for path in (PACKAGE / 'config').glob('*.yaml'):
        yaml.safe_load(path.read_text())

    robot = expand_xacro(OCTAGON_XACRO)
    joints = {j.get('name'): j for j in robot.findall('joint')}
    xyz = lambda joint: np.array([float(v) for v in joints[joint].find('origin').get('xyz').split()])
    camera_config = yaml.safe_load((PACKAGE / 'config/cameras.yaml').read_text())['/**']['ros__parameters']
    cameras = [('front', FRONT_OPTICAL), ('down', DOWN_OPTICAL),
               ('back', yaw_matrix(np.pi) @ FRONT_OPTICAL), ('up', UP_OPTICAL)]
    bridge = yaml.safe_load((PACKAGE / 'config/bridge.yaml').read_text())
    bridge_topics = {item['ros_topic_name'] for item in bridge}
    rviz = yaml.safe_load((PACKAGE / 'rviz/autonomy.rviz').read_text())
    camera_displays = {item['Topic']['Value'] for item in rviz['Visualization Manager']['Displays']
                       if item['Class'] == 'rviz_default_plugins/Image' and item['Enabled']}
    assert camera_displays == {'/perception/detection_image/' + name for name in ('front', 'back', 'down')}
    for name, rotation in cameras:
        physical = 'camera_joint' if name == 'front' else name + '_camera_joint'
        optical = 'camera_optical_joint' if name == 'front' else name + '_camera_optical_joint'
        actual = rpy(joints[physical].find('origin').get('rpy')) @ rpy(joints[optical].find('origin').get('rpy'))
        np.testing.assert_allclose(actual, rotation, atol=1e-6, err_msg=name)
        image_topic = '/' + name + '_camera/image_raw'
        assert image_topic in bridge_topics
        assert '/' + name + '_camera/camera_info' in bridge_topics
        mount = getattr(vehicle, name.upper() + '_CAMERA_MOUNT')
        np.testing.assert_allclose(xyz(physical), mount, atol=1e-6, err_msg=name + ' mount (xacro vs vehicle.py)')
        np.testing.assert_allclose(camera_config[name + '_mount'], mount, atol=1e-6, err_msg=name + ' (cameras.yaml)')
        np.testing.assert_allclose(np.reshape(camera_config[name + '_rotation'], (3, 3)), rotation, atol=1e-6)
    assert '/claw/magnet_cmd' in bridge_topics
    # Two piezo hydrophones: same positions in the robot, the code and the vehicle config.
    acoustic_config = yaml.safe_load((PACKAGE / 'config/acoustics.yaml').read_text())
    acoustic_params = next(iter(acoustic_config.values()))['ros__parameters']
    configured = np.reshape(acoustic_params['hydrophone_positions'], (-1, 3))
    assert len(HYDROPHONES) == 2 and configured.shape == (2, 3)
    for i, position in enumerate(HYDROPHONES):
        np.testing.assert_allclose(xyz('hydrophone_joint_' + str(i)), position)
        np.testing.assert_allclose(configured[i], position)
    # The 0.42 m baseline is many wavelengths long (lambda = 33 mm at 45 kHz): the bearing is a
    # leading-edge TIME difference (cone), never a carrier phase difference; the time
    # difference must stay far inside one ping (4 ms) and the capture window (2 ms after onset).
    baseline = np.linalg.norm(HYDROPHONES[1] - HYDROPHONES[0])
    assert baseline > SOUND_SPEED / 45000. and baseline / SOUND_SPEED < 1e-3
    # Winch: rope exit and travel of the magnet stage.
    np.testing.assert_allclose(xyz('claw_extend'), vehicle.CLAW_AXIS, atol=1e-6)
    upper = float(joints['claw_extend'].find('limit').get('upper'))
    assert upper >= vehicle.CLAW_TRAVEL, (upper, vehicle.CLAW_TRAVEL)
    # Green lamp: the top-side firmware sends exactly the frames the vehicle decodes.
    lamp = LAMP_FIRMWARE.read_text()
    orders = re.search(r'ORDERS\[6\] = \{([^}]*)\}', lamp).group(1)
    assert tuple(re.findall(r'"([RYB]-[RYB]-[RYB])"', orders)) == optical_comms.FLARE_ORDERS, 'lamp order table'
    assert int(re.search(r'BIT_MS = (\d+)', lamp).group(1)) == int(round(optical_comms.BIT_PERIOD * 1000))
    pre = re.search(r'pre\[5\] = \{([^}]*)\}', lamp).group(1)
    assert tuple(int(v) for v in pre.split(',')) == optical_comms.PREAMBLE

    # Truth isolation.
    offenders = {}
    for path in sorted(MODULES.glob('*.py')):
        if path.name in SIM_ONLY:
            continue
        text = path.read_text()
        hits = [p for p in TRUTH_PATTERNS if re.search(p, text)]
        if hits:
            offenders[path.name] = hits
    for path in sorted(HARDWARE_PACKAGE.glob('*.py')):
        hits = [p for p in TRUTH_PATTERNS if re.search(p, path.read_text())]
        if hits:
            offenders['auv_hardware/' + path.name] = hits
    assert not offenders, 'truth used outside simulation-only modules: %s' % offenders

    sim_launch = (PACKAGE / 'launch/simulation.launch.py').read_text()
    hw_launch = (PACKAGE / 'launch/hardware.launch.py').read_text()
    sim_exec = executables(sim_launch)
    for name in ('autonomy_planner', 'autonomy_controller'):
        assert sim_exec.count(name) == 1, (name, sim_exec.count(name))
    assert 'auv_6dof_controller.py' not in sim_exec and "package='auv_manager'" not in sim_launch
    hw_exec = executables(hw_launch)
    for name in ('autonomy_planner', 'autonomy_controller'):
        assert hw_exec.count(name) == 1, (name, hw_exec.count(name))
    assert not SIM_EXECUTABLES & set(hw_exec), SIM_EXECUTABLES & set(hw_exec)
    assert 'green_light_receiver' in hw_exec and 'green_light_receiver' in sim_exec
    # Venue geometry (pool.py) reaches the vehicle only as parameters (autonomy.yaml priors).
    importers = [path.name for path in MODULES.glob('*.py') if path.name not in SIM_ONLY and
                 re.search(r'from \.pool import|from \. import pool|import auv_autonomy\.pool|from auv_autonomy import pool',
                           path.read_text())]
    assert not importers, 'vehicle modules import the simulation pool: %s' % importers
    assert 'ground_truth' not in hw_launch and 'scenario' not in hw_launch
    robot_launch = ROBOT_LAUNCH.read_text()
    assert not SIM_EXECUTABLES & set(executables(robot_launch)), 'robot.launch.py starts a simulation process'
    assert 'ground_truth' not in robot_launch and 'scenario' not in robot_launch and 'simulation.launch' not in robot_launch
    print('Structural checks passed: %d Python files; XML/YAML/shell syntax; Octagon camera/hydrophone/winch transforms; '
          'green-lamp frame; truth isolation '
          '(%d vehicle modules + %d auv_hardware modules); one coordinator + one controller in both launch files; no '
          'simulation process in hardware.launch.py or robot.launch.py.'
          % (python_files, len([p for p in MODULES.glob('*.py') if p.name not in SIM_ONLY]),
             len(list(HARDWARE_PACKAGE.glob('*.py')))))


if __name__ == '__main__':
    main()
