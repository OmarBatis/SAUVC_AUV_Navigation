#!/usr/bin/env python3
"""Record a rendered down-camera sequence for the offline VO test bench (SIMULATION ONLY).

Generates a randomized task world with the advanced robot embedded, starts a
headless Gazebo server for it (no autonomy stack), drives the robot through a
scripted, acceleration-limited body-velocity profile directly on the Gazebo
VelocityControl topic, and stores PNG frames plus IMU and ground-truth CSV logs.
Truth is stored for the offline evaluation only (scripts/vo_bench.py).

  source install/setup.bash
  python3 scripts/record_vo_sequence.py --seed 15 --out ~/vo_seq15
  python3 scripts/vo_bench.py ~/vo_seq15 --variants all --out ~/vo_seq15/bench.json

Options: --floor plain (untextured floor), --camera-profile ci|default,
--down-rate 15 (Hz), --profile standard (segment list below).
Needs the gz-transport13 / gz-msgs10 Python bindings and a built auv_gz_plugins.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
SIM = ROOT / 'src/simple_auv_simulation'
# XYZ Octagon simulation body (scripts/build_octagon_sim_mesh.py).
OCTAGON_MESH = str(ROOT / 'src/xyz_octagon_1_line_assembly/meshes/sim/octagon_body.dae')

SEGMENTS = {
    'standard': [  # (duration s, vx, vy, vz, wz, label) body frame
        (3, 0, 0, 0, 0, 'hold'), (8, .30, 0, 0, 0, 'forward'), (3, 0, 0, 0, 0, 'stop'),
        (5, 0, .20, 0, 0, 'sway_left'), (5, 0, 0, 0, .30, 'turn_in_place'), (6, .25, 0, 0, .15, 'arc'),
        (5, -.20, 0, 0, 0, 'reverse'), (3, 0, 0, -.08, 0, 'descend'), (5, .20, -.15, 0, 0, 'diagonal'),
        (4, .35, 0, 0, 0, 'fast_forward'), (3, 0, 0, 0, 0, 'stop')],
}


def make_world(args, out):
    import xacro
    from auv_autonomy.scenario import generate_layout, write_world
    layout = generate_layout(int(args.seed), 'full')
    (out / 'scenario.json').write_text(json.dumps(layout, indent=2))
    width, height = ('400', '300') if args.camera_profile == 'ci' else ('800', '600')
    urdf = xacro.process_file(str(SIM / 'urdf/auv_octagon.urdf.xacro'), mappings={
        'body_mesh': OCTAGON_MESH, 'cam_width': width, 'cam_height': height, 'down_width': width, 'down_height': height,
        'front_rate': '5', 'down_rate': str(args.down_rate), 'back_rate': '2', 'up_rate': '2'}).toxml()
    (out / 'robot.urdf').write_text(urdf)
    sdf = subprocess.run(['gz', 'sdf', '-p', str(out / 'robot.urdf')], capture_output=True, text=True, check=True).stdout
    (out / 'robot.sdf').write_text(sdf)
    write_world(SIM / 'worlds/sauvc_2027.world', SIM / 'models', out / 'world.sdf', layout, robot_sdf=sdf,
                camera_profile=args.camera_profile, floor_texture=args.floor)
    return out / 'world.sdf'


def plugin_dir():
    try:
        from ament_index_python.packages import get_package_prefix
        return str(Path(get_package_prefix('auv_gz_plugins')) / 'lib/auv_gz_plugins')
    except Exception:  # noqa: BLE001 - fall back to the workspace layout
        return str(ROOT / 'install/auv_gz_plugins/lib/auv_gz_plugins')


def record(out, profile, partition):
    os.environ['GZ_PARTITION'] = partition
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.twist_pb2 import Twist
    (out / 'frames').mkdir(exist_ok=True)
    base = '/world/simulation/model/auv/link/base_link/sensor/'
    lock, clock = threading.Lock(), [0.]
    frames, imus, truths = [], [], []

    def on_image(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        with lock:
            index = len(frames)
            frames.append(t)
        cv2.imwrite(str(out / 'frames' / ('%05d.png' % index)), cv2.cvtColor(arr[:, :, :3], cv2.COLOR_RGB2BGR))

    def on_imu(msg):
        q = msg.orientation
        with lock:
            imus.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, q.x, q.y, q.z, q.w, msg.angular_velocity.z))

    def on_truth(msg):
        p, q = msg.pose.position, msg.pose.orientation
        with lock:
            truths.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    node = Node()
    node.subscribe(Image, base + 'down_camera/image', on_image)
    node.subscribe(IMU, base + 'imu_sensor/imu', on_imu)
    node.subscribe(Odometry, '/model/auv/odometry', on_truth)
    node.subscribe(Clock, '/clock', lambda m: clock.__setitem__(0, m.sim.sec + m.sim.nsec * 1e-9))
    cmd = node.advertise('/model/auv/cmd_vel', Twist)
    t0 = time.time()
    while (not truths or not frames) and time.time() - t0 < 180:
        time.sleep(.1)
    if not frames:
        raise SystemExit('no camera frames received (is the Gazebo server running with rendering?)')
    start, acc, schedule = clock[0], clock[0], []
    for seg in SEGMENTS[profile]:
        schedule.append((acc, acc + seg[0]) + seg[1:])
        acc += seg[0]
    ramped, limits, last = np.zeros(4), np.array([.25, .25, .20, .50]), clock[0]
    while clock[0] < acc + 2. and time.time() - t0 < 7200:
        now = clock[0]
        dt, last = max(0., min(.1, now - last)), now
        seg = next((s for s in schedule if s[0] <= now < s[1]), None)
        desired = np.array(seg[2:6], float) if seg else np.zeros(4)
        lin = desired[:2] - ramped[:2]
        norm = np.linalg.norm(lin)
        if norm > 1e-9:
            ramped[:2] += lin * min(1., limits[0] * dt / norm)      # same vector limit as the controller
        ramped[2:] += np.clip(desired[2:] - ramped[2:], -limits[2:] * dt, limits[2:] * dt)
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z, m.angular.z = map(float, ramped)
        cmd.publish(m)
        time.sleep(.01)
    cmd.publish(Twist())
    time.sleep(.5)
    with lock:
        with open(out / 'frames.csv', 'w') as f:
            csv.writer(f).writerows([(i, t) for i, t in enumerate(frames)])
        with open(out / 'imu.csv', 'w') as f:
            csv.writer(f).writerows(imus)
        with open(out / 'truth.csv', 'w') as f:
            csv.writer(f).writerows(truths)
    (out / 'segments.json').write_text(json.dumps({'segments': [(s[0], s[1], s[-1]) for s in schedule], 'profile': profile}))
    print('frames', len(frames), 'imu', len(imus), 'truth', len(truths), 'sim span', round(acc - start, 1),
          'wall', round(time.time() - t0, 1))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--seed', default='15')
    parser.add_argument('--out', required=True)
    parser.add_argument('--profile', default='standard', choices=sorted(SEGMENTS))
    parser.add_argument('--camera-profile', default='ci', choices=['ci', 'default'])
    parser.add_argument('--down-rate', default='15')
    parser.add_argument('--floor', default='original', choices=['original', 'plain'])
    args = parser.parse_args()
    out = Path(args.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    world = make_world(args, out)
    partition = 'vo_seq_%d' % os.getpid()
    env = dict(os.environ, GZ_PARTITION=partition, GZ_SIM_RESOURCE_PATH=str(SIM / 'models') + os.pathsep +
               os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
               GZ_SIM_SYSTEM_PLUGIN_PATH=plugin_dir() + os.pathsep + os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''))
    with open(out / 'gz.log', 'w') as log:
        server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', '-v', '2', str(world)],
                                  stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    try:
        time.sleep(8.)
        record(out, args.profile, partition)
    finally:
        try:
            os.killpg(server.pid, 2)
            server.wait(timeout=10)
        except Exception:  # noqa: BLE001
            os.killpg(server.pid, 9)


if __name__ == '__main__':
    main()
