#!/usr/bin/env python3
"""labelled camera views for evaluating the colour step after YOLO.

For one layout seed: one headless Gazebo server with the static robot, teleported to many
camera poses facing each task object (all flare colours, drums, gate) at several distances,
headings, depths and image positions. Saves the clean front-camera render (800x600) and, per
image, the pose plus ground-truth boxes of every task object projected into the image.

usage: colour_dataset.py OUT SEED [n_headings]
"""
import json, math, os, subprocess, sys, time
from pathlib import Path
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy.scenario import generate_layout, write_world
from auv_autonomy.geometry import FRONT_OPTICAL
import xacro

SIM = ROOT / 'src/simple_auv_simulation'
# XYZ Octagon simulation body (scripts/build_octagon_sim_mesh.py).
OCTAGON_MESH = str(ROOT / 'src/xyz_octagon_1_line_assembly/meshes/sim/octagon_body.dae')
W, H, HFOV = 800, 600, 1.3962634
FRONT_MOUNT = np.array([.18, 0., 0.])
POOL_X, POOL_Y = (-11.6, 11.6), (-7.2, 7.2)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def object_points(p):
    """3D points outlining a task object (world frame) for its image box."""
    pts = []
    if p['kind'] == 'gate':
        half = p['span'] / 2
        axis = np.array([-math.sin(p['yaw']), math.cos(p['yaw']), 0.])
        base = np.array([p['x'], p['y'], p['z']])
        for s in (-1, 1):
            for z in np.linspace(0., p['height'], 7):
                for dx in (-.05, .05):
                    pts.append(base + s * half * axis + [dx, 0., z])
        return np.array(pts)
    r = p['radius']
    top = p['height'] + (.05 if p['kind'] in ('red_flare', 'yellow_flare', 'blue_flare') else 0.)
    for z in np.linspace(0., top, 9):
        for a in np.linspace(0., 2 * math.pi, 16, endpoint=False):
            pts.append([p['x'] + max(r, .02) * math.cos(a), p['y'] + max(r, .02) * math.sin(a), p['z'] + z])
    return np.array(pts)


def project(points, base_xyz, yaw, w=W, h=H):
    r_wb = rot_z(yaw)
    r_wc = r_wb @ FRONT_OPTICAL
    origin = np.asarray(base_xyz) + r_wb @ FRONT_MOUNT
    cam = (points - origin) @ r_wc               # camera (optical) frame coordinates
    if (cam[:, 2] < .15).any():
        return None, None
    f = w / 2 / math.tan(HFOV / 2)
    u = f * cam[:, 0] / cam[:, 2] + w / 2
    v = f * cam[:, 1] / cam[:, 2] + h / 2
    box = [float(u.min()), float(v.min()), float(u.max()), float(v.max())]
    return box, float(np.median(cam[:, 2]))


def inside_fraction(box, w=W, h=H):
    x0, y0, x1, y1 = box
    area = max(1e-6, (x1 - x0) * (y1 - y0))
    ix = max(0., min(x1, w) - max(x0, 0.))
    iy = max(0., min(y1, h) - max(y0, 0.))
    return ix * iy / area


def candidate_poses(layout, rng, n_headings):
    props = [p for p in layout['props'] if p['kind'] != 'surfacing_square']
    centres = {p['name']: np.array(p['center']) for p in props}
    poses = []
    for target in props:
        if target['kind'] == 'gate':
            distances = [2., 3., 4., 6., 8., 10.]
        elif target['kind'].endswith('drum'):
            distances = [1.5, 2., 3., 4., 5., 6., 8.]
        else:
            distances = [1., 1.5, 2., 2.5, 3., 4., 5., 6., 8.]
        headings = rng.uniform(-math.pi, math.pi, n_headings)
        for heading in headings:
            for d in distances:
                for offset in (0., rng.uniform(-.45, .45)):
                    centre = centres[target['name']]
                    cam = centre[:2] - d * np.array([math.cos(heading), math.sin(heading)])
                    if not (POOL_X[0] < cam[0] < POOL_X[1] and POOL_Y[0] < cam[1] < POOL_Y[1]):
                        continue
                    if any(np.linalg.norm(cam - centres[q['name']][:2]) < .7 for q in props if q is not target):
                        continue
                    depth = float(rng.uniform(.45, 1.2))
                    yaw = heading - offset
                    base = np.array([cam[0], cam[1], -depth]) - rot_z(yaw) @ FRONT_MOUNT
                    poses.append({'target': target['name'], 'distance': d, 'heading': float(heading),
                                  'offset': float(offset), 'base': base.tolist(), 'yaw': float(yaw)})
    return props, poses


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    seed = int(sys.argv[2])
    n_headings = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    rng = np.random.default_rng(seed * 7919 + 11)
    layout = generate_layout(seed, 'full')
    props, poses = candidate_poses(layout, rng, n_headings)
    if os.environ.get('COLOUR_LIMIT'):
        poses = poses[::max(1, len(poses) // int(os.environ['COLOUR_LIMIT']))][:int(os.environ['COLOUR_LIMIT'])]
    urdf = xacro.process_file(str(SIM / 'urdf/auv_octagon.urdf.xacro'), mappings={
        'body_mesh': OCTAGON_MESH, 'cam_width': str(W), 'cam_height': str(H), 'down_width': '320', 'down_height': '240',
        'front_rate': '10', 'down_rate': '0.2', 'back_rate': '0.2', 'up_rate': '0.2'}).toxml()
    (out / 'robot.urdf').write_text(urdf)
    sdf = subprocess.run(['gz', 'sdf', '-p', str(out / 'robot.urdf')], capture_output=True, text=True, check=True).stdout
    sdf = sdf.replace("<model name='auv'>", "<model name='auv'><static>true</static>", 1)
    world = out / 'world.sdf'
    first = poses[0]
    write_world(SIM / 'worlds/sauvc_2027.world', SIM / 'models', world, layout, robot_sdf=sdf, camera_profile='ci',
                robot_pose=(*first['base'], 0., 0., first['yaw']))
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=str(SIM / 'models'),
               GZ_SIM_SYSTEM_PLUGIN_PATH=str(ROOT / 'install/auv_gz_plugins/lib/auv_gz_plugins'),
               GZ_PARTITION='colour_%d_%d' % (seed, os.getpid()))
    os.environ.update(env)
    log = open(out / 'gz.log', 'w')
    server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', '-v', '1', str(world)],
                              stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.boolean_pb2 import Boolean
    node = Node()
    latest = {'n': 0, 'img': None}

    def on_image(msg):
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        latest['img'] = cv2.cvtColor(arr[:, :, :3], cv2.COLOR_RGB2BGR)
        latest['n'] += 1

    node.subscribe(Image, '/world/simulation/model/auv/link/base_link/sensor/front_camera/image', on_image)
    t0 = time.time()
    while latest['n'] < 3 and time.time() - t0 < 120:
        time.sleep(.2)
    if latest['n'] < 3:
        print('no camera frames', flush=True); os.killpg(server.pid, 9); return
    records = []
    use_cli = False

    def save_labels():
        tmp = out / ('labels_s%d.json.part' % seed)
        tmp.write_text(json.dumps({'seed': seed, 'layout': layout, 'width': W, 'height': H,
                                   'hfov': HFOV, 'records': records}, indent=1))
        return tmp

    for i, pose in enumerate(poses):
        name = 's%d_%04d.png' % (seed, i)
        objects = []
        for p in props:
            box, depth = project(object_points(p), pose['base'], pose['yaw'])
            if box is None or inside_fraction(box) < .5:
                continue
            objects.append({'name': p['name'], 'kind': p['kind'], 'box': box, 'depth': depth})
        if (out / name).exists():            # resumed run: this view was rendered before (same layout and poses)
            records.append(dict(pose, image=name, objects=objects))
            continue
        req = Pose()
        req.name = 'auv'
        req.position.x, req.position.y, req.position.z = pose['base']
        req.orientation.z, req.orientation.w = math.sin(pose['yaw'] / 2), math.cos(pose['yaw'] / 2)
        ok = False
        if not use_cli:
            for attempt in range(2):
                ok, rep = node.request('/world/simulation/set_pose', req, Pose, Boolean, 8000)
                if ok:
                    break
            use_cli = not ok      # the python client lost the service for good: stay on the command line
        if not ok:   # the command-line client still reaches it
            cli = subprocess.run(['gz', 'service', '-s', '/world/simulation/set_pose', '--reqtype', 'gz.msgs.Pose',
                                  '--reptype', 'gz.msgs.Boolean', '--timeout', '8000', '--req',
                                  'name: "auv", position: {x: %f, y: %f, z: %f}, orientation: {z: %f, w: %f}' % (
                                      *pose['base'], math.sin(pose['yaw'] / 2), math.cos(pose['yaw'] / 2))],
                                 capture_output=True, text=True, env=env, timeout=30)
            ok = 'data: true' in cli.stdout
        n0 = latest['n']
        t1 = time.time()
        while latest['n'] < n0 + 3 and time.time() - t1 < 20:
            time.sleep(.02)
        if not ok or latest['n'] < n0 + 3:
            print('pose', i, 'failed', ok, flush=True)
            continue
        cv2.imwrite(str(out / name), latest['img'])
        records.append(dict(pose, image=name, objects=objects))
        if i % 25 == 0:
            print(i, len(poses), name, 'cli' if use_cli else 'py', flush=True)
            save_labels()
    os.killpg(server.pid, 9)
    save_labels().replace(out / ('labels_s%d.json' % seed))
    print('done', len(records), flush=True)


if __name__ == '__main__':
    main()
