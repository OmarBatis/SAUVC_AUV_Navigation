#!/usr/bin/env python3
"""Build the simulation body mesh of the XYZ Octagon AUV from its Onshape URDF export.

    python3 scripts/build_octagon_sim_mesh.py                       # defaults below
    python3 scripts/build_octagon_sim_mesh.py --urdf <urdf> --meshes <dir> --out <dir>

Re-run it after every CAD export. It

  1. computes the forward kinematics of the exported URDF (all joints at zero),
  2. moves every visual into the vehicle frame `base_link` (X forward, Y left, Z up):
     the CAD's -Y axis (dome / tilting camera end) is the bow, CAD +Z is up, so
     base = Rz(+90 deg) * cad (x_b = -y_c, y_b = x_c, z_b = z_c),
  3. leaves out parts that the simulator models separately or that are export
     artefacts (the stray M3 screw 0.4 m below the frame, the electromagnet / hook /
     rope that hang from the winch in the simulator, fasteners smaller than 2.5 cm),
  4. merges the rest by colour, decimates each mesh file once (shared by its
     instances) and writes one OBJ + MTL (Gazebo loads a single light body mesh;
     the full export has ~2.5 M triangles, too heavy for software rendering),
  5. writes `config/octagon_geometry.yaml` with the CAD-derived positions used by the
     simulator, the thruster allocation and the mission software (thrusters,
     winch exit, camera holder, overall envelope).

Requires numpy and fast-simplification (pip install fast-simplification).
"""
import argparse
import collections
import json
import math
import sys
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'src/xyz_octagon_1_line_assembly'
CAD_TO_BASE = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])     # base = R * cad
EXCLUDED_LINKS = {'assembly_1__1_', 'assembly_1__1__loop_closure', 'magnet', 'hook', 'band', 'magnet_assembly__2_'}
SMALL_PART = .025            # bounding-box diagonal [m] below which a fastener-sized part is dropped
FASTENER_WORDS = ('screw', 'bolt', 'nut', 'washer', 'fas000', 'mec06')


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin_matrix(element):
    t = np.eye(4)
    if element is None:
        return t
    xyz = [float(v) for v in (element.get('xyz') or '0 0 0').split()]
    rpy = [float(v) for v in (element.get('rpy') or '0 0 0').split()]
    t[:3, :3] = rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def link_poses(root):
    children = collections.defaultdict(list)
    for joint in root.findall('joint'):
        children[joint.find('parent').get('link')].append(joint)
    names = {link.get('name') for link in root.findall('link')}
    roots = names - {j.find('child').get('link') for j in root.findall('joint')}
    poses, stack = {}, []
    for name in roots:
        poses[name] = np.eye(4)
        stack.append(name)
    while stack:
        name = stack.pop()
        for joint in children[name]:
            child = joint.find('child').get('link')
            poses[child] = poses[name] @ origin_matrix(joint.find('origin'))
            stack.append(child)
    return poses


def read_mtl(path):
    colours, name = {}, None
    if not path.is_file():
        return colours
    for line in path.read_text(errors='ignore').splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'newmtl':
            name = ' '.join(parts[1:])
        elif parts[0] == 'Kd' and name is not None:
            colours[name] = tuple(float(v) for v in parts[1:4])
    return colours


def read_obj(path):
    """Vertices (N, 3) and per-material triangle lists {material: (M, 3) int array}."""
    vertices, groups, material = [], collections.defaultdict(list), None
    mtl = {}
    for line in path.read_text(errors='ignore').splitlines():
        if line.startswith('v '):
            p = line.split()
            vertices.append((float(p[1]), float(p[2]), float(p[3])))
        elif line.startswith('f '):
            idx = [int(token.split('/')[0]) for token in line.split()[1:]]
            idx = [i - 1 if i > 0 else len(vertices) + i for i in idx]
            for k in range(1, len(idx) - 1):
                groups[material].append((idx[0], idx[k], idx[k + 1]))
        elif line.startswith('usemtl'):
            material = line.split(maxsplit=1)[1].strip() if len(line.split()) > 1 else None
        elif line.startswith('mtllib'):
            mtl.update(read_mtl(path.parent / line.split(maxsplit=1)[1].strip()))
    return np.array(vertices, float).reshape(-1, 3), {k: np.array(v, np.int64) for k, v in groups.items()}, mtl


def decimate(vertices, faces, target):
    if len(faces) <= target:
        return vertices, faces
    import fast_simplification
    used = np.unique(faces)
    remap = np.full(len(vertices), -1, np.int64)
    remap[used] = np.arange(len(used))
    v, f = vertices[used].astype(np.float32), remap[faces].astype(np.int64)
    reduction = 1. - target / len(f)
    try:
        v2, f2 = fast_simplification.simplify(v, f, target_reduction=float(np.clip(reduction, 0., .98)))
    except Exception:          # degenerate CAD meshes: keep them
        return vertices, faces
    return v2.astype(float), f2.astype(np.int64)


def quantize(rgba):
    return tuple(round(float(c), 2) for c in rgba)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--urdf', default=str(PACKAGE / 'urdf/xyz_octagon_1_line_assembly.urdf'))
    parser.add_argument('--meshes', default=str(PACKAGE / 'meshes'))
    parser.add_argument('--out', default=str(PACKAGE / 'meshes/sim'))
    parser.add_argument('--geometry', default=str(PACKAGE / 'config/octagon_geometry.yaml'))
    parser.add_argument('--faces-per-file', type=int, default=2500, help='decimation target per large CAD part (> 15 cm)')
    parser.add_argument('--faces-medium', type=int, default=1600, help='decimation target per 6-15 cm part (thrusters)')
    parser.add_argument('--faces-small', type=int, default=120, help='decimation target per small part')
    parser.add_argument('--faces-thruster', type=int, default=6000, help='decimation target per thruster (Part_1.obj)')
    args = parser.parse_args()
    mesh_dir, out = Path(args.meshes), Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    root = ET.parse(args.urdf).getroot()
    poses = link_poses(root)
    cache = {}
    merged = collections.defaultdict(lambda: ([], []))      # colour -> (vertex blocks, face blocks)
    counts = collections.Counter()
    envelope = []
    for link in root.findall('link'):
        name = link.get('name')
        if name in EXCLUDED_LINKS:
            counts['excluded links'] += 1
            continue
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            filename = mesh.get('filename').split('/')[-1]
            if filename not in cache:
                vertices, groups, mtl = read_obj(mesh_dir / filename)
                total = sum(len(f) for f in groups.values())
                diagonal = float(np.linalg.norm(vertices.max(0) - vertices.min(0))) if len(vertices) else 0.
                # Triangle budget by part size: fasteners and penetrators are many and small.
                budget = args.faces_per_file if diagonal > .15 else (args.faces_medium if diagonal > .06 else args.faces_small)
                if filename == 'Part_1.obj':
                    budget = args.faces_thruster        # the 8 thrusters: keep the shroud shape
                reduced = {}
                for material, faces in groups.items():
                    share = max(40, int(budget * len(faces) / max(1, total)))
                    reduced[material] = decimate(vertices, faces, share)
                cache[filename] = (reduced, mtl, diagonal)
            reduced, mtl, diagonal = cache[filename]
            lowered = filename.lower()
            if diagonal < SMALL_PART and any(word in lowered for word in FASTENER_WORDS):
                counts['small fasteners dropped'] += 1
                continue
            colour_element = visual.find('material/color')
            urdf_rgba = [float(v) for v in colour_element.get('rgba').split()] if colour_element is not None else [.6, .6, .6, 1.]
            transform = poses[name] @ origin_matrix(visual.find('origin'))
            rotation, translation = CAD_TO_BASE @ transform[:3, :3], CAD_TO_BASE @ transform[:3, 3]
            for material, (v, f) in reduced.items():
                rgb = mtl.get(material, tuple(urdf_rgba[:3]))
                key = quantize((*rgb, urdf_rgba[3]))
                world = v @ rotation.T + translation
                blocks = merged[key]
                blocks[0].append(world)
                blocks[1].append(f)
                envelope.append(world)
            counts['visuals'] += 1
    lines = ['# XYZ Octagon AUV body for Gazebo, base_link frame (X forward, Y left, Z up).',
             '# Generated by scripts/build_octagon_sim_mesh.py from the Onshape URDF export; do not edit.',
             'mtllib octagon_body.mtl']
    materials = ['# materials of octagon_body.obj']
    offset, faces_total = 1, 0
    for index, (key, (vblocks, fblocks)) in enumerate(sorted(merged.items())):
        material = 'm%02d' % index
        r, g, b, a = key
        materials += ['newmtl ' + material, 'Ka %.3f %.3f %.3f' % (r * .4, g * .4, b * .4), 'Kd %.3f %.3f %.3f' % (r, g, b),
                      'Ks 0.150 0.150 0.150', 'Ns 30', 'd %.2f' % a, 'illum 2', '']
        lines += ['o part_%02d' % index, 'usemtl ' + material]
        for v, f in zip(vblocks, fblocks):
            lines += ['v %.5f %.5f %.5f' % tuple(p) for p in v]
            lines += ['f %d %d %d' % tuple(t + offset) for t in f]
            offset += len(v)
            faces_total += len(f)
    (out / 'octagon_body.obj').write_text('\n'.join(lines) + '\n')
    (out / 'octagon_body.mtl').write_text('\n'.join(materials) + '\n')
    # Gazebo renders COLLADA materials (OBJ .mtl colours come out white): convert.
    import subprocess
    subprocess.run([sys.executable, str(Path(__file__).resolve().parent / 'obj_to_collada.py'),
                    str(out / 'octagon_body.obj'), str(out / 'octagon_body.dae')], check=True)
    points = np.vstack(envelope)
    lo, hi = points.min(0), points.max(0)
    print('visuals merged: %d, %s' % (counts['visuals'], dict(counts)))
    print('triangles: %d, vertices: %d, materials: %d' % (faces_total, offset - 1, len(merged)))
    print('envelope base_link min %s max %s size %s' % (lo.round(3), hi.round(3), (hi - lo).round(3)))
    write_geometry(root, poses, mesh_dir, Path(args.geometry), lo, hi)


def thrusters(root, poses):
    """Thruster centres and axes from the shroud meshes (Part_1.obj: axis = mesh +Z)."""
    found = []
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None or mesh.get('filename').split('/')[-1] != 'Part_1.obj':
                continue
            transform = poses[link.get('name')] @ origin_matrix(visual.find('origin'))
            centre = CAD_TO_BASE @ (transform[:3, :3] @ np.array([0., 0., .035]) + transform[:3, 3])
            axis = CAD_TO_BASE @ transform[:3, :3] @ np.array([0., 0., 1.])
            found.append((centre, axis))
    named = []
    for centre, axis in found:
        vertical = abs(axis[2]) > .9
        fore = 'front' if centre[0] > 0 else 'rear'
        side = 'left' if centre[1] > 0 else 'right'
        named.append({'name': '%s_%s_%s' % ('v' if vertical else 'h', fore, side),
                      'position': [round(float(c), 4) for c in centre],
                      'direction': [round(float(c), 4) + 0. for c in ((np.array([0., 0., 1.]) if vertical else axis))]})
    return sorted(named, key=lambda t: t['name'])


def write_geometry(root, poses, mesh_dir, path, lo, hi):
    def centre_of(link_name, filename):
        link = next(l for l in root.findall('link') if l.get('name') == link_name)
        visual = next(v for v in link.findall('visual') if v.find('geometry/mesh').get('filename').endswith(filename))
        transform = poses[link_name] @ origin_matrix(visual.find('origin'))
        vertices = read_obj(mesh_dir / filename)[0]
        world = (vertices @ transform[:3, :3].T + transform[:3, 3]) @ CAD_TO_BASE.T
        return world.min(0), world.max(0)
    gear_lo, gear_hi = centre_of('face_1m_50t', 'Face_1M_50T.obj')
    holder_lo, holder_hi = centre_of('camera_holder', 'camera_holder.obj')
    dome_lo, dome_hi = centre_of('part_1_11', 'Part_1_4.obj')
    magnet_lo, magnet_hi = centre_of('magnet', 'Magnet.obj')
    geometry = {
        'source': 'xyz_octagon_1_line_assembly.urdf (Onshape export), base = Rz(+90 deg) * CAD',
        'envelope_min': [round(float(v), 3) for v in lo], 'envelope_max': [round(float(v), 3) for v in hi],
        'thrusters': thrusters(root, poses),
        'winch_spool_centre': [round(float(v), 4) for v in (gear_lo + gear_hi) / 2],
        'winch_rope_exit': [round(float((gear_lo[0] + gear_hi[0]) / 2), 3), 0.0, round(float(gear_lo[2]) - .004, 3)],
        # The magnet disc is mounted sideways in the export (stored on the battery cap):
        # diameter = largest extent, height = smallest.
        'electromagnet_diameter': round(float(np.max(magnet_hi - magnet_lo)), 3),
        'electromagnet_height': round(float(np.min(magnet_hi - magnet_lo)), 3),
        'camera_holder_centre': [round(float(v), 4) for v in (holder_lo + holder_hi) / 2],
        'dome_front_x': round(float(dome_hi[0]), 4),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    text = ['# CAD-derived geometry of the XYZ Octagon AUV in base_link (X forward, Y left, Z up) [m].',
            '# Generated by scripts/build_octagon_sim_mesh.py; the simulator, thruster allocation and',
            '# vehicle.py use these values. Thruster `direction` is the shroud axis (positive thrust',
            '# direction is fixed during the thrust-direction check, docs/THRUSTERS.md).']
    text.append(json.dumps(geometry, indent=2))
    path.write_text('\n'.join(text) + '\n')
    print('geometry written to', path)
    print(json.dumps(geometry, indent=1))


if __name__ == '__main__':
    os.environ.setdefault('OMP_NUM_THREADS', '2')
    main()
