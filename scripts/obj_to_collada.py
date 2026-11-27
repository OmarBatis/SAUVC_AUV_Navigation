#!/usr/bin/env python3
"""Convert the merged XYZ Octagon body (OBJ + MTL colours) to COLLADA 1.4.1 for Gazebo.

    python3 scripts/obj_to_collada.py                       # meshes/sim/octagon_body.obj -> octagon_body.dae
    python3 scripts/obj_to_collada.py IN.obj OUT.dae

Why: on the team's Gazebo Harmonic, OBJ meshes lose their .mtl materials (the body rendered
white); COLLADA materials render (the original V3 body was a .dae). Every MTL material becomes a
COLLADA phong effect (Kd colour; 'd' < 1 -> A_ONE transparency, e.g. the acrylic dome);
triangles keep their material; normals are per face (flat shading, CAD look).
"""
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'src/xyz_octagon_1_line_assembly/meshes/sim'


def read_mtl(path):
    materials, name = {}, None
    for line in Path(path).read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'newmtl':
            name = parts[1]
            materials[name] = {'Kd': (.7, .7, .7), 'd': 1.}
        elif name and parts[0] == 'Kd':
            materials[name]['Kd'] = tuple(float(v) for v in parts[1:4])
        elif name and parts[0] == 'd':
            materials[name]['d'] = float(parts[1])
    return materials


def read_obj(path):
    vertices, groups, material, mtllib = [], {}, 'default', None
    for line in Path(path).read_text().splitlines():
        if line.startswith('v '):
            vertices.append([float(v) for v in line.split()[1:4]])
        elif line.startswith('f '):
            idx = [int(token.split('/')[0]) - 1 for token in line.split()[1:]]
            for k in range(1, len(idx) - 1):                 # fan triangulation
                groups.setdefault(material, []).append((idx[0], idx[k], idx[k + 1]))
        elif line.startswith('usemtl'):
            material = line.split()[1]
        elif line.startswith('mtllib'):
            mtllib = line.split(None, 1)[1].strip()
    return np.array(vertices, float), {m: np.array(f, int) for m, f in groups.items()}, mtllib


def numbers(values, fmt):
    return ' '.join(fmt % v for v in np.asarray(values).ravel())


def write_collada(vertices, groups, materials, path):
    order = sorted(groups)
    faces = np.concatenate([groups[m] for m in order])
    a, b, c = vertices[faces[:, 0]], vertices[faces[:, 1]], vertices[faces[:, 2]]
    normals = np.cross(b - a, c - a)
    length = np.linalg.norm(normals, axis=1)
    normals[length > 0] /= length[length > 0, None]
    normals[length == 0] = [0., 0., 1.]
    effects, mats, binds, triangles = [], [], [], []
    first = 0
    for m in order:
        info = materials.get(m, {'Kd': (.7, .7, .7), 'd': 1.})
        r, g, b_ = info['Kd']
        colour = '%.3f %.3f %.3f 1' % (r, g, b_)
        ambient = '%.3f %.3f %.3f 1' % (.6 * r, .6 * g, .6 * b_)
        transparent = ''
        if info['d'] < .999:
            transparent = ('<transparent opaque="A_ONE"><color>0 0 0 %.3f</color></transparent>'
                           '<transparency><float>1</float></transparency>' % info['d'])
        effects.append('<effect id="%s-effect"><profile_COMMON><technique sid="common"><phong>'
                       '<emission><color>0 0 0 1</color></emission><ambient><color>%s</color></ambient>'
                       '<diffuse><color>%s</color></diffuse><specular><color>0.15 0.15 0.15 1</color></specular>'
                       '<shininess><float>20</float></shininess>%s</phong></technique></profile_COMMON></effect>'
                       % (m, ambient, colour, transparent))
        mats.append('<material id="%s-material" name="%s"><instance_effect url="#%s-effect"/></material>' % (m, m, m))
        binds.append('<instance_material symbol="%s" target="#%s-material"/>' % (m, m))
        tri = groups[m]
        n = np.arange(first, first + len(tri))
        first += len(tri)
        p = np.column_stack([tri[:, 0], n, tri[:, 1], n, tri[:, 2], n])
        triangles.append('<triangles material="%s" count="%d"><input semantic="VERTEX" source="#body-vertices" '
                         'offset="0"/><input semantic="NORMAL" source="#body-normals" offset="1"/><p>%s</p></triangles>'
                         % (m, len(tri), numbers(p, '%d')))
    xml = ['<?xml version="1.0" encoding="utf-8"?>',
           '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
           '<asset><contributor><authoring_tool>scripts/obj_to_collada.py (XYZ Octagon CAD export)</authoring_tool>'
           '</contributor><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>',
           '<library_effects>', *effects, '</library_effects>',
           '<library_materials>', *mats, '</library_materials>',
           '<library_geometries><geometry id="body-mesh" name="octagon_body"><mesh>',
           '<source id="body-positions"><float_array id="body-positions-array" count="%d">%s</float_array>'
           '<technique_common><accessor source="#body-positions-array" count="%d" stride="3"><param name="X" '
           'type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>'
           '</source>' % (vertices.size, numbers(vertices, '%.5f'), len(vertices)),
           '<source id="body-normals"><float_array id="body-normals-array" count="%d">%s</float_array>'
           '<technique_common><accessor source="#body-normals-array" count="%d" stride="3"><param name="X" '
           'type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common>'
           '</source>' % (normals.size, numbers(normals, '%.4f'), len(normals)),
           '<vertices id="body-vertices"><input semantic="POSITION" source="#body-positions"/></vertices>',
           *triangles,
           '</mesh></geometry></library_geometries>',
           '<library_visual_scenes><visual_scene id="Scene" name="Scene"><node id="octagon_body" name="octagon_body">'
           '<instance_geometry url="#body-mesh"><bind_material><technique_common>', *binds,
           '</technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>',
           '<scene><instance_visual_scene url="#Scene"/></scene>', '</COLLADA>']
    Path(path).write_text('\n'.join(xml) + '\n')
    return len(faces), len(order)


def main():
    source = Path(sys.argv[1]) if len(sys.argv) > 1 else SIM / 'octagon_body.obj'
    target = Path(sys.argv[2]) if len(sys.argv) > 2 else source.with_suffix('.dae')
    vertices, groups, mtllib = read_obj(source)
    materials = read_mtl(source.parent / mtllib) if mtllib else {}
    faces, count = write_collada(vertices, groups, materials, target)
    print('%s: %d triangles, %d materials -> %s (%.1f MB)' % (source.name, faces, count, target,
                                                              target.stat().st_size / 1e6))


if __name__ == '__main__':
    main()
