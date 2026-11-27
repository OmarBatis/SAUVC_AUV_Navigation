#!/usr/bin/env python3
"""Generate the Gazebo model of the SAUVC 2027 competition pool (simulation asset).

    python3 scripts/generate_pool_model.py            # writes src/simple_auv_simulation/models/sauvc_pool_2027

Geometry from auv_autonomy/pool.py (rulebook v2027.4.1, Figure 5): 50 m x 25 m, 1.28 m deep
for 1.8 m at the qualification (shallow) end, a 17.5 m slope to 2.0 m, then 2.0 m. World
frame: x across the 25 m width (starting-zone side wall at x = -12.5), y along the length
(shallow end wall at y = +25), water surface z = 0.

The floor and walls are made of 2.5 m x 2.5 m quads (split at the slope break lines). Every
quad maps one 512 x 512 px texture (205 px/m, 0.25 m tiles with grout joints, per-tile shade
variation and sparse grit so that the down camera's visual odometry has texture; several
variants break the periodicity). Lanes are 2.5 m wide; each quad column is centred on a lane,
so the dark lane stripe (0.25 m) is part of the texture, ending 2 m before the end walls with
a 1 m T bar (FINA markings). Collisions are boxes named floor_* / wall_* (the referee counts
contacts with them as floor/wall touches).

Textures are applied the way Gazebo Harmonic reliably renders them (as the original
competition_pool_model does): one OBJ per texture (geometry, UVs, normals, no .mtl) and an
SDF PBR material with an <albedo_map> on each visual. OBJ .mtl textures (v4.0 first release)
rendered white on the team's Gazebo.
"""
import math
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_autonomy'))
from auv_autonomy import pool  # noqa: E402

OUT = ROOT / 'src/simple_auv_simulation/models/sauvc_pool_2027'
TEXTURE = 512
QUAD = pool.LANE_WIDTH            # 2.5 m
VARIANTS = 3
# Colours (BGR, OpenCV order) from the SAUVC 2022 aerial photo of the competition pool: light
# aqua tiles, dark blue lane lines (the photo shows them through ~2 m of water).
TILE_RGB = np.array([234, 214, 146], float)      # light aqua pool tiles
GROUT_RGB = np.array([190, 168, 112], float)
LANE_RGB = np.array([128, 52, 22], float)        # dark blue line


def tile_texture(seed, stripe=None, wall=False):
    """stripe: None | 'full' | 'end' (stripe from v=0 to the T bar at v = 0.2)."""
    rng = np.random.default_rng(seed)
    px = TEXTURE / QUAD                         # pixels per metre
    image = np.empty((TEXTURE, TEXTURE, 3), float)
    tile = int(round(.25 * px))
    for i in range(0, TEXTURE, tile):
        for j in range(0, TEXTURE, tile):
            shade = 1. + rng.normal(0., .035)
            image[i:i + tile, j:j + tile] = TILE_RGB * shade
    # grit and tiny stains: random dark/bright specks (texture for optical flow)
    for _ in range(900):
        y, x = rng.integers(0, TEXTURE, 2)
        r = int(rng.integers(1, 3))
        cv2.circle(image, (int(x), int(y)), r, (TILE_RGB * rng.uniform(.72, 1.1)).tolist(), -1)
    image = cv2.GaussianBlur(image, (3, 3), .6)
    for k in range(0, TEXTURE + 1, tile):
        cv2.line(image, (k, 0), (k, TEXTURE), GROUT_RGB.tolist(), 2)
        cv2.line(image, (0, k), (TEXTURE, k), GROUT_RGB.tolist(), 2)
    if stripe == 'target':
        # end-wall target of a lane line: vertical line + cross bar ~0.3-0.5 m below the surface
        half = int(round(pool.LANE_LINE_WIDTH / 2 * px))
        c = TEXTURE // 2
        image[:, c - half:c + half] = LANE_RGB
        bar = int(round(.25 * px))
        row = int(round(.18 * TEXTURE))
        image[row - half:row + half, c - bar:c + bar] = LANE_RGB
    elif stripe is not None and not wall:
        half = int(round(pool.LANE_LINE_WIDTH / 2 * px))
        c = TEXTURE // 2
        if stripe == 'full':
            image[:, c - half:c + half] = LANE_RGB
        else:
            # v (image rows from the BOTTOM: row = TEXTURE - v * TEXTURE) 0..0.2: stripe; T bar at 0.2.
            v_t = .5 / QUAD                       # stripe ends 2 m before the wall: 0.5 m into this 2.5 m quad
            row_t = TEXTURE - int(round(v_t * TEXTURE))
            image[row_t:, c - half:c + half] = LANE_RGB
            bar = int(round(pool.LANE_T_LENGTH / 2 * px))
            image[row_t - 2 * half:row_t, c - bar:c + bar] = LANE_RGB
    image += rng.normal(0., 2.5, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


def write_textures(directory):
    directory.mkdir(parents=True, exist_ok=True)
    names = []
    kinds = {'lane': (11, 'full', False), 'end': (23, 'end', False), 'wall': (37, None, True),
             'tile': (41, None, False), 'target': (53, 'target', True)}
    for v in range(VARIANTS):
        for kind, (seed, stripe, wall) in kinds.items():
            name = '%s_%d.png' % (kind, v)
            image = tile_texture(1000 * v + seed, stripe, wall=wall)
            cv2.imwrite(str(directory / name), image, [cv2.IMWRITE_PNG_COMPRESSION, 9])
            names.append(name)
    return names


def floor_mesh():
    """Quads (material, 4 corners, 4 uvs) of the floor. u along +x, v along +y (or mirrored at the deep end)."""
    xs = np.arange(-pool.X_HALF, pool.X_HALF + 1e-9, QUAD)
    ys = sorted(set(np.round(np.arange(-pool.Y_HALF, pool.Y_HALF + 1e-9, QUAD), 6)) |
                {round(pool.Y_SLOPE_BOTTOM, 6), round(pool.Y_SLOPE_TOP, 6)})
    rng = np.random.default_rng(7)
    quads = []
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            x0, x1, y0, y1 = xs[i], xs[i + 1], ys[j], ys[j + 1]
            cell0 = math.floor((y0 + pool.Y_HALF) / QUAD + 1e-9)       # index of the 2.5 m texture cell
            cy0 = -pool.Y_HALF + cell0 * QUAD
            v0, v1 = (y0 - cy0) / QUAD, (y1 - cy0) / QUAD
            variant = int(rng.integers(VARIANTS))
            centre_x = (x0 + x1) / 2
            if not any(abs(centre_x - line) < 1e-6 for line in pool.lane_line_x()):
                # outer 3.75 m zones next to the long walls: no lane line (8 lines, as in the pool)
                corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                quads.append(('tile_%d' % variant, [(x, y, pool.floor_z(x, y)) for x, y in corners],
                              [(0., v0), (1., v0), (1., v1), (0., v1)]))
                continue
            if y1 > pool.Y_HALF - QUAD + 1e-6:          # shallow end cell: stripe ends toward +y
                material, mirror = 'end_%d' % variant, False
            elif y0 < -pool.Y_HALF + QUAD - 1e-6:       # deep end cell: mirrored texture (stripe ends toward -y)
                material, mirror = 'end_%d' % variant, True
            else:
                material, mirror = 'lane_%d' % variant, False
            if mirror:
                v0, v1 = 1. - v0, 1. - v1
            corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            uvs = [(0., v0), (1., v0), (1., v1), (0., v1)]
            quads.append((material, [(x, y, pool.floor_z(x, y)) for x, y in corners], uvs))
    return quads


def wall_mesh(top=.30):
    """Inner wall faces, tiled per 2.5 m along the wall and from the floor up to `top`."""
    quads = []
    rng = np.random.default_rng(11)
    # Walls at x = +-X_HALF (long walls) run along y; walls at y = +-Y_HALF run along x.
    for x_wall, inward in ((-pool.X_HALF, 1.), (pool.X_HALF, -1.)):
        ys = sorted(set(np.round(np.arange(-pool.Y_HALF, pool.Y_HALF + 1e-9, QUAD), 6)) |
                    {round(pool.Y_SLOPE_BOTTOM, 6), round(pool.Y_SLOPE_TOP, 6)})
        for y0, y1 in zip(ys[:-1], ys[1:]):
            z0, z1 = pool.floor_z(0., y0), pool.floor_z(0., y1)
            corners = [(x_wall, y0, z0), (x_wall, y1, z1), (x_wall, y1, top), (x_wall, y0, top)]
            if inward < 0:
                corners = corners[::-1]
            uv = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
            quads.append(('wall_%d' % int(rng.integers(VARIANTS)), corners, uv if inward > 0 else uv[::-1]))
    for y_wall, inward in ((-pool.Y_HALF, 1.), (pool.Y_HALF, -1.)):
        z = pool.floor_z(0., y_wall)
        xs = np.arange(-pool.X_HALF, pool.X_HALF + 1e-9, QUAD)
        for x0, x1 in zip(xs[:-1], xs[1:]):
            corners = [(x1, y_wall, z), (x0, y_wall, z), (x0, y_wall, top), (x1, y_wall, top)]
            if inward < 0:
                corners = corners[::-1]
            uv = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
            on_line = any(abs((x0 + x1) / 2 - line) < 1e-6 for line in pool.lane_line_x())
            kind = 'target' if on_line else 'wall'                  # end-wall target at every lane line
            quads.append(('%s_%d' % (kind, int(rng.integers(VARIANTS))), corners, uv if inward > 0 else uv[::-1]))
    return quads


def write_objs(directory, quads):
    """One OBJ per texture (material name): vertices, UVs and per-face normals, no .mtl."""
    by_material = {}
    for material, corners, uvs in quads:
        by_material.setdefault(material, []).append((corners, uvs))
    for material, faces in sorted(by_material.items()):
        lines = ['# SAUVC 2027 competition pool: %s quads (scripts/generate_pool_model.py)' % material, 'o %s' % material]
        index = 1
        for corners, uvs in faces:
            c = np.asarray(corners, float)
            normal = np.cross(c[1] - c[0], c[2] - c[0])
            normal /= np.linalg.norm(normal)
            for x, y, z in corners:
                lines.append('v %.4f %.4f %.4f' % (x, y, z))
            for u, v in uvs:
                lines.append('vt %.5f %.5f' % (u, v))
            lines.append('vn %.6f %.6f %.6f' % tuple(normal))
            a, b, cc, d = range(index, index + 4)
            n = (index + 3) // 4
            lines.append('f %d/%d/%d %d/%d/%d %d/%d/%d' % (a, a, n, b, b, n, cc, cc, n))
            lines.append('f %d/%d/%d %d/%d/%d %d/%d/%d' % (a, a, n, cc, cc, n, d, d, n))
            index += 4
        (directory / ('%s.obj' % material)).write_text('\n'.join(lines) + '\n')
    return sorted(by_material)


def box(name, size, pose, collision=True, visual=None):
    parts = ['    <link name="%s">' % name, '      <pose>%s</pose>' % ' '.join('%.4f' % v for v in pose)]
    if collision:
        parts += ['      <collision name="%s_collision"><geometry><box><size>%s</size></box></geometry></collision>' %
                  (name, ' '.join('%.4f' % v for v in size))]
    if visual is not None:
        parts += ['      <visual name="%s_visual"><geometry><box><size>%s</size></box></geometry>' %
                  (name, ' '.join('%.4f' % v for v in size)),
                  '        <material><ambient>%s</ambient><diffuse>%s</diffuse></material>%s</visual>' %
                  (visual[0], visual[0], '<transparency>%s</transparency>' % visual[1] if len(visual) > 1 else '')]
    parts.append('    </link>')
    return '\n'.join(parts)


def shell_visual(model, material, textured):
    """Floor / wall visual of one texture: OBJ geometry + SDF PBR albedo map (plain: flat colour)."""
    if textured:
        look = ('<ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
                '<pbr><metal><albedo_map>materials/textures/%s.png</albedo_map><metalness>0.0</metalness>'
                '<roughness>0.7</roughness></metal></pbr>' % material)
    else:
        look = '<ambient>0.45 0.65 0.70 1</ambient><diffuse>0.45 0.65 0.70 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
    return ('      <visual name="%s"><geometry><mesh><uri>model://%s/meshes/%s.obj</uri></mesh></geometry>\n'
            '        <material>%s</material></visual>' % (material, model, material, look))


def model_sdf(materials, model='sauvc_pool_2027', textured=True):
    t = pool.WALL_THICKNESS
    links = ['    <link name="pool_shell">'] + [shell_visual(model, m, textured) for m in materials] + ['    </link>']
    # Floor collision boxes (top faces on the floor profile): shallow flat, slope, deep flat.
    shallow_len = pool.Y_HALF - pool.Y_SLOPE_TOP
    deep_len = pool.Y_SLOPE_BOTTOM + pool.Y_HALF
    slope_len = math.hypot(pool.SLOPE_LENGTH, pool.DEEP_DEPTH - pool.SHALLOW_DEPTH)
    pitch = math.atan(pool.SLOPE)                       # rotation about +x: floor rises toward +y
    links.append(box('floor_shallow', (pool.POOL_WIDTH, shallow_len, .2),
                     (0., pool.Y_SLOPE_TOP + shallow_len / 2, -pool.SHALLOW_DEPTH - .1, 0., 0., 0.)))
    links.append(box('floor_deep', (pool.POOL_WIDTH, deep_len, .2),
                     (0., -pool.Y_HALF + deep_len / 2, -pool.DEEP_DEPTH - .1, 0., 0., 0.)))
    mid_y = (pool.Y_SLOPE_TOP + pool.Y_SLOPE_BOTTOM) / 2
    mid_z = -(pool.SHALLOW_DEPTH + pool.DEEP_DEPTH) / 2
    # centre of the box is 0.1 m below the slope plane along its normal
    normal = np.array([0., -math.sin(pitch), math.cos(pitch)])
    centre = np.array([0., mid_y, mid_z]) - .1 * normal
    links.append(box('floor_slope', (pool.POOL_WIDTH, slope_len, .2), (centre[0], centre[1], centre[2], pitch, 0., 0.)))
    h = pool.DEEP_DEPTH + .6
    links.append(box('wall_start_side', (t, pool.POOL_LENGTH + 2 * t, h), (-pool.X_HALF - t / 2, 0., -h / 2 + .3, 0, 0, 0)))
    links.append(box('wall_far_side', (t, pool.POOL_LENGTH + 2 * t, h), (pool.X_HALF + t / 2, 0., -h / 2 + .3, 0, 0, 0)))
    links.append(box('wall_shallow_end', (pool.POOL_WIDTH, t, h), (0., pool.Y_HALF + t / 2, -h / 2 + .3, 0, 0, 0)))
    links.append(box('wall_deep_end', (pool.POOL_WIDTH, t, h), (0., -pool.Y_HALF - t / 2, -h / 2 + .3, 0, 0, 0)))
    # pool deck (light grey) around the pool at the wall top, 4 m wide (visual only)
    deck_w, top = 4.0, .30
    for name, size, xy in (('deck_start_side', (deck_w, pool.POOL_LENGTH + 2 * deck_w + 2 * t, .1), (-pool.X_HALF - t - deck_w / 2, 0.)),
                           ('deck_far_side', (deck_w, pool.POOL_LENGTH + 2 * deck_w + 2 * t, .1), (pool.X_HALF + t + deck_w / 2, 0.)),
                           ('deck_shallow_end', (pool.POOL_WIDTH + 2 * t, deck_w, .1), (0., pool.Y_HALF + t + deck_w / 2)),
                           ('deck_deep_end', (pool.POOL_WIDTH + 2 * t, deck_w, .1), (0., -pool.Y_HALF - t - deck_w / 2))):
        links.append(box(name, size, (xy[0], xy[1], top - .05, 0, 0, 0), collision=False, visual=('0.70 0.72 0.74 1',)))
    for name, size, xy in (('coping_start_side', (t, pool.POOL_LENGTH + 2 * t, .1), (-pool.X_HALF - t / 2, 0.)),
                           ('coping_far_side', (t, pool.POOL_LENGTH + 2 * t, .1), (pool.X_HALF + t / 2, 0.)),
                           ('coping_shallow_end', (pool.POOL_WIDTH, t, .1), (0., pool.Y_HALF + t / 2)),
                           ('coping_deep_end', (pool.POOL_WIDTH, t, .1), (0., -pool.Y_HALF - t / 2))):
        links.append(box(name, size, (xy[0], xy[1], top - .05, 0, 0, 0), collision=False, visual=('0.86 0.87 0.86 1',)))
    # water surface: the original simulator's look (blue, 40 % transparent)
    links.append('    <link name="water_surface">\n      <pose>0 0 -0.0025 0 0 0</pose>\n'
                 '      <visual name="water_surface_visual"><geometry><box><size>%.4f %.4f 0.0050</size></box></geometry>\n'
                 '        <material><ambient>0.0 0.3 0.5 0.5</ambient><diffuse>0.0 0.5 0.8 0.6</diffuse>'
                 '<specular>1.0 1.0 1.0 0.8</specular></material><transparency>0.4</transparency></visual>\n'
                 '    </link>' % (pool.POOL_WIDTH, pool.POOL_LENGTH))
    # Starting zone: 140 x 140 cm frame floating on the surface (visual only).
    cx, cy = pool.START_ZONE_CENTRE
    half = pool.START_ZONE_SIZE / 2
    for name, size, dx, dy in (('start_zone_a', (pool.START_ZONE_SIZE, .04, .04), 0., half),
                               ('start_zone_b', (pool.START_ZONE_SIZE, .04, .04), 0., -half),
                               ('start_zone_c', (.04, pool.START_ZONE_SIZE, .04), half, 0.),
                               ('start_zone_d', (.04, pool.START_ZONE_SIZE, .04), -half, 0.)):
        links.append(box(name, size, (cx + dx, cy + dy, .0, 0, 0, 0), collision=False, visual=('0.9 0.1 0.1 1',)))
    # Qualification starting points: 1 m wide marked sections of the shallow end wall.
    for i, x in enumerate(pool.QUAL_LANES_X):
        links.append(box('qual_start_mark_%d' % i, (1.0, .01, .4), (x, pool.Y_HALF - .006, -.25, 0, 0, 0), collision=False,
                         visual=('0.75 0.55 0.10 1',)))
    body = '\n'.join(links)
    return ('<?xml version="1.0"?>\n<sdf version="1.9">\n  <model name="%s">\n    <static>true</static>\n'
            '%s\n  </model>\n</sdf>\n' % (model, body))


def main():
    meshes = OUT / 'meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    for old in list(meshes.glob('*.obj')) + list(meshes.glob('*.mtl')):
        old.unlink()                                    # also the v4.0 single pool.obj + pool.mtl
    write_textures(OUT / 'materials/textures')
    quads = floor_mesh() + wall_mesh()
    materials = write_objs(meshes, quads)
    (OUT / 'model.sdf').write_text(model_sdf(materials))
    config = ('<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.1</version>\n'
              '  <sdf version="1.9">model.sdf</sdf>\n  <author><name>AUV Team</name></author>\n'
              '  <description>SAUVC 2027 competition pool, rulebook %s Figure 5 (50 x 25 m, 1.28-2.0 m)%s</description>\n'
              '</model>\n')
    (OUT / 'model.config').write_text(config % ('sauvc_pool_2027', pool.RULEBOOK_VERSION, ''))
    # Stress-test variant (floor_texture:=plain): same geometry, untextured floor and walls.
    plain = OUT.parent / 'sauvc_pool_2027_plain'
    (plain / 'meshes').mkdir(parents=True, exist_ok=True)
    for old in list((plain / 'meshes').glob('*.obj')) + list((plain / 'meshes').glob('*.mtl')):
        old.unlink()
    for material in materials:
        (plain / 'meshes' / ('%s.obj' % material)).write_text((meshes / ('%s.obj' % material)).read_text())
    (plain / 'model.sdf').write_text(model_sdf(materials, 'sauvc_pool_2027_plain', textured=False))
    (plain / 'model.config').write_text(config % ('sauvc_pool_2027_plain', pool.RULEBOOK_VERSION, ', untextured'))
    print('pool model written to %s: %d quads in %d textured visuals (+ plain variant)' % (OUT, len(quads), len(materials)))


if __name__ == '__main__':
    main()
