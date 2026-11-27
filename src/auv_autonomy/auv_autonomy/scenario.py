"""Randomized SAUVC layout and physical Gazebo world generation (SIMULATION ONLY).

Rule profile: SAUVC 2027 rulebook v2027.4.1 (23 Nov 2026; tasks and props unchanged since
2027.2.1), https://sauvc.org/rulebook/ and https://github.com/sauvc/rulebook, accessed
27 Nov 2026. The pool is the COMPETITION pool of Figure 5 (auv_autonomy/pool.py): 50 m x
25 m, 1.28 m deep at the qualification end sloping to 2.0 m in the main arena. Prop
dimensions are the rulebook values (+-5 % tolerance stated by the rulebook).

Only the measurement simulator (sim_sensors), the simulated top-side team equipment and the
evaluator/referee may read a layout. Estimation, perception, mapping, planning and the
mission FSM never receive it (enforced by scripts/check_autonomy.py). The hidden flare order
is released by the simulated referee only after the evaluator has observed a physical gate
pass.
"""
import copy
import itertools
import math
import secrets
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from . import pool
from .geometry import yaw_matrix
from .vehicle import BALL_RADIUS, tcp_base, HULL_TOP_Z, HULL_LENGTH

RULEBOOK = pool.RULEBOOK

# ── Rule-profile prop dimensions [m, kg] ─────────────────────────────────────
GATE_CLEAR_WIDTH = 1.50          # 150 cm (interpreted as clear opening; outer 1.585 m)
GATE_HEIGHT = 1.50               # 150 cm tall
GATE_POST = 0.0423               # post section after scaling the original mesh
GATE_SPAN = GATE_CLEAR_WIDTH + GATE_POST   # 1.5423 m between post centres
ORANGE_FLARE_DIAMETER, ORANGE_FLARE_HEIGHT = 0.15, 1.50     # ~15 cm diameter, 150 cm
TASK_FLARE_DIAMETER, TASK_FLARE_HEIGHT = 0.016, 0.80        # ~1.6 cm diameter, 80 cm
GOLF_BALL_RADIUS, GOLF_BALL_MASS = 0.021335, 0.04593        # standard golf ball
TEE_RADIUS, TEE_TOP = 0.010, 0.805                          # ball holder on the flare top
DRUM_RADIUS, DRUM_DEPTH = 0.30, 0.30                        # 60 cm diameter, 30 cm deep
DRUM_WALL, DRUM_FLOOR = 0.012, 0.010
MAT_LENGTH, MAT_WIDTH = 8.0, 2.0
SQUARE_SIZE, SQUARE_TUBE_RADIUS, SQUARE_MARKER_DEPTH = 2.0, 0.025, 0.30
UNKNOWN_OBSTACLE_RADIUS = 0.15                               # stress test only: unmapped column, no detector class
QUAL_GATE_WIDTH, QUAL_GATE_DEPTH, QUAL_POST = 1.50, 1.00, 0.04
# Team ball: 40 mm hollow ferritic-steel float ball (held by the electromagnet in any
# orientation), 100 g (rule: 35-45 mm, <= 200 g in air).
PAYLOAD_BALL_RADIUS, PAYLOAD_BALL_MASS = BALL_RADIUS, 0.100
PINGER_FREQUENCY = 45000.0                                  # RJE ULB-362B/45

# ── Competition pool (auv_autonomy/pool.py) ──────────────────────────────────
POOL_X, POOL_Y = pool.X_HALF, pool.Y_HALF          # inner wall faces at x = +-12.5, y = +-25
START_WALL_X = pool.START_WALL_X
START_ZONE_SIZE = pool.START_ZONE_SIZE
# Rule 8.2: the team places the AUV AT THE WATER SURFACE in the 140 x 140 cm starting zone;
# it must submerge autonomously before leaving it (hull top 3 cm below the surface here).
SPAWN_Z = -(HULL_TOP_Z + .03)
SPAWN = np.array([pool.START_ZONE_CENTRE[0], pool.START_ZONE_CENTRE[1], SPAWN_Z])
QUAL_LANE = 1
_qual_xy, QUAL_SPAWN_YAW = pool.qualification_start(QUAL_LANE)
# Qualification: the AUV touches the 1 m start section of the shallow end wall (rear against it).
QUAL_SPAWN = np.array([_qual_xy[0], _qual_xy[1] - (HULL_LENGTH / 2 + .004), SPAWN_Z])
FLARE_ORDERS = ['-'.join(p) for p in itertools.permutations('RYB')]
COLOURS = {'red_drum': '.70 .035 .02 1', 'blue_drum': '.025 .12 .72 1', 'red_flare': '.85 .05 .03 1',
           'yellow_flare': '.92 .80 .05 1', 'blue_flare': '.05 .20 .85 1', 'orange_flare': '1 .45 .02 1',
           'golf_ball': '.95 .95 .93 1', 'payload_ball': '.85 .08 .62 1', 'mat': '.08 .3 .08 1',
           'square_tube': '.93 .93 .90 1', 'square_marker': '.05 .25 .85 1', 'qual_post': '1 .45 .02 1',
           'topside_light': '.1 1 .2 1'}


def floor_intersection(origin, direction):
    """Nearest floor return of a ray (distance, point) in the competition pool."""
    return pool.floor_intersection(origin, direction)


def floor_z(x, y=0.):
    return pool.floor_z(x, y)


def floor_pitch(y):
    """Floor tilt about +x at y (the slope runs along the pool length)."""
    return pool.floor_pitch(y)


def _separated(point, others, distance):
    return all(np.hypot(point[0] - a, point[1] - b) >= distance for a, b in others)


def _qualification_gate(name, x, y_line):
    return {'name': name, 'kind': 'qualification_gate', 'x': float(x), 'y': float(y_line), 'z': 0.,
            'yaw': -math.pi / 2, 'width': QUAL_GATE_WIDTH, 'depth': QUAL_GATE_DEPTH,
            'center': [float(x), float(y_line), -QUAL_GATE_DEPTH / 2]}


def generate_layout(seed=None, profile='full', flare_order=None, surfacing_side=1.0, extra_obstacle=False):
    """Legal randomized layout in the competition pool. Returns a JSON-serialisable dict
    (simulation truth).

    The venue (starting zone, qualification lanes, Surfacing Square, pool) follows Figure 5
    (pool.py); the props the organisers move between games and attempts are drawn here:
    gate position along its line, orange flare in its zone, coloured flares between the gate
    line and the mat, mat placement, drum colours/order and the pinger drum, flare order.

    extra_obstacle (stress test only): an unmapped grey column (no detector class) on the
    route from the gate to the mat, drawn AFTER every other random quantity so the rest of
    the layout is identical to the nominal layout of the same seed. `surfacing_side` is kept
    for call compatibility (the square position is part of the venue)."""
    seed = secrets.randbits(32) if seed in (None, '', 'random') else int(seed)
    rng = np.random.default_rng(seed)
    if profile == 'qualification':
        lane_x = pool.QUAL_LANES_X[QUAL_LANE]
        gate_y = pool.Y_HALF - pool.QUAL_GATE_DISTANCE + float(rng.uniform(-.3, .3))
        gate = _qualification_gate('qualification_gate', lane_x + float(rng.uniform(-.4, .4)), gate_y)
        return {'seed': seed, 'profile': profile, 'rulebook': RULEBOOK, 'spawn': QUAL_SPAWN.tolist(),
                'spawn_yaw': QUAL_SPAWN_YAW, 'nominal_yaw': QUAL_SPAWN_YAW, 'props': [gate], 'golf_balls': [],
                'flare_order': None, 'pinger_position': None, 'payload_ball': None, 'start_wall_x': START_WALL_X,
                'pool': {'rulebook': pool.RULEBOOK_VERSION, 'size': [pool.POOL_LENGTH, pool.POOL_WIDTH]}}
    sx, sy = pool.START_ZONE_CENTRE
    props = []
    # Navigation gate: anywhere on a line parallel to the pool side, ~12 m from the starting-zone
    # wall (+-5 %); laterally around the starting zone (the drawing shows it ahead of the zone).
    gx = float(START_WALL_X + pool.GATE_LINE_DISTANCE * rng.uniform(.95, 1.05))
    gy = float(sy + rng.uniform(-5., 5.))
    gyaw = float(rng.uniform(-.07, .07))
    gate_base = floor_z(gx, gy) + .02 * (1.5 / 1.05995)
    props.append({'name': 'gate', 'kind': 'gate', 'x': gx, 'y': gy, 'z': gate_base, 'yaw': gyaw, 'height': GATE_HEIGHT,
                  'span': GATE_SPAN, 'radius': GATE_SPAN / 2, 'center': [gx, gy, gate_base + GATE_HEIGHT / 2]})
    occupied = [(gx, gy)]
    # Orange flare: rectangular zone 4-8 m from the starting-zone wall, before the gate; drawn
    # within +-3.5 m of the start-to-gate route so that it is a real obstacle.
    for _ in range(500):
        x = float(START_WALL_X + rng.uniform(*pool.ORANGE_ZONE))
        route_y = sy + (gy - sy) * (x - sx) / max(gx - sx, 1.)
        y = float(route_y + rng.uniform(-3.5, 3.5))
        if _separated((x, y), occupied, 1.5) and np.hypot(x - sx, y - sy) > 2.5:
            break
    occupied.append((x, y))
    props.append({'name': 'orange_flare', 'kind': 'orange_flare', 'x': x, 'y': y, 'z': floor_z(x, y),
                  'height': ORANGE_FLARE_HEIGHT, 'radius': ORANGE_FLARE_DIAMETER / 2,
                  'center': [x, y, floor_z(x, y) + ORANGE_FLARE_HEIGHT / 2]})
    # Target zone (green mat, 8 m x 2 m) near the far wall, long side along the pool.
    mat_x = float(START_WALL_X + pool.MAT_CENTRE_DISTANCE + rng.uniform(-.3, .3))
    mat_y = float(pool.MAT_CENTRE_Y + rng.uniform(-1.5, 1.5))
    mat_yaw = float(rng.uniform(-.05, .05))
    target_zone = {'center': [mat_x, mat_y], 'yaw': mat_yaw, 'length': MAT_LENGTH, 'width': MAT_WIDTH,
                   'z': floor_z(mat_x, mat_y) + .006}
    # Coloured task flares: "anywhere within the main arena"; Figure 5 draws them in one hatched
    # band between the gate line and the target zone, spread along the pool. Here: around the
    # three drawn spots (colours shuffled), +-2.5 m along the pool, anywhere across the band.
    golf_balls = []
    spots = [pool.FLARE_FIGURE_SPOTS[i] for i in rng.permutation(3)]
    for kind, (spot_x, spot_along) in zip(['red_flare', 'yellow_flare', 'blue_flare'], spots):
        for _ in range(800):
            x = float(START_WALL_X + np.clip(spot_x + rng.uniform(-1.5, 1.5), *pool.FLARE_BAND))
            y = float(pool.Y_HALF - spot_along + rng.uniform(-2.5, 2.5))
            if _separated((x, y), occupied, 1.6) and np.hypot(x - gx, y - gy) > 2.2:
                break
        occupied.append((x, y))
        base = floor_z(x, y)
        props.append({'name': kind, 'kind': kind, 'x': x, 'y': y, 'z': base, 'height': TASK_FLARE_HEIGHT,
                      'radius': TASK_FLARE_DIAMETER / 2, 'center': [x, y, base + TASK_FLARE_HEIGHT / 2]})
        rest = base + TEE_TOP + math.sqrt(GOLF_BALL_RADIUS ** 2 - TEE_RADIUS ** 2)
        golf_balls.append({'name': 'golf_ball_' + kind.split('_')[0], 'flare': kind, 'x': x, 'y': y, 'z': rest,
                           'rest_z': rest})
    # Four drums on the mat: one blue, three red, pinger in one random red drum.
    blue = int(rng.integers(4))
    pinger = int(rng.choice([i for i in range(4) if i != blue]))
    rotation = yaw_matrix(mat_yaw)[:2, :2]
    slots = np.array([-3., -1., 1., 3.]) + rng.uniform(-.25, .25, 4)
    for i, along in enumerate(slots):
        across = float(rng.uniform(-.35, .35))
        x, y = np.array([mat_x, mat_y]) + rotation @ np.array([across, along])
        x, y = float(x), float(y)
        kind = 'blue_drum' if i == blue else 'red_drum'
        base = floor_z(x, y)
        props.append({'name': 'blue_drum' if kind == 'blue_drum' else 'red_drum_%d' % i, 'kind': kind, 'x': x, 'y': y,
                      'z': base, 'pitch': 0., 'height': DRUM_DEPTH, 'radius': DRUM_RADIUS,
                      'yaw': float(rng.uniform(-np.pi, np.pi)), 'center': [x, y, base + DRUM_DEPTH / 2],
                      'pinger': i == pinger})
    source = next(p for p in props if p.get('pinger'))
    # Surfacing Square: next to the qualification gates (venue), small placement scatter.
    sq_x = float(pool.SQUARE_CENTRE[0] + rng.uniform(-.4, .4))
    sq_y = float(pool.SQUARE_CENTRE[1] + rng.uniform(-.4, .4))
    square = {'name': 'surfacing_square', 'kind': 'surfacing_square', 'x': sq_x, 'y': sq_y, 'z': 0.,
              'yaw': float(rng.uniform(-.1, .1)), 'size': SQUARE_SIZE}
    props.append(square)
    # The three qualification gates stay in the water at the shallow end (Figure 5).
    for i, lane_x in enumerate(pool.QUAL_LANES_X):
        props.append(_qualification_gate('qualification_gate_%d' % i, lane_x, pool.Y_HALF - pool.QUAL_GATE_DISTANCE))
    order = flare_order if flare_order else FLARE_ORDERS[int(rng.integers(len(FLARE_ORDERS)))]
    # Manufacturer tolerance of the ULB-362B/45 is +-1 kHz: each layout draws a unit frequency.
    pinger_frequency = float(PINGER_FREQUENCY + rng.uniform(-900., 900.))
    if order not in FLARE_ORDERS:
        raise ValueError('flare_order must be a permutation of R-Y-B, e.g. R-B-Y')
    if extra_obstacle:
        start, end = np.array([gx, gy]), np.array([mat_x, mat_y])
        others = [(p['x'], p['y']) for p in props if p['kind'] not in ('gate', 'surfacing_square', 'qualification_gate')]
        for _ in range(500):
            f = float(rng.uniform(.35, .65))
            point = start + f * (end - start)
            normal = np.array([-(end - start)[1], (end - start)[0]]) / np.linalg.norm(end - start)
            point = point + normal * float(rng.uniform(-.4, .4))
            x, y = float(point[0]), float(point[1])
            if _separated((x, y), others, 1.4) and np.hypot(x - gx, y - gy) > 2.5 and x < mat_x - MAT_WIDTH / 2 - 1.5:
                break
        base = floor_z(x, y)
        props.append({'name': 'unknown_obstacle', 'kind': 'unknown_obstacle', 'x': x, 'y': y, 'z': base,
                      'height': -base - .05, 'radius': UNKNOWN_OBSTACLE_RADIUS, 'center': [x, y, base / 2]})
    light = pool.START_ZONE_CENTRE + pool.TOPSIDE_LIGHT_OFFSET[:2]
    return {'seed': seed, 'profile': profile, 'rulebook': RULEBOOK, 'spawn': SPAWN.tolist(), 'spawn_yaw': 0.,
            'nominal_yaw': 0., 'props': props, 'golf_balls': golf_balls, 'target_zone': target_zone,
            'surfacing_square': square, 'flare_order': order, 'pinger_position': [source['x'], source['y'], source['z'] + .06],
            'pinger_frequency_hz': pinger_frequency, 'pinger_drum': source['name'],
            'payload_ball': {'name': 'payload_ball', 'radius': PAYLOAD_BALL_RADIUS, 'mass': PAYLOAD_BALL_MASS},
            'topside_light': {'position': [float(light[0]), float(light[1]), float(pool.TOPSIDE_LIGHT_OFFSET[2])],
                              'direction': [1., 0., 0.], 'colour': 'green', 'half_angle_deg': 60.},
            'start_wall_x': START_WALL_X,
            'pool': {'rulebook': pool.RULEBOOK_VERSION, 'size': [pool.POOL_LENGTH, pool.POOL_WIDTH],
                     'depth': [pool.SHALLOW_DEPTH, pool.DEEP_DEPTH]}}


# ── SDF construction helpers ─────────────────────────────────────────────────
def _el(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})
    if text is not None:
        node.text = str(text)
    return node


def _material(parent, rgba):
    material = _el(parent, 'material')
    _el(material, 'ambient', rgba)
    _el(material, 'diffuse', rgba)
    return material


def _shape(link, name, geometry, pose='0 0 0 0 0 0', rgba=None, visual=True, collision=True, mu=None):
    for kind, enabled in (('visual', visual), ('collision', collision)):
        if not enabled:
            continue
        # SDF requires names to be distinct within a link, including the
        # visual and collision of the same ball or prop.
        element_name = name + '_visual' if kind == 'visual' and collision else name
        node = _el(link, kind, name=element_name)
        _el(node, 'pose', pose)
        geo = _el(node, 'geometry')
        shape, params = geometry
        g = _el(geo, shape)
        for key, value in params.items():
            _el(g, key, value)
        if kind == 'visual' and rgba:
            _material(node, rgba)
        if kind == 'collision' and mu is not None:
            friction = _el(_el(_el(node, 'surface'), 'friction'), 'ode')
            _el(friction, 'mu', mu)
            _el(friction, 'mu2', mu)


def _mesh_visual(link, uri, scale, pose, rgba=None):
    node = _el(link, 'visual', name='mesh')
    _el(node, 'pose', pose)
    mesh = _el(_el(node, 'geometry'), 'mesh')
    _el(mesh, 'uri', uri)
    _el(mesh, 'scale', ' '.join(str(v) for v in scale))
    if rgba:
        _material(node, rgba)


def _static_model(name, pose):
    model = ET.Element('model', {'name': name})
    _el(model, 'static', 'true')
    _el(model, 'pose', pose)
    return model, _el(model, 'link', name='link')


def _ball_model(name, pose, radius, mass, rgba, mu=.7, linear_drag=.003):
    model = ET.Element('model', {'name': name})
    _el(model, 'pose', pose)
    link = _el(model, 'link', name='link')
    inertial = _el(link, 'inertial')
    _el(inertial, 'mass', mass)
    inertia = _el(inertial, 'inertia')
    i = .4 * mass * radius * radius
    for key, value in (('ixx', i), ('iyy', i), ('izz', i), ('ixy', 0), ('ixz', 0), ('iyz', 0)):
        _el(inertia, key, value)
    _shape(link, 'sphere', ('sphere', {'radius': radius}), rgba=rgba, mu=mu)
    plugin = _el(model, 'plugin', filename='SauvcHydrodynamicBody', name='sauvc::HydrodynamicBody')
    for key, value in (('link_name', 'link'), ('radius', radius), ('fluid_density', 1000), ('surface_z', 0.),
                       ('drag_coefficient', .47), ('linear_drag', linear_drag), ('angular_drag', 2e-5)):
        _el(plugin, key, value)
    return model


def drum_model(prop, colour_drums=True):
    x, y, z, yaw, pitch = prop['x'], prop['y'], prop['z'], prop.get('yaw', 0.), prop.get('pitch', 0.)
    model, link = _static_model(prop['name'], f'{x} {y} {z} 0 {pitch} {yaw}')
    rgba = COLOURS[prop['kind']] if colour_drums else None
    _mesh_visual(link, 'model://competition_pool_model/meshes/%s.dae' % prop['kind'],
                 [.6 / .609592, .3 / .310075, .6 / .609592], '0 0 .0024 %f 0 0' % (np.pi / 2), rgba)
    # Accessible interior: floor disc + 24 wall staves (inner radius 0.288 m).
    _shape(link, 'floor', ('cylinder', {'radius': DRUM_RADIUS, 'length': DRUM_FLOOR}),
           pose=f'0 0 {DRUM_FLOOR / 2} 0 0 0', visual=False, mu=.8)
    n = 24
    chord = 2 * DRUM_RADIUS * math.sin(math.pi / n) * 1.06
    for i in range(n):
        a = 2 * math.pi * i / n
        r = DRUM_RADIUS - DRUM_WALL / 2
        _shape(link, 'wall_%02d' % i, ('box', {'size': f'{DRUM_WALL} {chord:.4f} {DRUM_DEPTH}'}),
               pose=f'{r * math.cos(a):.4f} {r * math.sin(a):.4f} {DRUM_DEPTH / 2} 0 0 {a:.4f}', visual=False, mu=.8)
    if prop.get('pinger'):
        # Visual pinger housing only (3.3 cm x 10 cm); no unique colour marker.
        _shape(link, 'pinger_housing', ('cylinder', {'radius': .0165, 'length': .10}),
               pose=f'{.18} 0 {DRUM_FLOOR + .05} 0 0 0', rgba='.15 .15 .15 1', collision=False)
    return model


def task_flare_model(prop):
    x, y, z = prop['x'], prop['y'], prop['z']
    model, link = _static_model(prop['name'], f'{x} {y} {z} 0 0 0')
    rgba = COLOURS[prop['kind']]
    _shape(link, 'base', ('cylinder', {'radius': .06, 'length': .02}), pose='0 0 .01 0 0 0', rgba='.2 .2 .2 1')
    _shape(link, 'rod', ('cylinder', {'radius': TASK_FLARE_DIAMETER / 2, 'length': TASK_FLARE_HEIGHT}),
           pose=f'0 0 {TASK_FLARE_HEIGHT / 2} 0 0 0', rgba=rgba)
    _shape(link, 'tee', ('cylinder', {'radius': TEE_RADIUS, 'length': .01}), pose=f'0 0 {TEE_TOP - .005} 0 0 0',
           rgba=rgba, mu=.9)
    return model


def unknown_obstacle_model(prop):
    """Stress test only: grey column from the floor to just below the surface."""
    x, y, z = prop['x'], prop['y'], prop['z']
    model, link = _static_model(prop['name'], f'{x} {y} {z} 0 0 0')
    _shape(link, 'column', ('cylinder', {'radius': prop['radius'], 'length': prop['height']}),
           pose=f"0 0 {prop['height'] / 2} 0 0 0", rgba='.45 .45 .47 1')
    return model


def orange_flare_model(prop):
    x, y, z = prop['x'], prop['y'], prop['z']
    model, link = _static_model(prop['name'], f'{x} {y} {z} 0 0 0')
    scale = [ORANGE_FLARE_DIAMETER / .295, ORANGE_FLARE_HEIGHT / 1.62, ORANGE_FLARE_DIAMETER / .295]
    _mesh_visual(link, 'model://competition_pool_model/meshes/orange_flare.dae', scale, '0 0 0 %f 0 0' % (np.pi / 2))
    _shape(link, 'cylinder', ('cylinder', {'radius': ORANGE_FLARE_DIAMETER / 2, 'length': ORANGE_FLARE_HEIGHT}),
           pose=f'0 0 {ORANGE_FLARE_HEIGHT / 2} 0 0 0', visual=False)
    return model


def gate_model(prop):
    x, y, z, yaw = prop['x'], prop['y'], prop['z'], prop['yaw']
    model, link = _static_model(prop['name'], f'{x} {y} {z} 0 0 {yaw}')
    _mesh_visual(link, 'model://competition_pool_model/meshes/gate.dae', [1.5 / 1.42, 1.5 / 1.05995, 1.],
                 '0 0 0 %f 0 %f' % (np.pi / 2, np.pi / 2))
    half, post = GATE_SPAN / 2, GATE_POST
    for sign, side in ((-1, 'right'), (1, 'left')):
        _shape(link, 'post_' + side, ('box', {'size': f'.04 {post} {GATE_HEIGHT}'}),
               pose=f'0 {sign * half} {GATE_HEIGHT / 2} 0 0 0', visual=False)
        _shape(link, 'foot_' + side, ('box', {'size': f'1.24 {post} .03'}), pose=f'0 {sign * half} .015 0 0 0', visual=False)
    _shape(link, 'top_bar', ('box', {'size': f'.04 {GATE_SPAN + post} .042'}), pose=f'0 0 {GATE_HEIGHT + .01} 0 0 0', visual=False)
    _shape(link, 'bottom_bar', ('box', {'size': f'.04 {GATE_SPAN + post} .03'}), pose='0 0 .015 0 0 0', visual=False)
    return model


def qualification_gate_model(prop):
    """Rulebook 2027.3.2 qualification gate: 150 cm wide, ~100 cm deep, hanging from the surface,
    orange markings on the port and starboard sides. The three sides that must not be
    touched are the two posts and the bottom bar; the top is a float line at the surface."""
    model, link = _static_model(prop['name'], f"{prop['x']} {prop['y']} 0 0 0 {prop.get('yaw', 0.)}")
    half = (QUAL_GATE_WIDTH + QUAL_POST) / 2
    outer = QUAL_GATE_WIDTH + 2 * QUAL_POST
    _shape(link, 'float_line', ('box', {'size': f'.03 {outer} .03'}), pose='0 0 -.015 0 0 0', rgba='.95 .85 .1 1')
    for sign, side in ((-1, 'starboard'), (1, 'port')):
        _shape(link, 'post_' + side, ('box', {'size': f'{QUAL_POST} {QUAL_POST} {QUAL_GATE_DEPTH}'}),
               pose=f'0 {sign * half} {-QUAL_GATE_DEPTH / 2} 0 0 0', rgba=COLOURS['qual_post'])
    _shape(link, 'bottom_bar', ('box', {'size': f'{QUAL_POST} {outer} {QUAL_POST}'}),
           pose=f'0 0 {-QUAL_GATE_DEPTH + QUAL_POST / 2} 0 0 0', rgba='.9 .9 .9 1')
    return model


def surfacing_square_model(square):
    model, link = _static_model(square['name'], f"{square['x']} {square['y']} 0 0 0 {square['yaw']}")
    half = SQUARE_SIZE / 2
    for name, pose in (('tube_px', f'{half} 0 0 {np.pi / 2} 0 0'), ('tube_nx', f'{-half} 0 0 {np.pi / 2} 0 0'),
                       ('tube_py', f'0 {half} 0 0 {np.pi / 2} 0'), ('tube_ny', f'0 {-half} 0 0 {np.pi / 2} 0')):
        _shape(link, name, ('cylinder', {'radius': SQUARE_TUBE_RADIUS, 'length': SQUARE_SIZE + 2 * SQUARE_TUBE_RADIUS}),
               pose=pose, rgba=COLOURS['square_tube'])
    index = 0
    for mx in (-half, 0., half):
        for my in (-half, 0., half):
            if mx == 0. and my == 0.:
                continue
            _shape(link, 'marker_%d' % index, ('cylinder', {'radius': .04, 'length': .12}),
                   pose=f'{mx} {my} {-SQUARE_MARKER_DEPTH} 0 0 0', rgba=COLOURS['square_marker'])
            _shape(link, 'line_%d' % index, ('cylinder', {'radius': .003, 'length': SQUARE_MARKER_DEPTH - .06}),
                   pose=f'{mx} {my} {-(SQUARE_MARKER_DEPTH - .06) / 2} 0 0 0', rgba='.3 .3 .3 1', collision=False)
            index += 1
    return model


def mat_model(zone):
    cx, cy = zone['center']
    # The pool floor slopes along y (pool length): tilt the mat about x where it lies on the slope.
    model, link = _static_model('target_mat', f"{cx} {cy} {zone['z']} {floor_pitch(cy)} 0 {zone['yaw']}")
    _shape(link, 'mat', ('box', {'size': f"{zone['width']} {zone['length']} .004"}), rgba=COLOURS['mat'], collision=False)
    return model


def payload_ball_pose(layout):
    yaw = layout.get('spawn_yaw', 0.)
    return np.asarray(layout['spawn']) + yaw_matrix(yaw) @ tcp_base(.001, magnetic=True)


POOL_MODEL_NAME = 'competition_pool_model'      # name the referee uses for floor / wall contacts


def topside_light_model(light):
    """Team top-side green signal light in the starting zone (single tether allowed, rule 10.4).
    Gazebo shows the housing; the ON/OFF glow is rendered by the simulated camera chain
    (water_effects) from /sim/topside_light, as a real camera sees an underwater lamp."""
    x, y, z = light['position']
    model, link = _static_model('topside_green_light', f'{x} {y} {z} 0 {math.pi / 2} 0')
    _shape(link, 'housing', ('cylinder', {'radius': .05, 'length': .12}), rgba='.15 .15 .16 1', collision=False)
    _shape(link, 'lens', ('cylinder', {'radius': .045, 'length': .01}), pose='0 0 .062 0 0 0',
           rgba=COLOURS['topside_light'], collision=False)
    _shape(link, 'tether', ('cylinder', {'radius': .006, 'length': -z}), pose=f'{z / 2} 0 0 0 {math.pi / 2} 0',
           rgba='.1 .1 .1 1', collision=False)
    return model


def write_world(base_world, model_root, output, layout, colour_drums=True, robot_sdf=None,
                camera_profile='default', robot_pose=None, floor_texture='original', light_scale=1.0):
    """Write the task world: competition pool model + lights + physical props (+ robot).

    base_world: worlds/sauvc_2027.world (systems, scene, light). The pool is the generated
    model `sauvc_pool_2027` (scripts/generate_pool_model.py), included under the name
    `competition_pool_model` (referee contact names). camera_profile='ci' disables shadows
    (software rendering); floor_texture='plain' (untextured floor) and light_scale are
    explicit stress-test options.
    """
    tree = ET.parse(base_world)
    world = tree.getroot().find('world')
    for old in world.findall('include'):
        # a legacy base world (worlds/pool.world) includes the v3 pool: exactly one pool is kept
        if any(name in (old.findtext('uri') or '') for name in ('competition_pool_model', 'sauvc_pool_2027')):
            world.remove(old)
    include = _el(world, 'include')
    _el(include, 'uri', 'model://sauvc_pool_2027' + ('_plain' if floor_texture == 'plain' else ''))
    _el(include, 'name', POOL_MODEL_NAME)
    _el(include, 'pose', '0 0 0 0 0 0')
    if light_scale != 1.0:
        for light in world.iter('light'):
            diffuse = light.find('diffuse')
            if diffuse is not None:
                values = [float(v) for v in diffuse.text.split()]
                diffuse.text = ' '.join(str(min(1., v * light_scale)) for v in values[:3]) + ' 1'
        ambient = world.find('scene/ambient')
        if ambient is not None:
            values = [float(v) for v in ambient.text.split()]
            ambient.text = ' '.join(str(min(1., v * light_scale)) for v in values[:3]) + ' 1'
    for plugin in world.findall('plugin'):
        if 'sensors' in plugin.get('filename', ''):
            engine = plugin.find('render_engine')
            if engine is not None:
                engine.text = 'ogre2'
    if camera_profile == 'ci':
        world.find('scene/shadows').text = 'false'
        for light in world.iter('light'):
            if light.find('cast_shadows') is not None:
                light.find('cast_shadows').text = 'false'
    tracked = []
    for prop in layout['props']:
        kind = prop['kind']
        if kind in ('red_drum', 'blue_drum'):
            world.append(drum_model(prop, colour_drums))
        elif kind in ('red_flare', 'yellow_flare', 'blue_flare'):
            world.append(task_flare_model(prop))
        elif kind == 'orange_flare':
            world.append(orange_flare_model(prop))
        elif kind == 'gate':
            world.append(gate_model(prop))
        elif kind == 'qualification_gate':
            world.append(qualification_gate_model(prop))
        elif kind == 'surfacing_square':
            world.append(surfacing_square_model(prop))
        elif kind == 'unknown_obstacle':
            world.append(unknown_obstacle_model(prop))
    if layout.get('target_zone'):
        world.append(mat_model(layout['target_zone']))
    if layout.get('topside_light'):
        world.append(topside_light_model(layout['topside_light']))
    for ball in layout.get('golf_balls', []):
        world.append(_ball_model(ball['name'], f"{ball['x']} {ball['y']} {ball['z'] + .0005} 0 0 0",
                                 GOLF_BALL_RADIUS, GOLF_BALL_MASS, COLOURS['golf_ball'], mu=.6))
        tracked.append(ball['name'])
    if layout.get('payload_ball'):
        p = payload_ball_pose(layout)
        world.append(_ball_model('payload_ball', f'{p[0]} {p[1]} {p[2]} 0 0 0', PAYLOAD_BALL_RADIUS,
                                 PAYLOAD_BALL_MASS, COLOURS['payload_ball'], mu=.8, linear_drag=.005))
        tracked.append('payload_ball')
    monitor = _el(world, 'plugin', filename='SauvcWorldMonitor', name='sauvc::WorldMonitor')
    _el(monitor, 'robot_model', 'auv')
    for name in tracked:
        _el(monitor, 'tracked_model', name)
    _el(monitor, 'topic', '/sauvc/world_state')
    _el(monitor, 'rate', 20)
    _el(monitor, 'clock_topic', '/sauvc/clock')
    _el(monitor, 'clock_rate', 100)
    if robot_sdf is not None:
        robot = ET.fromstring(robot_sdf)
        robot = robot.find('model') if robot.tag == 'sdf' else robot
        robot.set('name', 'auv')
        pose = robot.find('pose')
        if pose is None:
            pose = ET.SubElement(robot, 'pose')
        position = robot_pose if robot_pose is not None else layout['spawn']
        pose.text = '%f %f %f 0 0 %f' % (position[0], position[1], position[2], layout.get('spawn_yaw', 0.))
        world.append(robot)
    tree.write(output, encoding='unicode', xml_declaration=True)
    return output


# ── Analytic sensor geometry for sim_sensors (truth used ONLY to generate measurements) ──
def obstacle_columns(layout):
    """Vertical obstacle columns (centre_xy, radius, z_min, z_max) of all props."""
    columns = []
    for p in layout['props']:
        kind = p['kind']
        if kind == 'gate':
            normal = yaw_matrix(p['yaw']) @ np.array([1., 0., 0.])
            tangent = np.array([-normal[1], normal[0]])
            base = np.array([p['x'], p['y']])
            for sign in (-1, 1):
                columns.append((base + sign * GATE_SPAN / 2 * tangent, GATE_POST / 2, p['z'] + .03, p['z'] + GATE_HEIGHT))
            for s_ in np.arange(-GATE_SPAN / 2, GATE_SPAN / 2 + .01, .06):
                columns.append((base + s_ * tangent, .025, p['z'] + GATE_HEIGHT - .03, p['z'] + GATE_HEIGHT + .02))
                columns.append((base + s_ * tangent, .025, p['z'], p['z'] + .03))
        elif kind == 'qualification_gate':
            tangent = np.array([-math.sin(p.get('yaw', 0.)), math.cos(p.get('yaw', 0.))])
            base = np.array([p['x'], p['y']])
            for sign in (-1, 1):
                columns.append((base + sign * (QUAL_GATE_WIDTH + QUAL_POST) / 2 * tangent, QUAL_POST / 2,
                                -QUAL_GATE_DEPTH, 0.))
            for s_ in np.arange(-(QUAL_GATE_WIDTH + QUAL_POST) / 2, (QUAL_GATE_WIDTH + QUAL_POST) / 2 + .01, .05):
                columns.append((base + s_ * tangent, QUAL_POST / 2, -QUAL_GATE_DEPTH, -QUAL_GATE_DEPTH + QUAL_POST))
        elif kind == 'surfacing_square':
            rot = yaw_matrix(p['yaw'])[:2, :2]
            centre, half = np.array([p['x'], p['y']]), SQUARE_SIZE / 2
            for mx in (-half, 0., half):
                for my in (-half, 0., half):
                    if mx or my:
                        columns.append((centre + rot @ np.array([mx, my]), .04, -SQUARE_MARKER_DEPTH - .06,
                                        -SQUARE_MARKER_DEPTH + .06))
            for s_ in np.arange(-half, half + .01, .05):
                for corner in (np.array([s_, half]), np.array([s_, -half]), np.array([half, s_]), np.array([-half, s_])):
                    columns.append((centre + rot @ corner, SQUARE_TUBE_RADIUS, -SQUARE_TUBE_RADIUS, SQUARE_TUBE_RADIUS))
        else:
            columns.append((np.array([p['x'], p['y']]), p['radius'], p['z'], p['z'] + p['height']))
    return columns


def obstacle_cylinders(layout, z, half_height=0.):
    """Vertical obstacles intersecting the horizontal slice z +- half_height."""
    return [(c, r) for c, r, z0, z1 in obstacle_columns(layout) if z0 - half_height <= z <= z1 + half_height]


def horizontal_scan(position, rotation, layout, angles, maximum=6., rng=None, noise=.01, beam_width=math.radians(2.),
                    vertical_beam_width=math.radians(20.)):
    """Mechanically scanned obstacle sonar (Ping360-class head) on the vehicle.

    Each beam has a finite horizontal width (2 deg) and vertical width (20 deg): a
    prop column returns its near-surface range whenever part of it lies inside the
    beam - horizontally (thin posts/rods are not missed between beam centres) and
    vertically (a flare rod whose top is below the vehicle is still seen at range).
    Pool walls are planes intersected along the beam axis. Floor echoes are assumed
    removed by the sonar processing (range-vs-altitude gating) and are not simulated.
    """
    position = np.asarray(position, float)
    rng = np.random.default_rng() if rng is None else rng
    angles = np.asarray(angles, float)
    rotation = np.asarray(rotation, float)
    beams = rotation @ np.vstack([np.cos(angles), np.sin(angles), np.zeros_like(angles)])
    beam_dirs = beams[:2] / np.maximum(1e-9, np.linalg.norm(beams[:2], axis=0))
    beam_angles = np.arctan2(beam_dirs[1], beam_dirs[0])
    distance = np.full(len(angles), float(maximum))
    columns = obstacle_columns(layout)
    if columns:
        centres = np.array([c for c, _, _, _ in columns], float)
        radii = np.array([r for _, r, _, _ in columns], float)
        z0 = np.array([a for _, _, a, _ in columns], float)
        z1 = np.array([b for _, _, _, b in columns], float)
        rel = centres - position[:2]
        d = np.linalg.norm(rel, axis=1)
        surface = d - radii
        spread = np.maximum(surface, 0.) * math.tan(vertical_beam_width / 2)
        in_vertical = (z1 >= position[2] - spread) & (z0 <= position[2] + spread)
        outside = surface > .03
        bearing = np.arctan2(rel[:, 1], rel[:, 0])
        half = np.arcsin(np.clip(radii / np.maximum(d, 1e-9), 0., 1.)) + beam_width / 2
        diff = np.abs((beam_angles[:, None] - bearing[None, :] + np.pi) % (2 * np.pi) - np.pi)
        hit = (diff <= half[None, :]) & (outside & in_vertical)[None, :]
        ranges = np.where(hit, surface[None, :], np.inf)
        distance = np.minimum(distance, ranges.min(axis=1))
    for axis, limit in [(0, -POOL_X), (0, POOL_X), (1, -POOL_Y), (1, POOL_Y)]:
        component = beam_dirs[axis]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(np.abs(component) > 1e-8, (limit - position[axis]) / component, np.inf)
        t = np.where(t > .03, t, np.inf)
        distance = np.minimum(distance, t)
    return np.clip(distance + rng.normal(0, noise, len(angles)), .05, maximum)


def _drum_intersection(origin, direction, prop):
    """Nearest hit of a ray with an open drum: rim top, inner floor, outer wall."""
    centre = np.array([prop['x'], prop['y']])
    base, top = prop['z'] + DRUM_FLOOR, prop['z'] + DRUM_DEPTH
    best = None
    if abs(direction[2]) > 1e-6:
        for height, r_min, r_max in ((top, DRUM_RADIUS - DRUM_WALL, DRUM_RADIUS), (base, 0., DRUM_RADIUS - DRUM_WALL)):
            t = (height - origin[2]) / direction[2]
            if t > 1e-4:
                point = origin + t * direction
                r = np.linalg.norm(point[:2] - centre)
                if r_min <= r <= r_max and (best is None or t < best):
                    if height == base:
                        # The inner floor is reachable only if the ray enters through the opening.
                        t_top = (top - origin[2]) / direction[2]
                        if t_top > 0 and np.linalg.norm((origin + t_top * direction)[:2] - centre) > DRUM_RADIUS - DRUM_WALL:
                            continue
                    best = t
    # Outer wall (vertical cylinder) for oblique rays.
    q = origin[:2] - centre
    a = direction[:2] @ direction[:2]
    if a > 1e-9:
        b = q @ direction[:2]
        disc = b * b - a * (q @ q - DRUM_RADIUS ** 2)
        if disc >= 0:
            t = (-b - math.sqrt(disc)) / a
            if t > 1e-4 and prop['z'] <= origin[2] + t * direction[2] <= top and (best is None or t < best):
                best = t
    return best


def bottom_returns(position, rotation, optical_rotation, mount, rng=None, layout=None, noise=.004):
    """Down-looking range returns in the down-camera optical frame (floor and drums)."""
    rng = np.random.default_rng() if rng is None else rng
    origin = np.asarray(position, float) + np.asarray(rotation) @ np.asarray(mount)
    r = np.asarray(rotation) @ np.asarray(optical_rotation)
    drums = [p for p in (layout or {}).get('props', []) if p['kind'] in ('red_drum', 'blue_drum')]
    points = []
    for u in (-.28, 0, .28):
        for v in (-.28, 0, .28):
            ray = np.array([u, v, 1.])
            ray /= np.linalg.norm(ray)
            direction = r @ ray
            try:
                distance, _ = floor_intersection(origin, direction)
            except ValueError:
                continue
            for prop in drums:
                hit = _drum_intersection(origin, direction, prop)
                if hit is not None and hit < distance:
                    distance = hit
            points.append(ray * (distance + rng.normal(0, noise)))
    return np.array(points)


def private_copy(layout):
    """Deep copy for simulator-only consumers."""
    return copy.deepcopy(layout)
