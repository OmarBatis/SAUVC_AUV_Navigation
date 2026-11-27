"""SAUVC 2027 competition pool and venue layout (SIMULATION ONLY: simulator geometry).

Source: SAUVC 2027 rulebook v2027.4.1 (23 Nov 2026), "The Arena", Figure 5 (top and side
views), https://sauvc.org/rulebook/ and https://github.com/sauvc/rulebook (img/arena-2027.png).

  * Olympic pool 50 m x 25 m. Three qualification arenas (lanes) along a 10 m strip at the
    shallow end, starting points on the end wall, qualification gates ~10 m out.
  * Side view: 1.28 m deep for the first 1.8 m from the shallow end wall, sloping over
    17.5 m to 2.0 m, then flat 2.0 m (the main arena).
  * Main arena (28 m): starting zone (140 x 140 cm) at the starting-zone side wall, orange
    flare zone 4-8 m from that wall, navigation gate line ~12 m from it, coloured flares
    between the gate line and the target zone, target zone (8 x 2 m green mat, 4 drums)
    near the far wall, Surfacing Square (200 x 200 cm) next to the qualification gates.
  * The rulebook dimensions carry +-5 % (section "Others"); the figure is not to scale, so
    lateral positions below are read from the drawing and are site-survey ASSUMPTIONS.

World frame of the simulator (z up, water surface z = 0):
  x  across the pool's 25 m width, from the starting-zone side wall (x = -12.5) to the far
     wall (x = +12.5): the direction the vehicle swims from the starting zone to the gate;
  y  along the 50 m length, shallow (qualification) end wall at y = +25, deep end y = -25.
The vehicle software works in its own start frame (origin at the start pose, x toward the
gate); `start_frame_priors` turns this venue into the arena priors of config/autonomy.yaml.
"""
import math

import numpy as np

RULEBOOK_VERSION = '2027.4.1'
RULEBOOK = 'SAUVC 2027 rulebook v2027.4.1 (updated 23 Nov 2026), Figure 5; accessed 27 Nov 2026'

# ── Pool shell ───────────────────────────────────────────────────────────────
POOL_WIDTH, POOL_LENGTH = 25.0, 50.0
X_HALF, Y_HALF = POOL_WIDTH / 2, POOL_LENGTH / 2      # inner wall faces at x = +-12.5, y = +-25
WALL_THICKNESS = .30
SHALLOW_DEPTH, DEEP_DEPTH = 1.28, 2.00
SHALLOW_FLAT, SLOPE_LENGTH = 1.80, 17.50              # from the shallow end wall [m]
Y_SLOPE_TOP = Y_HALF - SHALLOW_FLAT                   # +23.2: slope starts (1.28 m)
Y_SLOPE_BOTTOM = Y_SLOPE_TOP - SLOPE_LENGTH           # +5.7: slope ends (2.00 m)
SLOPE = (DEEP_DEPTH - SHALLOW_DEPTH) / SLOPE_LENGTH   # 0.0411 (2.36 deg)
LANE_WIDTH = 2.5                                      # lane-line spacing across the 25 m width
LANE_LINE_WIDTH, LANE_LINE_END_GAP, LANE_T_LENGTH = .25, 2.0, 1.0    # FINA floor markings

# ── Venue layout read from Figure 5 (ASSUMPTIONS: survey the real arena) ──────
START_WALL_X = -X_HALF
START_ZONE_SIZE = 1.40
START_ZONE_CENTRE = np.array([-X_HALF + 1.00, -6.50])   # 0.3 m gap to the wall; 31.5 m from the shallow end
GATE_LINE_DISTANCE = 12.0                               # gate line from the starting-zone side wall
ORANGE_ZONE = (4.0, 8.0)                                # orange flare zone from that wall
# Figure 5 is not to scale (22.7 px/m across the pool, 15.9 px/m along it; the "~4/~8/~12 m"
# labels sit at 3.5/6.9/9.6 m of the 25 m width). Distances across the pool are read with the
# scale anchored at the labelled gate line (~12 m) and the far wall (25 m), so the drawn gap
# between the gate line and the flare band is kept.
FLARE_BAND = (14.4, 19.3)                               # coloured flares: Figure 5 hatched band (from that wall)
# Flares as drawn in Figure 5 (distance from the starting-zone wall, distance from the shallow
# end): yellow, red, blue. The scenario draws the three flares around these spots (colours
# shuffled, +-2.5 m along the pool, inside the band) - the same area as at the competition.
FLARE_FIGURE_SPOTS = ((17.9, 22.7), (18.2, 36.7), (16.1, 44.3))
LANE_LINES = 8                                          # dark lane lines (2022 aerial photo): 8 lanes of 2.5 m
MAT_CENTRE_DISTANCE = 22.3                              # mat centre line from the starting-zone wall
MAT_CENTRE_Y = -1.0                                     # 26 m from the shallow end (drawing)
SQUARE_CENTRE = np.array([-X_HALF + 6.9, Y_HALF - 11.2])  # next to the qualification gates
QUAL_LANES_X = (-X_HALF + 2.6, -X_HALF + 12.0, -X_HALF + 22.5)   # lane centres (starting points)
QUAL_GATE_DISTANCE = 10.0                               # from the qualification start wall (y = +25)
MAIN_ARENA_Y = (-24.0, 14.5)                            # main-arena extent along the pool (lateral)
TOPSIDE_LIGHT_OFFSET = np.array([-.50, .45, -.35])      # green lamp: back corner of the starting zone, 35 cm deep


def floor_depth(y):
    """Water depth [m] at position y along the pool (positive down)."""
    y = np.asarray(y, float)
    depth = SHALLOW_DEPTH + (Y_SLOPE_TOP - y) * SLOPE
    return np.clip(depth, SHALLOW_DEPTH, DEEP_DEPTH) if depth.ndim else float(np.clip(depth, SHALLOW_DEPTH, DEEP_DEPTH))


def floor_z(x, y=0.):
    """Floor height (world z, negative) at (x, y)."""
    return -floor_depth(y)


def floor_slope_dz_dy(y):
    """d(floor z)/dy: the floor rises toward the shallow end (+y) on the slope."""
    return SLOPE if Y_SLOPE_BOTTOM < y < Y_SLOPE_TOP else 0.


def floor_pitch(y):
    """Rotation about +x [rad] that tilts a level object to the floor at y (for visuals)."""
    return math.atan(floor_slope_dz_dy(y))


def floor_segments():
    """Floor planes: (point, unit normal, (y_min, y_max)); each spans x in [-X_HALF, X_HALF]."""
    n = np.array([0., -SLOPE, 1.])
    n /= np.linalg.norm(n)
    return [(np.array([0., (Y_SLOPE_TOP + Y_HALF) / 2, -SHALLOW_DEPTH]), np.array([0., 0., 1.]), (Y_SLOPE_TOP, Y_HALF)),
            (np.array([0., Y_SLOPE_TOP, -SHALLOW_DEPTH]), n, (Y_SLOPE_BOTTOM, Y_SLOPE_TOP)),
            (np.array([0., (Y_SLOPE_BOTTOM - Y_HALF) / 2, -DEEP_DEPTH]), np.array([0., 0., 1.]), (-Y_HALF, Y_SLOPE_BOTTOM))]


def floor_intersection(origin, direction):
    """Nearest floor hit of a ray (distance, point); ValueError if it misses the floor."""
    origin, direction = np.asarray(origin, float), np.asarray(direction, float)
    best = None
    for point, normal, (y0, y1) in floor_segments():
        denominator = float(normal @ direction)
        if abs(denominator) < 1e-9:
            continue
        t = float(normal @ (point - origin)) / denominator
        if t <= 0:
            continue
        hit = origin + t * direction
        if y0 - 1e-6 <= hit[1] <= y1 + 1e-6 and abs(hit[0]) <= X_HALF + 1e-6 and (best is None or t < best[0]):
            best = (t, hit)
    if best is None:
        raise ValueError('Ray misses the pool floor')
    return best


def floor_intersections(origin, directions):
    """Vectorised nearest floor distance for many rays (inf where none)."""
    origin = np.asarray(origin, float)
    directions = np.asarray(directions, float)
    best = np.full(len(directions), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        for point, normal, (y0, y1) in floor_segments():
            denominator = directions @ normal
            t = (normal @ (point - origin)) / denominator
            y = origin[1] + t * directions[:, 1]
            x = origin[0] + t * directions[:, 0]
            ok = (t > 1e-6) & (y >= y0 - 1e-6) & (y <= y1 + 1e-6) & (np.abs(x) <= X_HALF + 1e-6)
            best = np.where(ok & (t < best), t, best)
    return best


def wall_limits():
    """(x_min, x_max, y_min, y_max) of the inner wall faces."""
    return (-X_HALF, X_HALF, -Y_HALF, Y_HALF)


def lane_line_x():
    """Lane line centres across the width: 8 lines 2.5 m apart, the outer ones 3.75 m from the
    long walls (SAUVC 2022 aerial photo of the competition pool)."""
    return [LANE_WIDTH * (i - (LANE_LINES - 1) / 2) for i in range(LANE_LINES)]


def inside_pool(xy, margin=0.):
    return abs(xy[0]) <= X_HALF - margin and abs(xy[1]) <= Y_HALF - margin


# ── Start frame (what the vehicle software knows) ────────────────────────────
def to_start_frame(xy, start_xy, start_yaw=0.):
    c, s = math.cos(start_yaw), math.sin(start_yaw)
    d = np.asarray(xy, float) - np.asarray(start_xy, float)
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])


def start_frame_priors(start_xy=None, start_yaw=0.):
    """Arena priors in the vehicle's start frame (pool-aligned odometry: x toward the gate).

    These are the published-layout values a team measures on site (rulebook text, Figure 5,
    practice-round survey); none of the randomized prop placements is included."""
    start = START_ZONE_CENTRE if start_xy is None else np.asarray(start_xy, float)
    corners = [to_start_frame(c, start, start_yaw) for c in
               ((-X_HALF, -Y_HALF), (X_HALF, -Y_HALF), (X_HALF, Y_HALF), (-X_HALF, Y_HALF))]
    xs, ys = [c[0] for c in corners], [c[1] for c in corners]
    wall = START_WALL_X
    spots_y = [Y_HALF - along for _, along in FLARE_FIGURE_SPOTS]
    band_y = [min(spots_y) - 3. - start[1], max(spots_y) + 3. - start[1]]
    knots = np.arange(-Y_HALF, Y_HALF + 1e-9, 1.0)
    r = lambda v: round(float(v), 3)
    return {
        'pool_bounds': [r(min(xs)), r(max(xs)), r(min(ys)), r(max(ys))],
        'arena_gate_line_x': r(wall + GATE_LINE_DISTANCE - start[0]),
        'arena_flare_band_x': [r(wall + FLARE_BAND[0] - start[0]), r(wall + FLARE_BAND[1] - start[0])],
        'arena_flare_band_y': [r(band_y[0]), r(band_y[1])],
        'arena_target_zone_xy': [r(wall + MAT_CENTRE_DISTANCE - start[0]), r(MAT_CENTRE_Y - start[1])],
        'arena_surfacing_square_xy': [r(SQUARE_CENTRE[0] - start[0]), r(SQUARE_CENTRE[1] - start[1])],
        'arena_orange_zone_x': [r(wall + ORANGE_ZONE[0] - start[0]), r(wall + ORANGE_ZONE[1] - start[0])],
        'arena_topside_xy': [r(v) for v in to_start_frame(start + TOPSIDE_LIGHT_OFFSET[:2], start, start_yaw)],
        # Surveyed floor profile along the pool LENGTH = start-frame y (slope toward the
        # qualification end): depth at y_start = y_world - start_y.
        'floor_profile_axis': 'y',
        'floor_profile_s': [round(float(k - start[1]), 3) for k in knots],
        'floor_profile_depth': [round(float(floor_depth(k)), 4) for k in knots],
    }


def qualification_start(lane=1):
    """Qualification lane `lane` (0..2): start pose against the end wall, facing down the lane."""
    x = QUAL_LANES_X[int(lane) % 3]
    return np.array([x, Y_HALF]), -math.pi / 2


def floor_profile_start_frame(start_xy, start_yaw=0., spacing=1.0):
    """Surveyed floor profile for the vehicle's floor prior, in its start frame:
    (axis 'x' | 'y', knots increasing, depths). The slope runs along the pool length (world y):
    start-frame y for a start facing across the pool, x for a qualification-lane start."""
    start = np.asarray(start_xy, float)
    knots = np.arange(-Y_HALF, Y_HALF + 1e-9, spacing)
    forward = np.array([math.cos(start_yaw), math.sin(start_yaw)])
    left = np.array([-forward[1], forward[0]])
    along_y = np.array([0., 1.])
    axis = 'x' if abs(forward @ along_y) > abs(left @ along_y) else 'y'
    direction = forward if axis == 'x' else left
    pairs = sorted((float((np.array([start[0], k]) - start) @ direction), float(floor_depth(k))) for k in knots)
    return axis, [round(a, 3) for a, _ in pairs], [round(d, 4) for _, d in pairs]
