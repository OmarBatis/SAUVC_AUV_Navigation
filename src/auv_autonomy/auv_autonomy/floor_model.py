"""Surveyed pool-floor model (pure functions; ROS node: floor_prior_node).

The floor depth is a piecewise-linear profile along ONE axis of the (pool-aligned) odometry
frame: `axis='x'` (v3 pool: slope along the travel direction) or `axis='y'` (SAUVC 2027
competition pool: the floor slopes along the pool's 50 m length, which is the start frame's
y axis because the vehicle swims across the pool from the starting zone).
"""
import numpy as np

PATTERN = [(u, v) for u in (-.28, 0., .28) for v in (-.28, 0., .28)]


def _index(axis):
    if axis in ('x', 0):
        return 0
    if axis in ('y', 1):
        return 1
    raise ValueError("floor profile axis must be 'x' or 'y'")


def floor_depth(profile_x, profile_depth, x):
    """Piecewise-linear pool depth at coordinate x along the profile axis (constant beyond the end knots)."""
    return float(np.interp(x, profile_x, profile_depth))


def floor_points(depth, rotation_world_base, optical_rotation, mount, profile_x, profile_depth, xy, axis='x'):
    """Floor intersections of the 3 x 3 ray pattern in the down-camera optical frame.

    The floor is modelled locally as the plane through the profile depth below the camera
    with the profile slope along `axis`; rotation_world_base needs only roll/pitch to be right
    for a level floor (yaw enters through the slope, which is small)."""
    k = _index(axis)
    r_wc = np.asarray(rotation_world_base) @ np.asarray(optical_rotation)
    camera = np.array([xy[0], xy[1], -depth]) + np.asarray(rotation_world_base) @ np.asarray(mount)
    s0 = camera[k]
    z0 = -floor_depth(profile_x, profile_depth, s0)
    slope = (-floor_depth(profile_x, profile_depth, s0 + .5) + floor_depth(profile_x, profile_depth, s0 - .5))
    normal = np.zeros(3)
    normal[k], normal[2] = -slope, 1.
    normal /= np.linalg.norm(normal)
    anchor = np.array([camera[0], camera[1], z0])
    points = []
    for u, v in PATTERN:
        ray = np.array([u, v, 1.])
        ray /= np.linalg.norm(ray)
        direction = r_wc @ ray
        denominator = float(normal @ direction)
        if denominator > -1e-3:
            continue
        t = float(normal @ (anchor - camera)) / denominator
        if t <= 0:
            continue
        points.append(ray * t)
    return np.array(points)
