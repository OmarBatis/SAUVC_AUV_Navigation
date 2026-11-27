"""Omnidirectional (surge/sway/heave/yaw) local planning with the full vehicle footprint.

Collision checking uses the hull rectangle (0.60 x 0.40 m) plus margin, the latency
+ ramp + braking trajectory of every candidate, and obstacles inflated by their own
(relative) uncertainty. Vertical extent (hull, claw, carried ball) decides which
props are obstacles at the current depth.
"""
import math
import numpy as np
from .models import Obstacle
from .timing import is_fresh


def stopping_distance(speed, deceleration=0.25, latency=0.3):
    if deceleration <= 0 or latency < 0:
        raise ValueError("Invalid stopping model")
    return abs(speed)*latency + speed*speed/(2*deceleration)


# ── v3: omnidirectional, footprint-rectangle planning ─────────────────────────
def rect_trajectory_clearance(candidates, yaw_rates, current, centers, radii, half_length, half_width,
                              acceleration, latency, horizon=4., dt=.1, ramp_time=.7, skip_initial=False,
                              return_final=False):
    """Footprint-rectangle clearance of omnidirectional velocity candidates.

    Each candidate keeps the current body velocity for `latency`, then ramps to
    the candidate body velocity (Euclidean acceleration limit) for `ramp_time`,
    then brakes to rest. The hull rectangle rotates with the candidate yaw rate.
    Obstacles are circles in the CURRENT body frame. Returns per candidate the
    minimum signed distance (rectangle edge to obstacle surface) and the index
    of the obstacle that produced it. skip_initial excludes t = 0 (used to test
    whether a candidate moves AWAY from a footprint the vehicle already
    violates); return_final also returns the clearance at the end of the
    trajectory.
    """
    candidates = np.asarray(candidates, float).reshape(-1, 2)
    n = len(candidates)
    if centers is None or len(centers) == 0:
        if return_final:
            return np.full(n, np.inf), np.full(n, -1), np.full(n, np.inf)
        return np.full(n, np.inf), np.full(n, -1)
    centers = np.asarray(centers, float).reshape(-1, 2)
    radii = np.asarray(radii, float).reshape(-1)
    yaw_rates = np.broadcast_to(np.asarray(yaw_rates, float), (n,))
    pos = np.zeros((n, 2))
    angle = np.zeros(n)
    velocity = np.tile(np.asarray(current, float), (n, 1))
    clearance = np.full(n, np.inf)
    argmin = np.full(n, -1)
    speed = max(np.linalg.norm(current), np.linalg.norm(candidates, axis=1).max())
    duration = max(horizon, latency + ramp_time + speed / max(acceleration, 1e-6) + .5)
    for step in range(int(math.ceil(duration / dt)) + 1):
        t = step * dt
        c, s = np.cos(angle), np.sin(angle)
        rel = centers[None, :, :] - pos[:, None, :]
        local_x = c[:, None] * rel[:, :, 0] + s[:, None] * rel[:, :, 1]
        local_y = -s[:, None] * rel[:, :, 0] + c[:, None] * rel[:, :, 1]
        qx, qy = np.abs(local_x) - half_length, np.abs(local_y) - half_width
        outside = np.hypot(np.maximum(qx, 0.), np.maximum(qy, 0.))
        inside = np.minimum(np.maximum(qx, qy), 0.)
        gaps = outside + inside - radii[None, :]
        index = gaps.argmin(axis=1)
        value = gaps[np.arange(n), index]
        final = value
        if step > 0 or not skip_initial:
            better = value < clearance
            clearance[better], argmin[better] = value[better], index[better]
        if t < latency:
            desired = np.tile(np.asarray(current, float), (n, 1))
        elif t < latency + ramp_time:
            desired = np.column_stack([c * candidates[:, 0] - s * candidates[:, 1], s * candidates[:, 0] + c * candidates[:, 1]])
        else:
            desired = np.zeros((n, 2))
        diff = desired - velocity
        length = np.linalg.norm(diff, axis=1)
        velocity += diff * np.minimum(1., acceleration * dt / np.maximum(length, 1e-12))[:, None]
        pos += velocity * dt
        if latency <= t < latency + ramp_time:
            angle += yaw_rates * dt
    if return_final:
        return clearance, argmin, final
    return clearance, argmin


def escape_velocity(desired, current, centers, radii, half_length, half_width, acceleration, latency,
                    speed=.08, improvement=.02):
    """Slow holonomic motion out of a footprint violation (e.g. after the wall prior was
    inflated by localization uncertainty). A direction qualifies only if, along the
    whole latency + ramp + braking trajectory, the clearance never becomes worse than
    it is now and it ends at least `improvement` better. Returns (velocity, gap_now,
    gap_end) or None."""
    now, _, _ = rect_trajectory_clearance([np.zeros(2)], [0.], np.zeros(2), centers, radii, half_length, half_width,
                                          acceleration, 0., horizon=0., return_final=True)
    gap_now = float(now[0])
    angles = np.linspace(0, 2 * math.pi, 32, endpoint=False)
    directions = np.column_stack([np.cos(angles), np.sin(angles)])
    candidates = directions * speed
    values, _, final = rect_trajectory_clearance(candidates, np.zeros(len(candidates)), current, centers, radii,
                                                 half_length, half_width, acceleration, latency, horizon=2.,
                                                 skip_initial=True, return_final=True)
    ok = (values >= gap_now - 1e-4) & (final > gap_now + improvement)
    if not ok.any():
        return None
    desired = np.asarray(desired, float)
    unit = desired / np.linalg.norm(desired) if np.linalg.norm(desired) > 1e-6 else np.zeros(2)
    score = np.where(ok, final - gap_now + .02 * (directions @ unit), -np.inf)
    best = int(np.argmax(score))
    return candidates[best], gap_now, float(final[best])


def omni_candidates(desired, max_speed, previous=None):
    """Holonomic velocity candidates: desired, previous, stop and a polar grid."""
    desired = np.asarray(desired, float)
    out = [desired, np.zeros(2)]
    if previous is not None:
        out.append(np.asarray(previous, float))
    speeds = sorted({min(max_speed, s) for s in (.05, .10, .18, .26, max_speed) if s > 0})
    for angle in np.linspace(0, 2 * math.pi, 24, endpoint=False):
        direction = np.array([math.cos(angle), math.sin(angle)])
        for s in speeds:
            out.append(direction * s)
    if np.linalg.norm(desired) > 1e-3:
        for scale in (.75, .5, .25):
            out.append(desired * scale)
    return np.array(out)


def choose_omni_velocity(desired, current, yaw_rate, obstacles, half_length, half_width, margin, max_speed,
                         acceleration, latency, previous=None, speed_limit_fn=None, allow_escape=True):
    """Pick the safe holonomic command closest to the desired one.

    obstacles: list of models.Obstacle in the current body frame. Returns
    (velocity, yaw_rate, safe, report); the report names the obstacle and the
    constraint that limited or blocked motion. allow_escape=False (claw lowered
    into a drum): a vehicle inside an inflated footprint holds instead of
    translating out.
    """
    desired = np.asarray(desired, float)
    norm = np.linalg.norm(desired)
    if norm > max_speed:
        desired = desired * max_speed / norm
    candidates = omni_candidates(desired, max_speed, previous)
    if speed_limit_fn is not None:
        limits = np.array([speed_limit_fn(v) for v in candidates])
        speeds = np.linalg.norm(candidates, axis=1)
        scale = np.where(speeds > limits, limits / np.maximum(speeds, 1e-9), 1.)
        candidates = candidates * scale[:, None]
    centers = [o.position for o in obstacles]
    radii = [o.radius for o in obstacles]
    rates = np.full(len(candidates), float(yaw_rate))
    clearance, which = rect_trajectory_clearance(candidates, rates, current, centers, radii, half_length + margin,
                                                 half_width + margin, acceleration, latency)
    report = {'desired_clearance_m': None if not obstacles else float(clearance[0]),
              'safe_candidates': int(np.count_nonzero(clearance > 0)), 'candidates': int(len(candidates))}
    if obstacles:
        idx = int(which[0]) if which[0] >= 0 else int(np.argmin([np.linalg.norm(c) for c in centers]))
        report.update({'limiting_obstacle': obstacles[idx].label, 'limiting_track_id': int(obstacles[idx].track_id),
                       'limiting_obstacle_xy': np.round(np.asarray(obstacles[idx].position, float), 3).tolist()})
        if not clearance[0] > 0:
            report['constraint'] = ('braking trajectory of the desired command enters the %.2f m-inflated hull '
                                    'footprint of %s' % (margin, obstacles[idx].label))
    best = None
    for candidate, value in zip(candidates, clearance):
        if not value > 0:
            continue
        score = float(np.linalg.norm(candidate - desired))
        if previous is not None:
            score += .03 * float(np.linalg.norm(candidate - previous))
        if math.isfinite(value):
            score += .012 / max(value, .02)
        if best is None or score < best[0]:
            best = (score, candidate)
    if best is None:
        report['blocked'] = True
        stop, stop_which = rect_trajectory_clearance([np.zeros(2)], [0.], current, centers, radii,
                                                     half_length + margin, half_width + margin, acceleration, latency)
        if not stop[0] > 0 and stop_which[0] >= 0:
            label = obstacles[int(stop_which[0])].label
            report['constraint'] = 'inside the inflated footprint of %s; even immediate braking is not clear' % label
            escape = escape_velocity(desired, current, centers, radii, half_length + margin, half_width + margin,
                                     acceleration, latency) if allow_escape else None
            if escape is not None:
                report.update({'escape': True, 'blocked': False, 'escape_gap_now_m': round(escape[1], 3),
                               'escape_gap_end_m': round(escape[2], 3),
                               'constraint': 'inside the inflated footprint of %s; escaping at %.2f m/s along '
                                             'increasing clearance' % (label, float(np.linalg.norm(escape[0])))})
                return escape[0], 0., True, report
        return np.zeros(2), 0., False, report
    return best[1], float(yaw_rate), True, report


def vertical_overlap(object_bottom, object_top, vehicle_bottom, vehicle_top, margin=.08):
    return object_bottom - margin < vehicle_top and object_top + margin > vehicle_bottom


def drum_permission(target, permissions, match_radius=.6):
    """The over_drum / tool_in_drum permission that covers this drum track: the same
    track id, or (if the permission carries the drum centre) any drum track within
    match_radius of it (duplicate tracks of the same physical drum)."""
    for p in permissions:
        if p.get('kind') not in ('over_drum', 'tool_in_drum'):
            continue
        if p.get('track_id') == target.track_id:
            return p
        centre = p.get('centre')
        if centre is not None and np.linalg.norm(np.asarray(target.position[:2]) - np.asarray(centre, float)) < match_radius:
            return p
    return None


def drum_exempt(target, top, permissions, vehicle_bottom, hull_bottom, relative_floor=.03):
    """A permitted drum is not an obstacle while the relevant vehicle part stays above
    its rim: the lowest vehicle point for 'over_drum'; the HULL bottom for
    'tool_in_drum' (the claw is deliberately inside the opening). The rim height
    measured by the overhead fit (permission 'rim_z') is used when available."""
    p = drum_permission(target, permissions)
    if p is None:
        return False
    rim = p.get('rim_z')
    rim_top = top if rim is None else float(rim) + .02
    reference = hull_bottom if (p.get('kind') == 'tool_in_drum' and hull_bottom is not None) else vehicle_bottom
    return reference > rim_top + relative_floor


# Static props whose contact is penalised (gate: -2 per touch) or ends the attempt (orange
# flare). They stay obstacles after the camera loses them, with the uncertainty growing with
# age (odometry drift since the last sighting): mission run int21 (low-cost suite, no sonar)
# touched the gate on the way back to the Surfacing Square because the 60 s old gate track
# had been dropped after 30 s while the odometry had drifted 0.9 m since it was mapped.
# Both persist only once the gate has been passed (the planner then passes PERSISTENT_AFTER_GATE):
# before that the vehicle must still cross the gate, also "blind" when the detector loses it at the
# standoff. Batch regression run: a persistent, inflated gate closed its own opening; mission run
# int22: a spurious "orange_flare" track on a gate post (1.5 m tall, like the orange flare)
# persisted and stopped CROSS_GATE for 45 s.
PERSISTENT_LABELS = ()
# DISABLED (empty) in the released v3.1: in mission run int23 the passed gate, no longer seen, kept
# growing around the vehicle that was still 1 m beyond it (age inflation), the start of every global
# route lay inside its inflated posts and the vehicle stayed in place for 150 s. Stale tracks are
# dropped after 30 s as in v3.0 (a post touch on the way back to the square remains possible, see
# docs/LIMITATIONS.md). The mechanism stays available: pass labels such as ('gate', 'orange_flare').
PERSISTENT_AFTER_GATE = ()
AGE_INFLATION_RATE, AGE_INFLATION_CAP = .01, 1.2       # [m/s] (as before for fresh tracks), [m]


def persistent_obstacle(target, labels=PERSISTENT_LABELS):
    return target.label in labels and target.hits >= 5


def age_inflation(age):
    """Extra obstacle radius for a track last updated `age` seconds ago (drift since then)."""
    return min(AGE_INFLATION_RATE * max(0., age), AGE_INFLATION_CAP)


def semantic_obstacles(targets, position, rotation, now, vehicle_bottom, vehicle_top, permissions=(),
                       max_age=30., relative_floor=.03, hull_bottom=None,
                       persistent_labels=PERSISTENT_LABELS):
    """Body-frame obstacles from semantic tracks with explicit permissions.

    * Gate: posts (and bars only if they vertically overlap the vehicle).
    * Cylindrical props: only if they vertically overlap the vehicle's actual
      extent (hull + claw + carried ball).
    * Permission 'flare_contact' exempts ONE coloured flare (never orange): its coloured
      track(s), or the uncoloured rod track with the permitted track id.
    * Permission 'over_drum' exempts the selected drum (and duplicate tracks of it)
      while the vehicle's lowest point stays above its rim; 'tool_in_drum' while the
      hull bottom stays above the rim (claw inside the opening).
    Inflation uses each track's own (relative) covariance plus an age term. Tracks older than
    `max_age` are dropped, except `persistent_labels` (gate and orange flare once the gate is passed), inflated with age.
    """
    exempt_flares = {p.get('track_id') for p in permissions if p.get('kind') == 'flare_contact'}
    exempt_labels = {p.get('label') for p in permissions if p.get('kind') == 'flare_contact'}
    obstacles = []
    for target in targets:
        if not is_fresh(now, target.stamp, max_age) and not persistent_obstacle(target, persistent_labels):
            continue
        age = max(0., now - target.stamp)
        sigma = math.sqrt(max(0., float(np.linalg.eigvalsh(target.covariance[:2, :2]).max())))
        if target.hits < 3 and sigma > .5:
            # A single unconfirmed detection whose range cues conflict says "something,
            # somewhere": inflating it by 2 sigma (> 1 m) would wall off the vehicle. Close
            # obstacles are covered by the sonar; the track becomes an obstacle once confirmed.
            continue
        inflation = 2 * sigma + age_inflation(age)
        # Vertical extent widened by the track's own vertical uncertainty (2 sigma).
        sigma_z = math.sqrt(max(0., float(target.covariance[2, 2])))
        bottom = target.position[2] - target.height / 2 - 2 * sigma_z
        top = target.position[2] + target.height / 2 + 2 * sigma_z
        if target.label in ('red_flare', 'yellow_flare', 'blue_flare') and (target.track_id in exempt_flares or
                                                                            target.label in exempt_labels):
            continue
        if target.label == 'flare' and target.track_id in exempt_flares and target.track_id not in (None, -1):
            # an UNCOLOURED rod track identified by its golf ball as the flare being bumped
            continue
        if target.label.endswith('drum') and drum_exempt(target, top, permissions, vehicle_bottom, hull_bottom,
                                                         relative_floor):
            continue
        if target.label == 'gate' and target.normal is not None:
            tangent = np.cross([0., 0., 1.], target.normal)
            tangent /= max(np.linalg.norm(tangent), 1e-9)
            across = 2 * math.sqrt(max(0., float(tangent @ target.covariance @ tangent))) + age_inflation(age)
            span = 1.5423
            if vertical_overlap(bottom, top, vehicle_bottom, vehicle_top):
                for sign in (-1., 1.):
                    local = rotation.T @ (target.position + sign * span / 2 * tangent - position)
                    obstacles.append(Obstacle(local[:2], .022 + across, target.track_id, 'gate_post'))
            for bar_z in (top, bottom):
                if vertical_overlap(bar_z - .03, bar_z + .03, vehicle_bottom, vehicle_top, .05):
                    for s in np.linspace(-span / 2, span / 2, 9):
                        local = rotation.T @ (target.position + s * tangent - position)
                        obstacles.append(Obstacle(local[:2], .05 + across, target.track_id, 'gate_bar'))
            continue
        if target.label == 'gate':
            continue          # approximate gate boxes never become a solid disc in the opening
        if not vertical_overlap(bottom, top, vehicle_bottom, vehicle_top):
            continue
        local = rotation.T @ (target.position - position)
        obstacles.append(Obstacle(local[:2], target.radius + inflation, target.track_id, target.label))
    return obstacles
