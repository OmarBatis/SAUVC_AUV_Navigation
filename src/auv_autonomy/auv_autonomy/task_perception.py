"""Task perception separate from the three-class (Flare/Gate/Drum) detector.

* Ball perception: the team's payload ball (down camera; in claw / drum / floor)
  and golf balls on flare tops (front camera), with metric ranging.
* Target-mat coverage under the vehicle footprint (zone departure evidence).
* Surfacing Square: hanging blue markers (front / up camera) and frame geometry.

Classical colour/shape processing only. Thresholds live in config/task_perception.yaml
and must be recalibrated with real footage (scripts/calibrate_colour.py); no
detection accuracy is claimed beyond the measured simulator results.
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

DEFAULT_CONFIG = {
    'payload_hsv_low': [140, 70, 40], 'payload_hsv_high': [172, 255, 255],
    'golf_value_min': 150, 'golf_saturation_max': 70, 'golf_value_margin': 25,
    'mat_hsv_low': [40, 60, 25], 'mat_hsv_high': [85, 255, 255],
    # Square markers: saturation capped below the fully saturated pool paint (walls and
    # lane lines render at S = 255 here; the markers at S ~ 190) - a calibration value.
    'marker_hsv_low': [100, 120, 30], 'marker_hsv_high': [130, 240, 255],
    'min_circularity': 0.55, 'min_blob_px': 6,
    'drum_red_hsv_low': [0, 120, 40], 'drum_red_hsv_high': [10, 255, 255],
    'drum_red2_hsv_low': [170, 120, 40], 'drum_red2_hsv_high': [179, 255, 255],
    'drum_blue_hsv_low': [104, 150, 60], 'drum_blue_hsv_high': [124, 255, 255],
    'drum_min_fill': 0.55,
    'rod_hues': {'red': [[0, 8], [170, 179]], 'yellow': [[22, 38]], 'blue': [[96, 130]]},
}


@dataclass(eq=False)          # identity equality: fields hold numpy arrays
class Ball:
    label: str
    camera: str
    position: np.ndarray          # camera optical frame [m]
    covariance: np.ndarray
    pixel: tuple
    radius_px: float
    confidence: float
    method: str
    flare_colour: str = 'unknown'
    context: str = 'unknown'


def _blobs(mask, min_px):
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
    out = []
    for i in range(1, count):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area < min_px:
            continue
        component = (labels == i).astype(np.uint8)
        contours, _ = cv2.findContours(component, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        perimeter = max(cv2.arcLength(contour, True), 1e-6)
        circularity = float(4 * math.pi * area / perimeter ** 2)
        (u, v), r = cv2.minEnclosingCircle(contour)
        out.append({'u': float(u), 'v': float(v), 'r': float(r), 'area': area, 'circularity': min(1., circularity),
                    'fill': area / max(math.pi * r * r, 1e-6), 'bbox': stats[i, :4].tolist()})
    return out


def _range_from_size(camera, radius_px, ball_radius):
    f = 0.5 * (camera.k[0, 0] + camera.k[1, 1])
    alpha = math.atan(radius_px / f)
    return ball_radius / max(math.sin(alpha), 1e-6)


def payload_balls(image, camera, config=None, plane=None, ball_radius=.020, camera_name='down'):
    """Magenta payload-ball candidates in one image; positions in the optical frame."""
    cfg = dict(DEFAULT_CONFIG, **(config or {}))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(cfg['payload_hsv_low']), np.array(cfg['payload_hsv_high']))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    balls = []
    for blob in _blobs(mask, cfg['min_blob_px']):
        if blob['circularity'] < cfg['min_circularity'] and blob['area'] > 40:
            continue
        ray = camera.rays([[blob['u'], blob['v']]])[0]
        ray_unit = ray / np.linalg.norm(ray)
        size_range = _range_from_size(camera, max(blob['r'], .8), ball_radius)
        method, distance = 'known_diameter', size_range
        sigma = max(.01, .12 * size_range + size_range * 1.0 / max(blob['r'], 1.))
        if plane is not None:
            normal, plane_distance = np.asarray(plane[0], float), float(plane[1])
            denom = float(ray_unit @ normal)
            if denom > .2:
                # Ball resting on the measured surface: its centre is one radius above it.
                along = (plane_distance - ball_radius) / denom
                if .5 * size_range < along < 1.6 * size_range or blob['r'] < 3:
                    method, distance = 'resting_on_measured_plane', along
                    sigma = max(.006, .02 * along)
        position = ray_unit * distance
        cov = np.diag([sigma * .5, sigma * .5, sigma]) ** 2
        confidence = float(np.clip(.4 + .6 * blob['circularity'] * min(1., blob['area'] / 60.), 0, 1))
        balls.append(Ball('payload_ball', camera_name, position, cov, (blob['u'], blob['v']), blob['r'], confidence, method))
    balls.sort(key=lambda b: -b.confidence)
    return balls


def _rod_colour(hsv, u, v, r, cfg):
    """Dominant hue of a thin vertical strip below a golf ball (the flare rod)."""
    h, w = hsv.shape[:2]
    x0, x1 = int(max(0, u - max(1, r * .45))), int(min(w, u + max(2, r * .45) + 1))
    y0, y1 = int(min(h - 1, v + r * 1.4)), int(min(h, v + r * 1.4 + max(12, 14 * r)))
    if y1 - y0 < 4 or x1 <= x0:
        return 'unknown', 0.
    strip = hsv[y0:y1, x0:x1].reshape(-1, 3)
    strip = strip[(strip[:, 1] > 60) & (strip[:, 2] > 30)]
    if len(strip) < 4:
        return 'unknown', 0.
    votes = {}
    for colour, ranges in cfg['rod_hues'].items():
        hue = np.zeros(len(strip), bool)
        for low, high in ranges:
            hue |= (strip[:, 0] >= low) & (strip[:, 0] <= high)
        votes[colour] = float(hue.mean())
    best = max(votes, key=votes.get)
    ordered = sorted(votes.values(), reverse=True)
    if ordered[0] < .5 or ordered[0] - (ordered[1] if len(ordered) > 1 else 0.) < .25:
        return 'unknown', ordered[0]
    return best, ordered[0]


def _rod_colour_water(image, u, v, r, model):
    """Rod colour from the water-relative colour model: the box a task flare (0.8 m rod + tee +
    4.27 cm ball) would occupy below a ball of radius r px, classified as a Flare. Only the thin
    task-flare colours are accepted (a golf ball never sits on the orange obstacle flare)."""
    height = 40. * max(r, .8)                       # (0.80 + 0.05 + 0.0427) m / 0.0427 m * 2 r
    box = [u - .085 * height, v - r, u + .085 * height, v - r + height]
    result = model.classify(image, box, 'Flare')
    if result.colour not in ('red', 'yellow', 'blue'):
        return 'unknown', float(result.evidence_score)
    return result.colour, float(result.evidence_score)


def golf_balls(image, camera, config=None, ball_radius=.021335, camera_name='front', max_range=4.0, colour_image=None,
               colour_model=None):
    """White golf-ball candidates and the colour of the rod below them. `colour_model`: the
    detector's water-relative colour model (object_detection.colour.WaterColourModel) - the rod is
    measured in the RAW frame as a flare box hanging below the ball; it replaced the hue votes on
    the grey-world frame (`colour_image`), which read the yellow rod red/orange or unknown
    (docs/VALIDATION.md, colour after YOLO). Without a model, the hue votes are used."""
    cfg = dict(DEFAULT_CONFIG, **(config or {}))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    rod_hsv = hsv if colour_image is None else cv2.cvtColor(colour_image, cv2.COLOR_BGR2HSV)
    value, saturation = hsv[:, :, 2].astype(np.int16), hsv[:, :, 1]
    background = cv2.blur(value, (31, 31))
    mask = ((value >= cfg['golf_value_min']) & (saturation <= cfg['golf_saturation_max']) &
            (value >= background + cfg['golf_value_margin'])).astype(np.uint8) * 255
    balls = []
    for blob in _blobs(mask, 3):
        if blob['r'] > 60 or (blob['area'] > 30 and blob['circularity'] < cfg['min_circularity']):
            continue
        distance = _range_from_size(camera, max(blob['r'], .8), ball_radius)
        if distance > max_range:
            continue
        if colour_model is not None:
            colour, support = _rod_colour_water(image, blob['u'], blob['v'], blob['r'], colour_model)
        else:
            colour, support = _rod_colour(rod_hsv, blob['u'], blob['v'], blob['r'], cfg)
        ray = camera.rays([[blob['u'], blob['v']]])[0]
        position = ray / np.linalg.norm(ray) * distance
        sigma = max(.03, .15 * distance + distance / max(blob['r'], 1.))
        confidence = float(np.clip(.3 + .4 * blob['circularity'] + (.3 if colour != 'unknown' else 0.), 0, 1))
        balls.append(Ball('golf_ball', camera_name, position, np.diag([sigma * .4, sigma * .4, sigma]) ** 2,
                          (blob['u'], blob['v']), blob['r'], confidence, 'known_diameter', colour,
                          'on_flare' if colour != 'unknown' else 'unknown'))
    balls.sort(key=lambda b: -b.confidence)
    return balls[:8]


def footprint_image_region(camera, rotation_base_optical, mount, altitude, half_length, half_width):
    """Image polygon of the vehicle footprint projected onto a level floor below the camera."""
    corners = np.array([[half_length, half_width], [half_length, -half_width], [-half_length, -half_width],
                        [-half_length, half_width]])
    points = np.column_stack([corners, np.full(4, mount[2] - altitude)])
    optical = (points - np.asarray(mount)) @ np.asarray(rotation_base_optical)
    if (optical[:, 2] <= .05).any():
        return None
    return camera.project(optical)


def mat_coverage(image, camera, rotation_base_optical, mount, altitude, half_length=.30, half_width=.20,
                 margin=.15, config=None):
    """Fraction of target-mat (green) pixels inside the projected vehicle footprint."""
    cfg = dict(DEFAULT_CONFIG, **(config or {}))
    polygon = footprint_image_region(camera, rotation_base_optical, mount, altitude, half_length + margin,
                                     half_width + margin)
    if polygon is None:
        return None
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mat = cv2.inRange(hsv, np.array(cfg['mat_hsv_low']), np.array(cfg['mat_hsv_high'])) > 0
    region = np.zeros(mat.shape, np.uint8)
    cv2.fillConvexPoly(region, np.round(polygon).astype(np.int32), 1)
    visible = region.astype(bool)
    total = int(visible.sum())
    image_fraction = float(mat.mean())
    if total < 50:
        return {'coverage': None, 'visible_px': total, 'image_mat_fraction': image_fraction}
    return {'coverage': float(mat[visible].mean()), 'visible_px': total, 'image_mat_fraction': image_fraction,
            'footprint_fully_visible': bool(((polygon >= 0) & (polygon < [camera.width, camera.height])).all())}


def blue_markers(image, camera, config=None, min_px=6):
    """Blue Surfacing-Square marker blobs: pixel centre, radius, area."""
    cfg = dict(DEFAULT_CONFIG, **(config or {}))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(cfg['marker_hsv_low']), np.array(cfg['marker_hsv_high']))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return [b for b in _blobs(mask, min_px) if b['fill'] > .25]


def markers_on_plane(blobs, camera, rotation_world_optical, camera_z, plane_z, max_horizontal=4.0):
    """Marker centres (world-aligned offsets from the camera) on the horizontal plane z = plane_z.

    Only rays that reach the plane within `max_horizontal` metres are used: a blob a
    few degrees above the horizon (far wall tiles, surface glints) would otherwise be
    projected many metres away with metre-level error from a fraction of a degree."""
    points = []
    for blob in blobs:
        ray = camera.rays([[blob['u'], blob['v']]])[0] @ np.asarray(rotation_world_optical).T
        if abs(ray[2]) < 1e-6:
            continue
        t = (plane_z - camera_z) / ray[2]
        if 0.05 < t < 15 and np.linalg.norm(ray[:2] * t) <= max_horizontal:
            points.append(ray * t)
    return np.array(points).reshape(-1, 3)


def marker_points(blobs, camera, rotation_world_optical, camera_z, plane_z, max_horizontal=4.0,
                  marker_radius=.072, size_ratio=(.4, 2.5), merge=.30):
    """Square-marker positions (as `markers_on_plane`) with two consistency checks:
    the blob's size must match a marker (0.08 x 0.12 m cylinder, enclosing radius
    ~0.072 m) at the range implied by the plane intersection, and points closer than
    `merge` are one marker (the larger blob is kept). Fragments of a blue wall edge or a
    lane line project to plausible positions but have the wrong size, or come in
    closely spaced runs that no 1 m marker grid can produce."""
    f = .5 * (camera.k[0, 0] + camera.k[1, 1])
    accepted = []
    for blob in blobs:
        ray = camera.rays([[blob['u'], blob['v']]])[0] @ np.asarray(rotation_world_optical).T
        if abs(ray[2]) < 1e-6:
            continue
        t = (plane_z - camera_z) / ray[2]
        if not (0.05 < t < 15):
            continue
        point = ray * t
        if np.linalg.norm(point[:2]) > max_horizontal:
            continue
        expected = f * marker_radius / max(float(np.linalg.norm(point)), 1e-3)
        if not size_ratio[0] * expected <= blob['r'] <= size_ratio[1] * expected:
            continue
        accepted.append((blob['area'], point))
    accepted.sort(key=lambda item: -item[0])
    kept = []
    for _, point in accepted:
        if all(np.linalg.norm(point[:2] - other[:2]) >= merge for other in kept):
            kept.append(point)
    return np.array(kept).reshape(-1, 3)


SQUARE_TEMPLATE = np.array([[x, y] for x in (-1., 0., 1.) for y in (-1., 0., 1.) if x or y])


def fit_square(points_xy, size=2.0, previous=None):
    """Fit the 8-marker square template (corners + mid-sides) to marker XY points.

    Returns (centre_xy, yaw, rms, inliers) or None. With <2 markers the pose is
    ambiguous and None is returned; the caller must keep searching.
    """
    pts = np.asarray(points_xy, float).reshape(-1, 2)
    if len(pts) < 2:
        return None
    template = SQUARE_TEMPLATE * size / 2
    best = None
    for yaw in np.linspace(0, math.pi / 2, 19, endpoint=False):
        rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        model = template @ rot.T
        for i in range(len(pts)):
            for j in range(len(model)):
                centre = pts[i] - model[j]
                d = np.linalg.norm(pts[:, None, :] - (model + centre)[None, :, :], axis=2).min(axis=1)
                inliers = d < .25
                if inliers.sum() < 2:
                    continue
                # Refine the centre on inliers.
                idx = np.linalg.norm(pts[inliers][:, None, :] - (model + centre)[None, :, :], axis=2).argmin(axis=1)
                centre = np.mean(pts[inliers] - model[idx], axis=0)
                d = np.linalg.norm(pts[:, None, :] - (model + centre)[None, :, :], axis=2).min(axis=1)
                inliers = d < .2
                rms = float(np.sqrt(np.mean(d[inliers] ** 2))) if inliers.any() else 9.
                score = inliers.sum() - rms
                if previous is not None:
                    score -= .5 * float(np.linalg.norm(centre - previous))
                if best is None or score > best[0]:
                    best = (score, centre, yaw, rms, int(inliers.sum()))
    if best is None or best[4] < 2:
        return None
    if best[4] == 2 and len(pts) == 2:
        # Two markers fit several placements; only accept if a previous estimate disambiguates.
        if previous is None:
            return None
    return best[1], best[2], best[3], best[4]


def refine_square_centre(centre, yaw, markers_xy, size=2.0, gate=.35, unique=.6):
    """Translation-only correction of a previous square estimate (centre, yaw) from the
    markers seen in ONE image — typically a single marker overhead in the up camera,
    which `fit_square` cannot place on its own. Each marker is matched to the nearest
    template marker of the estimate if it lies within `gate` and no other template
    marker lies within `unique`. Returns (centre, rms, matched) or None."""
    pts = np.asarray(markers_xy, float).reshape(-1, 2)
    if not len(pts):
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    model = np.asarray(centre, float) + (SQUARE_TEMPLATE * size / 2) @ np.array([[c, -s], [s, c]]).T
    deltas = []
    for point in pts:
        distance = np.linalg.norm(model - point, axis=1)
        order = np.argsort(distance)
        if distance[order[0]] < gate and distance[order[1]] > unique:
            deltas.append(point - model[order[0]])
    if not deltas:
        return None
    deltas = np.array(deltas)
    shift = deltas.mean(axis=0)
    rms = float(np.sqrt(np.mean(np.sum((deltas - shift) ** 2, axis=1))))
    return np.asarray(centre, float) + shift, rms, len(deltas)


def _fit_circle(points):
    """Algebraic (Kasa) least-squares circle fit with parameter covariance.
    Returns (u, v, r, rms, covariance of (u, v, r)) or None."""
    points = np.asarray(points, float)
    if len(points) < 12:
        return None
    x, y = points[:, 0], points[:, 1]
    A = np.column_stack([2 * x, 2 * y, np.ones(len(x))])
    b = x * x + y * y
    try:
        params, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None
    u, v = params[0], params[1]
    radius_sq = params[2] + u * u + v * v
    if radius_sq <= 0:
        return None
    r = math.sqrt(radius_sq)
    residual = np.hypot(x - u, y - v) - r
    rms = float(np.sqrt(np.mean(residual ** 2)))
    # Geometric Jacobian of the radial residual w.r.t. (u, v, r).
    d = np.maximum(np.hypot(x - u, y - v), 1e-9)
    J = np.column_stack([-(x - u) / d, -(y - v) / d, -np.ones(len(x))])
    try:
        cov = np.linalg.inv(J.T @ J) * max(rms, .5) ** 2
    except np.linalg.LinAlgError:
        return None
    return float(u), float(v), r, rms, cov


def overhead_drums(image, camera, up_camera, config=None, diameter=.60, min_radius_px=10, border=3, min_arc=math.radians(110)):
    """Drums seen from ABOVE by the down camera (classical, independent of the detector).

    A drum seen from above is a red or blue ring/disc on the green mat; close to the
    rim it overfills the image. The OUTER boundary of each colour region is traced;
    boundary points on the image border are discarded (they are truncation, not rim)
    and a circle is fitted to the rest when they cover at least `min_arc` of the
    circle. The rim's known 60 cm diameter converts the fitted pixel radius to range:
    range = (D/2) / sin(atan(r/f)). Lane lines (also dark blue) are long stripes and
    fail the circle residual / arc tests.

    Returns dicts with label, pixel centre/radius, rim-centre position and covariance in
    the camera optical frame (from the fit covariance). The rim centre is converted to
    the drum centre (0.15 m lower) by the caller.
    """
    cfg = dict(DEFAULT_CONFIG, **(config or {}))
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    red = cv2.inRange(hsv, np.array(cfg['drum_red_hsv_low']), np.array(cfg['drum_red_hsv_high'])) | \
        cv2.inRange(hsv, np.array(cfg['drum_red2_hsv_low']), np.array(cfg['drum_red2_hsv_high']))
    blue = cv2.inRange(hsv, np.array(cfg['drum_blue_hsv_low']), np.array(cfg['drum_blue_hsv_high']))
    kernel = np.ones((5, 5), np.uint8)
    out = []
    f = .5 * (camera.k[0, 0] + camera.k[1, 1])
    height, width = image.shape[:2]
    up = np.asarray(up_camera, float)
    for label, mask in (('red_drum', red), ('blue_drum', blue)):
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for contour in contours:
            if cv2.contourArea(contour) < max(40, .5 * math.pi * min_radius_px ** 2):
                continue
            pts = contour.reshape(-1, 2).astype(float)
            inner = (pts[:, 0] > border) & (pts[:, 1] > border) & (pts[:, 0] < width - 1 - border) & \
                (pts[:, 1] < height - 1 - border)
            rim_points = pts[inner]
            fit = _fit_circle(rim_points)
            # Off-axis, the outline is the rim circle on the side AWAY from the principal
            # point and the (deeper, smaller) base circle where the outer wall faces the
            # camera. Keep the far side and the flanks, then refit robustly.
            cx, cy = camera.k[0, 2], camera.k[1, 2]
            if fit is not None:
                offset = np.array([fit[0] - cx, fit[1] - cy])
                if np.linalg.norm(offset) > .25 * fit[2]:
                    radial = rim_points - fit[:2]
                    facing = radial @ offset >= -.3 * np.linalg.norm(radial, axis=1) * np.linalg.norm(offset)
                    if facing.sum() >= 12:
                        rim_points = rim_points[facing]
                        fit = _fit_circle(rim_points)
            for _ in range(3):
                if fit is None:
                    break
                residual = np.abs(np.hypot(rim_points[:, 0] - fit[0], rim_points[:, 1] - fit[1]) - fit[2])
                keep = residual < max(2., 2.5 * 1.4826 * float(np.median(residual)))
                if keep.all() or keep.sum() < 12:
                    break
                rim_points = rim_points[keep]
                fit = _fit_circle(rim_points)
            if fit is None:
                continue
            u, v, r, rms, cov = fit
            if r < min_radius_px or rms > max(2., .015 * r):
                continue
            angles = np.sort(np.arctan2(rim_points[:, 1] - v, rim_points[:, 0] - u))
            gaps = np.diff(np.r_[angles, angles[0] + 2 * math.pi])
            coverage = 2 * math.pi - float(gaps.max())
            if coverage < min_arc:
                continue
            complete = bool(inner.all())
            # A complete outline must also be a filled-ish disc or ring of that circle
            # (rejects an arc-shaped stripe that happens to fit a circle).
            region = np.zeros_like(mask)
            cv2.drawContours(region, [contour], -1, 255, -1)
            disc = np.zeros_like(mask)
            cv2.circle(disc, (int(round(u)), int(round(v))), int(round(r)), 255, -1)
            overlap = np.count_nonzero(region & disc) / max(1, np.count_nonzero(disc))
            if complete and overlap < cfg['drum_min_fill']:
                continue
            ray = camera.rays([[u, v]])[0]
            if abs(float(ray @ up)) / np.linalg.norm(ray) < .5:
                continue
            # A circle in a plane (near-)parallel to the image plane projects to a circle of
            # radius f*R/Z centred on the projection of its centre: depth Z = f*R/r and the
            # centre is the (undistorted) centre ray scaled to that depth.
            depth = f * (diameter / 2) / r
            sigma_r = math.sqrt(max(cov[2, 2], .25))
            sigma_range = max(.004, depth * sigma_r / r)
            sigma_uv = math.sqrt(max(cov[0, 0], cov[1, 1], .25))
            sigma_lateral = .003 + sigma_uv / f * depth
            position = ray / ray[2] * depth
            distance = float(np.linalg.norm(position))
            ray = position / distance
            side_a = np.cross(ray, [0., 0., 1.]) if abs(ray[2]) < .99 else np.array([1., 0., 0.])
            side_a /= np.linalg.norm(side_a)
            side_b = np.cross(ray, side_a)
            covariance = (np.outer(ray, ray) * sigma_range ** 2 + np.outer(side_a, side_a) * sigma_lateral ** 2 +
                          np.outer(side_b, side_b) * sigma_lateral ** 2)
            out.append({'label': label, 'bbox': (u, v, 2 * r, 2 * r), 'pixel': (u, v), 'radius_px': r,
                        'rim_position': position, 'covariance': covariance, 'arc_deg': math.degrees(coverage),
                        'complete': complete, 'fit_rms_px': rms,
                        'confidence': float(np.clip(coverage / (2 * math.pi), .3, 1.))})
    return out

