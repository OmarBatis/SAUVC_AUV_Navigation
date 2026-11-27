from dataclasses import dataclass
import math
import numpy as np


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if norm < 1e-8 or not np.isfinite(norm):
        raise ValueError("Invalid orientation quaternion")
    x, y, z, w = q / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def matrix_quaternion(matrix):
    """Numerically stable rotation matrix to ROS xyzw quaternion."""
    m = np.asarray(matrix, dtype=float)
    values, vectors = np.linalg.eigh(np.array([
        [m[0,0]-m[1,1]-m[2,2], m[0,1]+m[1,0], m[0,2]+m[2,0], m[2,1]-m[1,2]],
        [m[0,1]+m[1,0], m[1,1]-m[0,0]-m[2,2], m[1,2]+m[2,1], m[0,2]-m[2,0]],
        [m[0,2]+m[2,0], m[1,2]+m[2,1], m[2,2]-m[0,0]-m[1,1], m[1,0]-m[0,1]],
        [m[2,1]-m[1,2], m[0,2]-m[2,0], m[1,0]-m[0,1], np.trace(m)],
    ]) / 3)
    q = vectors[:, np.argmax(values)]
    return q if q[3] >= 0 else -q


def heading(rotation):
    return math.atan2(rotation[1, 0], rotation[0, 0])


FRONT_OPTICAL = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
DOWN_OPTICAL = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
# Upward camera: optical Z along base +Z, image right = base -Y, image down = base +X.
UP_OPTICAL = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])


@dataclass
class Camera:
    width: int
    height: int
    k: np.ndarray
    d: np.ndarray

    def __post_init__(self):
        self.k = np.asarray(self.k, dtype=float).reshape(3, 3)
        self.d = np.asarray(self.d, dtype=float).ravel()
        if self.k[0, 0] <= 0 or self.k[1, 1] <= 0:
            raise ValueError("CameraInfo contains no valid calibration")

    def rays(self, points):
        import cv2
        pixels = np.asarray(points, dtype=float).reshape(-1, 1, 2)
        xy = cv2.undistortPoints(pixels, self.k, self.d).reshape(-1, 2)
        return np.column_stack([xy, np.ones(len(xy))])

    def project(self, points):
        import cv2
        pixels, _ = cv2.projectPoints(
            np.asarray(points, dtype=float).reshape(-1, 3),
            np.zeros(3), np.zeros(3), self.k, self.d)
        return pixels.reshape(-1, 2)


def upright_range(camera, bbox, height, up_camera):
    """Estimate a fully visible vertical object's center from its two end rays."""
    cx, cy, width, pixel_height = bbox
    if pixel_height < 10 or width < 1:
        raise ValueError("Target too small for ranging")
    top, bottom = camera.rays([[cx, cy-pixel_height/2], [cx, cy+pixel_height/2]])
    a = np.column_stack([top, -bottom])
    scales, _, _, _ = np.linalg.lstsq(a, height * np.asarray(up_camera), rcond=None)
    if np.any(scales <= 0.05):
        raise ValueError("Invalid upright pose")
    error = np.linalg.norm(a @ scales - height*np.asarray(up_camera))
    if error > 0.2 * height:
        raise ValueError("Bounding box is inconsistent with an upright target")
    center = 0.5 * (scales[0]*top + scales[1]*bottom)
    if center[2] > 15:
        raise ValueError("Range exceeds configured working distance")
    sigma_z = max(0.08, 0.12*center[2], center[2]*3/pixel_height)
    return center, np.diag([(0.025*center[2]+0.02)**2]*2+[sigma_z**2])


def floor_contact_point(camera, pixel, plane):
    """Intersect the ray through `pixel` with the floor plane n.x = d (camera frame)."""
    n, d = np.asarray(plane[0], float), float(plane[1])
    ray = camera.rays([pixel])[0]
    denominator = float(n @ ray)
    if abs(denominator) < 1e-6:
        raise ValueError("Ray parallel to the floor")
    scale = d / denominator
    if scale <= .05:
        raise ValueError("Floor contact behind the camera")
    return ray * scale


def floor_object_range(camera, bbox, up_camera, plane, radius, height, diameter_visible=True,
                       pixel_sigma=1.5, plane_sigma=.02, slope_sigma=.026, max_range=10.):
    """Centre of an upright object standing on the measured floor (drum, flare, post).

    Two independent range cues along the bearing of the box centre:
      * floor contact: the box bottom edge is the object's nearest base point on the
        floor plane measured by the bottom-looking sonar (plane in the camera frame as
        n.x = d);
      * known width: the box width is the object's diameter at any viewing elevation
        (used only when diameter_visible; a 1.6 cm flare rod is not).
    Monocular range errors are strongly asymmetric (a near-horizon contact or a few-pixel
    width can be MUCH farther, never much nearer). The reported range sigma is therefore
    the NEAR-SIDE spread: the root-sum-square of the range reductions produced by
    perturbing each input by ONE standard deviation (box edge `pixel_sigma`, floor offset
    `plane_sigma`, floor slope `slope_sigma` extrapolated with range) toward a nearer
    object. 2 sigma below the estimate is the nearest plausible position, which is what
    collision checking needs (verified by scripts/benchmark_components.py: the fraction
    of true ranges nearer than that bound). Cues are fused by inverse variance; beyond
    max_range the estimate is refused (the object is not mapped until it is closer).
    Returns (centre, covariance, cues) in the camera frame.
    """
    cx, cy, w, h = bbox
    up = np.asarray(up_camera, float)
    up = up / np.linalg.norm(up)
    if h < 4 or w < 1:
        raise ValueError("Target too small for ranging")

    def horizontal(vector):
        flat = vector - up * (vector @ up)
        length = np.linalg.norm(flat)
        if length < 1e-6:
            raise ValueError("Object directly above or below the camera")
        return flat / length, length

    def near_sigma(nominal, perturbed):
        reductions = [max(0., nominal - value) for value in perturbed if value is not None and np.isfinite(value)]
        return math.sqrt(sum(r ** 2 for r in reductions)) if reductions else 0.

    estimates = []
    n0, d0 = np.asarray(plane[0], float), float(plane[1])
    try:
        contact = floor_contact_point(camera, (cx, cy + h / 2), (n0, d0))
        direction, near = horizontal(contact)
        nominal = near + radius

        def contact_range(px_offset=0., plane_offset=0., slope=0.):
            n, d = n0.copy(), d0 + plane_offset
            if slope:
                axis = np.cross(n, direction)
                axis /= max(np.linalg.norm(axis), 1e-9)
                n = n + np.cross(slope * axis, n)
                n /= np.linalg.norm(n)
            try:
                point = floor_contact_point(camera, (cx, cy + h / 2 + px_offset), (n, d))
            except ValueError:
                return None
            return horizontal(point)[1] + radius
        perturbed = [contact_range(px_offset=s) for s in (pixel_sigma, -pixel_sigma)] + \
                    [contact_range(plane_offset=s) for s in (plane_sigma, -plane_sigma)] + \
                    [contact_range(slope=s) for s in (slope_sigma, -slope_sigma)]
        sigma = max(.02, near_sigma(nominal, perturbed))
        estimates.append(('floor_contact', nominal, sigma ** 2))
    except ValueError:
        pass
    if diameter_visible and w >= 6:
        left, right = camera.rays([(cx - w / 2, cy), (cx + w / 2, cy)])
        left, right = left / np.linalg.norm(left), right / np.linalg.norm(right)
        angle = math.acos(float(np.clip(left @ right, -1., 1.)))
        if angle > 1e-3:
            distance = radius / math.sin(angle / 2)
            wider = radius / math.sin(angle * (w + 2 * pixel_sigma) / w / 2)
            centre_ray = camera.rays([(cx, cy)])[0]
            centre_ray /= np.linalg.norm(centre_ray)
            _, flat = horizontal(centre_ray * distance)
            sigma = max(.02, (distance - wider) / 2.) * flat / distance
            estimates.append(('known_width', flat, sigma ** 2))
    if not estimates:
        raise ValueError("No floor contact or width cue for ranging")
    weights = np.array([1. / max(e[2], 1e-6) for e in estimates])
    flat_range = float(np.sum(weights * np.array([e[1] for e in estimates])) / weights.sum())
    # Inverse-variance fusion assumes independent, linear errors; both cues share the box
    # and the attitude, so the fused variance is not allowed below half the best cue's.
    variance = max(float(1. / weights.sum()), .5 * min(e[2] for e in estimates))
    if len(estimates) == 2 and abs(estimates[0][1] - estimates[1][1]) > 3 * math.sqrt(estimates[0][2] + estimates[1][2]):
        # Disagreeing cues (occlusion, truncated box, wrong floor): keep the nearer one and
        # cover the disagreement.
        flat_range = min(e[1] for e in estimates)
        variance = max(variance, (estimates[0][1] - estimates[1][1]) ** 2 / 4.)
    if flat_range > max_range:
        raise ValueError("Range exceeds configured working distance")
    bearing_ray = camera.rays([(cx, cy)])[0]
    direction, _ = horizontal(bearing_ray)
    base = direction * flat_range
    denominator = float(n0 @ up)
    if abs(denominator) > .3:
        # Vertical offset placing the base on the measured floor plane, then half the height.
        t_floor = (d0 - n0 @ base) / denominator
        centre = base + up * (t_floor + height / 2)
        sigma_z = .03 + .01 * flat_range
    else:
        centre = bearing_ray / np.linalg.norm(bearing_ray) * flat_range
        sigma_z = .1 + .1 * flat_range
    lateral = (.004 + pixel_sigma / camera.k[0, 0]) * flat_range
    side = np.cross(up, direction)
    covariance = (np.outer(direction, direction) * variance + np.outer(side, side) * lateral ** 2
                  + np.outer(up, up) * sigma_z ** 2)
    return centre, covariance, [e[0] for e in estimates]


def implied_upright_height(camera, bbox, up_camera, base_point):
    """Height of an upright object whose base centre is `base_point` (camera frame, e.g.
    from floor contact) and whose top is seen at the box's top edge: the distance along
    the vertical from the base to the point of the vertical line closest to the top ray.
    Independent of any assumed object height (orange flare 1.5 m vs task flare 0.84 m)."""
    cx, cy, w, h = bbox
    up = np.asarray(up_camera, float)
    up = up / np.linalg.norm(up)
    top = camera.rays([(cx, cy - h / 2)])[0]
    top = top / np.linalg.norm(top)
    a = np.column_stack([up, -top])
    solution, *_ = np.linalg.lstsq(a, -np.asarray(base_point, float), rcond=None)
    return float(solution[0])


def gate_pose(camera, pixels, span, height, center_offset=0.05, max_error=4.0, up_camera=None):
    import cv2
    # Structural post end points: left top, left bottom, right bottom, right top.
    obj = np.array([[-span/2, -height/2, 0], [-span/2, height/2, 0],
                    [span/2, height/2, 0], [span/2, -height/2, 0]], dtype=float)
    pixels = np.asarray(pixels, dtype=float).reshape(4, 2)
    result = cv2.solvePnPGeneric(obj, pixels, camera.k, camera.d, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for rv, tv in zip(result[1], result[2]):
        # IPPE supplies initial planar hypotheses. Near a frontal gate, small
        # endpoint noise can leave their reprojection error above the threshold;
        # refine the hypotheses rather than relaxing that geometry threshold.
        try:rv,tv=cv2.solvePnPRefineLM(obj,pixels,camera.k,camera.d,rv.copy(),tv.copy())
        except cv2.error:continue
        r, _ = cv2.Rodrigues(rv)
        t = tv.ravel()
        if ((obj @ r.T + t)[:, 2] <= 0.05).any():
            continue
        projected, _ = cv2.projectPoints(obj, rv, tv, camera.k, camera.d)
        err = float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-pixels)**2, axis=1))))
        normal = r[:, 2]
        if up_camera is not None:
            up=np.asarray(up_camera,dtype=float);up/=max(np.linalg.norm(up),1e-9)
            if abs(float(normal@up))>.25 or float(r[:,1]@up)>-.9:continue
        incidence = abs(float(np.dot(normal, t/np.linalg.norm(t))))
        if err <= max_error and incidence > 0.35 and t[2] < 15:
            # Choose the normal pointing from this observer through the opening.
            if np.dot(normal, t) < 0:
                normal = -normal
            center = t + r @ np.array([0, center_offset, 0])
            sigma = max(0.04, 0.035*t[2], err*t[2]/camera.k[0,0])
            candidates.append((err, center, normal, np.diag([sigma**2]*3)))
    if not candidates:
        raise ValueError("Gate PnP failed its geometry/reprojection checks")
    _, center, normal, covariance = min(candidates, key=lambda c:c[0])
    return center, normal, covariance


def gate_pose_from_tops(camera, pixels, span, height, up_camera, min_elevation=.07):
    """Gate pose from the two post TOPS alone, for views where the feet are outside the image
    (camera above the top bar, or close to the gate) and the 4-point PnP cannot fit.

    Both tops lie on the horizontal top bar, `span` apart. With the gravity direction in the
    camera frame (`up_camera`) the equal-height condition fixes the ratio of their depths and the
    span fixes the scale. The opening centre is height/2 below the bar; the normal is horizontal,
    perpendicular to the bar, pointing from this observer through the opening. Needs both top
    rays at least `min_elevation` rad above or below the horizon (on the horizon the depths are
    undetermined - and then the feet are in view anyway)."""
    import cv2
    tops = np.asarray(pixels, dtype=float).reshape(4, 2)[[0, 3]]           # left top, right top
    rays = cv2.undistortPoints(tops.reshape(-1, 1, 2), camera.k, camera.d).reshape(-1, 2)
    r1, r2 = np.r_[rays[0], 1.], np.r_[rays[1], 1.]
    up = np.asarray(up_camera, dtype=float)
    up = up / max(np.linalg.norm(up), 1e-9)
    a, b = float(r1 @ up) / np.linalg.norm(r1), float(r2 @ up) / np.linalg.norm(r2)
    if min(abs(a), abs(b)) < math.sin(min_elevation) or a * b <= 0:
        raise ValueError("Gate tops too close to the horizon for a tops-only fit")
    k = float(r1 @ up) / float(r2 @ up)                                    # s2 = k s1 (same height)
    s1 = span / float(np.linalg.norm(r1 - k * r2))
    p1, p2 = s1 * r1, k * s1 * r2
    if min(p1[2], p2[2]) < .3 or max(p1[2], p2[2]) > 15.:
        raise ValueError("Gate tops-only fit out of range")
    bar = p2 - p1
    bar_h = bar - (bar @ up) * up
    normal = np.cross(up, bar_h)
    normal /= max(np.linalg.norm(normal), 1e-9)
    center = (p1 + p2) / 2 - up * (height / 2)
    if np.dot(normal, center) < 0:
        normal = -normal
    if abs(float(np.dot(normal, center / np.linalg.norm(center)))) < .35:
        raise ValueError("Gate seen too obliquely for a tops-only fit")
    sigma = max(.05, .045 * float(center[2]))
    return center, normal, np.diag([sigma ** 2] * 3)


def gate_keypoints(image, bbox, post_colours=('red', 'green')):
    """Extract post end points (red/green navigation gate, or orange qualification
    gate); reject partial or ambiguous supports. HSV thresholds first; for the red/green gate a
    second try by contrast with the water beside each post (dark, colour-cast frames of the big
    pool put the red post at hue ~160-166, below the HSV red band)."""
    try:
        return _gate_keypoints_hsv(image, bbox, post_colours)
    except ValueError:
        if tuple(post_colours) != ('red', 'green'):
            raise
        return _gate_keypoints_contrast(image, bbox)


def _gate_keypoints_contrast(image, bbox):
    """Red/green post end points from Lab contrast with the water beside each post (as
    object_detection/gate_colour.py): the red post redder than the water (a* up, red hue), the
    green one less blue (b* up, green hue). Each post's ends include its black end bands."""
    import cv2
    cx, cy, w, h = bbox
    H, W = image.shape[:2]
    x0, y0 = max(0, int(cx-w/2)), max(0, int(cy-h/2))
    x1, y1 = min(W, int(cx+w/2)), min(H, int(cy+h/2))
    if x1-x0 < 18 or y1-y0 < 18:
        raise ValueError("Gate crop too small")
    width = max(25, (W // 16) | 1)
    ex0, ex1 = max(0, x0-width), min(W, x1+width)            # water on both sides of the box
    smooth = cv2.medianBlur(np.ascontiguousarray(image[y0:y1, ex0:ex1]), 3)
    lab = cv2.cvtColor(smooth, cv2.COLOR_BGR2LAB).astype(np.float32)
    delta = lab - cv2.blur(lab, (width, 1), borderType=cv2.BORDER_REPLICATE)
    chroma = np.hypot(delta[..., 1], delta[..., 2])
    hue = cv2.cvtColor(smooth, cv2.COLOR_BGR2HSV)[..., 0].astype(float)
    painted = chroma > 10.
    inside = slice(x0-ex0, x1-ex0)
    red = (painted & (delta[..., 1] > 10.) & ((hue >= 138.) | (hue <= 18.)))[:, inside]
    green = (painted & (delta[..., 1] < 5.) & (delta[..., 2] > 6.) & (hue >= 30.) & (hue <= 100.))[:, inside]
    dark = (delta[..., 0] < -18.)[:, inside]
    h_box = y1-y0
    posts = []
    for mask in (red, green):
        ys, xs = np.nonzero(mask)
        if len(xs) < 14:
            raise ValueError("Both gate post colours are required")
        hist = np.bincount(xs, minlength=mask.shape[1])
        peak = int(np.argmax(np.convolve(hist, np.ones(5), mode="same")))
        select = np.abs(xs-peak) <= max(4, int(0.06*w))
        xx, yy = xs[select], ys[select]
        if len(xx) < 10 or np.ptp(yy) < 0.6*h_box:
            raise ValueError("Gate post has insufficient visible height")
        ya, yb = (int(v) for v in np.percentile(yy, [1, 99]))
        # extend over black end bands: post pixels (paint or dark) in the post's columns
        column = (mask | dark)[:, max(0, peak-2):peak+3].any(axis=1)
        reach, gap = int(0.15*h_box), 2
        for step in (-1, 1):
            y, missed, moved = (ya, 0, 0) if step < 0 else (yb, 0, 0)
            while 0 <= y+step < h_box and moved < reach and missed <= gap:
                y += step
                moved += 1
                missed = 0 if column[y] else missed+1
            end = y - step*missed
            if step < 0:
                ya = min(ya, end)
            else:
                yb = max(yb, end)
        top = np.median(xx[yy <= ya+max(3, 0.08*h_box)]) if np.any(yy <= ya+max(3, 0.08*h_box)) else np.median(xx)
        bottom = np.median(xx[yy >= yb-max(3, 0.08*h_box)]) if np.any(yy >= yb-max(3, 0.08*h_box)) else np.median(xx)
        posts.append((np.median(xx), [top+x0, ya+y0], [bottom+x0, yb+y0]))
    posts.sort(key=lambda p: p[0])
    if posts[1][0]-posts[0][0] < 0.45*w:
        raise ValueError("Gate posts are not sufficiently separated")
    return np.array([posts[0][1], posts[0][2], posts[1][2], posts[1][1]], dtype=float)


def _gate_keypoints_hsv(image, bbox, post_colours=('red', 'green')):
    import cv2
    cx, cy, w, h = bbox
    x0, y0 = max(0, int(cx-w/2)), max(0, int(cy-h/2))
    x1, y1 = min(image.shape[1], int(cx+w/2)), min(image.shape[0], int(cy+h/2))
    if x1-x0 < 18 or y1-y0 < 18:
        raise ValueError("Gate crop too small")
    hsv = cv2.cvtColor(image[y0:y1,x0:x1], cv2.COLOR_BGR2HSV)
    masks = {'red': cv2.inRange(hsv, (0,70,35), (12,255,255)) | cv2.inRange(hsv, (168,70,35), (180,255,255)),
             'green': cv2.inRange(hsv, (35,55,35), (90,255,255)),
             'orange': cv2.inRange(hsv, (8,90,60), (24,255,255))}
    if tuple(post_colours) == ('orange', 'orange'):
        # Both posts share a colour: split the crop into left and right halves.
        mask = masks['orange']
        half = mask.shape[1] // 2
        left, right = mask.copy(), mask.copy()
        left[:, half:] = 0
        right[:, :half] = 0
        post_masks = [left, right]
    else:
        post_masks = [masks[post_colours[0]], masks[post_colours[1]]]
    posts = []
    for mask in post_masks:
        ys, xs = np.nonzero(mask)
        if len(xs) < 14:
            raise ValueError("Both gate post colours are required")
        # Crossbars and background colour are discarded around the dominant column.
        hist = np.bincount(xs, minlength=mask.shape[1])
        peak = int(np.argmax(np.convolve(hist, np.ones(5), mode="same")))
        select = np.abs(xs-peak) <= max(4, int(0.06*w))
        xx, yy = xs[select], ys[select]
        if len(xx) < 10 or np.ptp(yy) < 0.6*h:
            raise ValueError("Gate post has insufficient visible height")
        ya, yb = np.percentile(yy, [1,99])
        top = np.median(xx[yy <= ya+max(3,0.08*h)])
        bottom = np.median(xx[yy >= yb-max(3,0.08*h)])
        posts.append((np.median(xx), [top+x0,ya+y0], [bottom+x0,yb+y0]))
    posts.sort(key=lambda p:p[0])
    if posts[1][0]-posts[0][0] < 0.45*w:
        raise ValueError("Gate posts are not sufficiently separated")
    return np.array([posts[0][1],posts[0][2],posts[1][2],posts[1][1]])
