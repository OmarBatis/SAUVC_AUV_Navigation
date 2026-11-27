"""Metric optical-flow odometry on a measured local surface plane (v3).

Inputs per image: down-camera pixels, calibrated CameraInfo, IMU attitude
(interpolated to the image time by the node), and a plane fitted to measured
bottom-sonar returns. No floor depth prior, commanded velocity, landmark truth
or simulator pose enters this estimator. It is local plane-assisted VO, not
loop-closing SLAM or tightly coupled VIO.

Changes from v2.4 (each traced to native-Gazebo evidence, see docs):
* Self-occlusion: a pixel mask excludes fixed robot structure (and the claw
  when extended). v2.4 tracked static hydrophone discs under the lens and
  reported ~11 % of the true travel with small covariance.
* Prediction-seeded KLT: the previous measured velocity and the IMU rotation
  predict each feature's flow; a shallow pyramid is then refined from that
  guess. On a periodic tile grid an unseeded deep pyramid can converge one
  tile period away.
* Static-cluster rejection: when the robot is known to move, features whose
  image motion is ~zero are excluded before the robust consensus.
* Covariance: per-frame random error is the STANDARD ERROR of the inlier mean
  (inflated for correlation); systematic scale/heading error grows with
  DISTANCE TRAVELLED since the last reference; gaps grow uncertainty by the
  velocity uncertainty and a physical acceleration bound. v2.4 added per-point
  scatter every frame and (0.5 * v_max * gap)^2 per late frame, so a
  stationary robot exceeded 0.6 m std within seconds.
"""
import itertools
import math

import cv2
import numpy as np

from .keyframes import VisualKeyframes


def fit_plane(points, tolerance=.035, minimum=5):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < minimum:
        raise ValueError('Insufficient bottom-sonar returns')
    ids = np.asarray(list(itertools.islice(itertools.combinations(range(len(points)), 3), 100)))
    triples = points[ids]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    usable = lengths > 1e-6
    best = None
    if usable.any():
        normals = normals[usable] / lengths[usable, None]
        origins = triples[usable, 0]
        residuals = np.abs(points @ normals.T - np.sum(origins * normals, axis=1)[None, :])
        masks = residuals < tolerance
        best = masks[:, np.argmax(masks.sum(axis=0))]
    if best is None or best.sum() < minimum:
        raise ValueError('No dominant planar sonar surface')
    selected = points[best]
    center = selected.mean(axis=0)
    _, _, v = np.linalg.svd(selected - center)
    n = v[-1]
    if n[2] < 0:
        n = -n
    distance = float(n @ center)
    residual = float(np.sqrt(np.mean(((selected - center) @ n) ** 2)))
    if distance < .15 or distance > 8 or n[2] < .65 or residual > tolerance:
        raise ValueError('Unusable surface plane')
    return n, distance, residual, int(best.sum())


def texture_period(gray, crop=256, threshold=.45):
    """Smallest strong repetition period [px] of the image texture (inf if none).

    Normalised autocorrelation of a central crop (FFT). A periodic tile grid
    gives secondary peaks at the tile period; image registration is ambiguous
    by integer multiples of that shift.
    """
    g = np.asarray(gray, np.float32)
    h, w = g.shape
    s = min(crop, h, w)
    patch = g[(h - s) // 2:(h + s) // 2, (w - s) // 2:(w + s) // 2]
    patch = patch - patch.mean()
    std = patch.std()
    if std < 2.:
        return float('inf')
    window = np.outer(np.hanning(s), np.hanning(s)).astype(np.float32)
    spectrum = np.fft.rfft2(patch * window)
    correlation = np.fft.fftshift(np.fft.irfft2(np.abs(spectrum) ** 2, s=patch.shape))
    correlation /= max(float(correlation.max()), 1e-9)
    c = s // 2
    yy, xx = np.indices(correlation.shape)
    radius = np.hypot(yy - c, xx - c)
    # Exclude the zero-lag lobe and its shoulders: start beyond 2.5x the radius at
    # which the radially averaged correlation first drops below 0.5.
    rbins = np.bincount(np.round(radius).astype(int).ravel(), correlation.ravel()) / \
        np.maximum(1, np.bincount(np.round(radius).astype(int).ravel()))
    below = np.flatnonzero(rbins[1:] < .5)
    lobe = float(below[0] + 1) if len(below) else 4.
    candidates = (radius > max(10., 2.5 * lobe)) & (radius < s / 3) & (correlation > threshold)
    if not candidates.any():
        return float('inf')
    # Local maxima only, then the nearest one defines the ambiguity period.
    local = cv2.dilate(correlation, np.ones((5, 5), np.uint8)) <= correlation + 1e-6
    candidates &= local
    if not candidates.any():
        return float('inf')
    return float(radius[candidates].min())


def plane_points(pixels, camera, rotation, plane):
    """Metric ray/plane intersections in the level (world-aligned) camera frame."""
    normal, distance = plane[0], plane[1]
    rays = camera.rays(pixels)
    denominator = rays @ normal
    with np.errstate(divide='ignore', invalid='ignore'):
        scale = distance / denominator
    points = (rays * scale[:, None]) @ np.asarray(rotation).T
    points[~(scale > 0)] = np.nan
    return points


def metric_translation(previous, current, camera, r0, r1, plane0, plane1, minimum=16, return_inliers=False):
    """Robust camera displacement between two images from tracked plane points.

    Returns (delta_xyz, standard_error_variance, inlier_count[, inlier_mask]).
    The variance is that of the robust mean estimate (per-axis, summed over
    XY), inflated by a correlation factor, NOT the per-point scatter.
    """
    previous, current = np.asarray(previous, float).reshape(-1, 2), np.asarray(current, float).reshape(-1, 2)
    if len(previous) < minimum or len(current) < minimum:
        raise ValueError('Too few surface correspondences')
    displacement = plane_points(previous, camera, r0, plane0) - plane_points(current, camera, r1, plane1)
    good = np.isfinite(displacement).all(axis=1) & (np.linalg.norm(displacement, axis=1) < 1.0)
    if good.sum() < minimum:
        raise ValueError('Too few surface correspondences')
    d = displacement[good]
    center = np.median(d, axis=0)
    error = np.linalg.norm(d - center, axis=1)
    mad = np.median(np.abs(error - np.median(error)))
    threshold = min(.08, max(.012, 3.5 * 1.4826 * mad))
    inliers = error < threshold
    if inliers.sum() < minimum or inliers.sum() < .55 * len(d):
        raise ValueError('Inconsistent surface motion')
    delta = np.median(d[inliers], axis=0)
    scatter = float(np.mean(np.sum((d[inliers, :2] - delta[:2]) ** 2, axis=1)))
    # Standard error of a median ~ 1.25^2 * sigma^2 / n; x4 for feature correlation.
    variance = max(1e-8, 4.0 * 1.5625 * scatter / inliers.sum())
    if return_inliers:
        mask = np.zeros(len(previous), bool)
        mask[np.flatnonzero(good)[inliers]] = True
        return delta, variance, int(inliers.sum()), mask
    return delta, variance, int(inliers.sum())


class SonarVisualOdometry:
    """Plane-assisted VO with an explicit, physically motivated uncertainty model.

    Total horizontal variance (isotropic, m^2):
        P = P_ref + P_random + (k_sys * D)^2
    P_ref    variance of the last reference (start = 0.05^2, or a verified
             keyframe / landmark correction),
    P_random accumulated standard-error and gap terms since that reference,
    D        distance travelled since that reference,
    k_sys    systematic scale + heading error per metre (configurable).
    """

    def __init__(self, minimum=16, max_speed=1.2, scale_error=.015, heading_error=.010,
                 acceleration_bound=.40, max_coast=.50, max_features=500, mask=None, vehicle_speed_bound=.50,
                 zero_motion_threshold=3.0):
        self.minimum, self.max_speed = minimum, max_speed
        self.vehicle_speed_bound = vehicle_speed_bound
        self.zero_motion_threshold = zero_motion_threshold
        self.zero_motion_detections = 0
        self.k_sys = math.hypot(scale_error, heading_error)
        self.acceleration_bound, self.max_coast = acceleration_bound, max_coast
        self.max_features = max_features
        self.static_mask = mask
        self.dynamic_mask = None
        self.previous, self.features = None, None
        self.xy = np.zeros(2)
        self.p_ref, self.p_random, self.distance = .05 ** 2, 0., 0.
        self.outage_var, self.outage_velocity = 0., 0.
        self.first_stamp = None
        self.last_good = None
        self.velocity = np.zeros(3)
        self.velocity_var = .05 ** 2
        self.coasting = False
        self.keyframes = VisualKeyframes()
        self.recovery = None
        self.revision = 0
        self.last_count = 0
        self.last_reason = 'initializing'
        self.period_px, self.period_time = float('inf'), -1e9
        self.ambiguity_rejections = 0

    # ── uncertainty bookkeeping ─────────────────────────────────────────
    @property
    def variance(self):
        return self.p_ref + self.p_random + self.outage_var + (self.k_sys * self.distance) ** 2

    @variance.setter
    def variance(self, value):
        """Set total variance as a new reference (used by verified corrections/tests)."""
        self.p_ref, self.p_random, self.distance, self.outage_var = max(1e-6, float(value)), 0., 0., 0.

    def reset(self):
        mask, k = self.static_mask, (self.k_sys, self.acceleration_bound, self.max_coast, self.vehicle_speed_bound)
        self.__init__(self.minimum, self.max_speed, mask=mask, acceleration_bound=k[1], max_coast=k[2],
                      vehicle_speed_bound=k[3])
        self.k_sys = k[0]

    def set_dynamic_mask(self, mask):
        self.dynamic_mask = mask

    def _mask(self, shape):
        mask = np.full(shape, 255, np.uint8)
        for m in (self.static_mask, self.dynamic_mask):
            if m is not None and m.shape == shape:
                mask = cv2.bitwise_and(mask, m)
        return mask

    def _detect(self, gray):
        """Shi-Tomasi corners selected PER IMAGE CELL with a cell-relative quality level.

        A single global relative threshold lets one high-contrast object (a white golf
        ball on the floor, a lane line, a drum rim) suppress every faint tile corner in
        the rest of the image. Each cell therefore keeps its own best corners (quality
        relative to that cell's strongest response), subject only to a low floor tied to
        the image's median response that rejects texture-free cells. Implemented with one
        minimum-eigenvalue map and a 9x9 non-maximum suppression.
        """
        mask = self._mask(gray.shape)
        rows, cols = 6, 8
        per_cell = max(4, self.max_features // (rows * cols))
        eig = cv2.cornerMinEigenVal(gray, 7)
        if mask is not None:
            eig = np.where(mask > 0, eig, 0.).astype(np.float32)
        peak = float(eig.max()) if eig.size else 0.
        if peak <= 1e-9:
            return None
        # Texture floor: twice the image's typical (median) corner response - independent of
        # its strongest corner, so that one very bright object cannot raise the floor above
        # all the faint tile corners.
        floor = max(1e-7, 2. * float(np.median(eig)))
        local_max = (eig >= cv2.dilate(eig, np.ones((9, 9), np.uint8))) & (eig >= floor)
        ys, xs = np.nonzero(local_max)
        if len(xs) == 0:
            return None
        values = eig[ys, xs]
        height, width = gray.shape[:2]
        cell = (np.minimum(rows - 1, ys * rows // height) * cols + np.minimum(cols - 1, xs * cols // width))
        selected = []
        order = np.lexsort((-values, cell))
        start_index = 0
        while start_index < len(order):
            c = cell[order[start_index]]
            stop = start_index
            while stop < len(order) and cell[order[stop]] == c:
                stop += 1
            members = order[start_index:stop]
            best = values[members[0]]
            keep = members[values[members] >= .02 * best][:per_cell]
            selected.extend(zip(xs[keep], ys[keep]))
            start_index = stop
        return np.asarray(selected, dtype=np.float32).reshape(-1, 1, 2) if selected else None

    def _predicted_pixels(self, pixels, camera, r0, r1, plane, delta):
        """Project previous plane points after the predicted camera displacement."""
        points = plane_points(pixels.reshape(-1, 2), camera, r0, plane) - delta
        cam = points @ np.asarray(r1)  # level -> current optical frame (r1 maps optical->level)
        valid = np.isfinite(cam).all(axis=1) & (cam[:, 2] > .05)
        predicted = pixels.reshape(-1, 2).copy()
        if valid.any():
            predicted[valid] = camera.project(cam[valid])
        return predicted.astype(np.float32).reshape(-1, 1, 2)

    def process(self, gray, camera, rotation, points, stamp, camera_height=None):
        plane = fit_plane(points)
        if self.first_stamp is None:
            self.first_stamp = float(stamp)
        gray = np.asarray(gray, np.uint8)
        rotation = np.asarray(rotation, float)
        delta, velocity = np.zeros(3), np.zeros(3)
        valid, count, reason = False, 0, 'initializing'
        gap = 0.
        self.recovery = None
        if self.previous is not None:
            old, r0, p0, t0 = self.previous
            dt = stamp - t0
            gap = max(0., min(1.0, dt))
            if dt <= 0:
                self.reset()
                reason = 'clock reset'
            elif dt < .6 and self.features is not None and len(self.features) >= self.minimum:
                predicted_delta = self.velocity * dt if self.last_good is not None else np.zeros(3)
                if stamp - self.period_time > 1.0:
                    self.period_px, self.period_time = texture_period(old), stamp
                pixels_per_m = camera.k[0, 0] / max(p0[1], .1)
                velocity_known = self.last_good is not None and stamp - self.last_good <= self.max_coast
                if velocity_known:
                    bound_px = 3. * (math.sqrt(self.velocity_var) * dt + .5 * self.acceleration_bound * dt * dt) * pixels_per_m
                else:
                    # Unknown velocity: only the vehicle's physical speed envelope bounds the motion.
                    bound_px = self.vehicle_speed_bound * dt * pixels_per_m
                ambiguous = bound_px > .45 * self.period_px
                if ambiguous and not velocity_known and self.vehicle_speed_bound * dt * pixels_per_m < .95 * self.period_px:
                    # Visual zero-motion test. Features are tracked with ZERO initial flow and no
                    # pyramid: at rest they all stay within a fraction of a pixel, while a
                    # sub-period shift fails or tracks the true displacement. A full-period alias
                    # is excluded because the vehicle speed envelope cannot cover one period
                    # within dt. This is an image MEASUREMENT of rest, not a command assumption.
                    p_zero, st, _ = cv2.calcOpticalFlowPyrLK(old, gray, self.features, None, winSize=(21, 21), maxLevel=0)
                    if p_zero is not None:
                        ok = st.ravel().astype(bool)
                        flow = np.linalg.norm(p_zero.reshape(-1, 2) - self.features.reshape(-1, 2), axis=1)[ok]
                        if len(flow) >= max(self.minimum, .6 * len(self.features)) and float(np.median(flow)) < .25 \
                                and float(np.percentile(flow, 90)) < .7:
                            self.zero_motion_detections += 1
                            self.velocity[:] = 0.
                            self.velocity_var = .01 ** 2
                            self.last_good = stamp
                            self.p_random += (.01 * dt) ** 2 + self.outage_var
                            self.outage_var, self.outage_velocity = 0., 0.
                            valid, reason, ambiguous = True, 'visual zero-motion detection (stationary)', False
            else:
                ambiguous = False
            if self.previous is not None and dt > 0 and dt < .6 and ambiguous:
                self.ambiguity_rejections += 1
                reason = 'periodic texture: inter-frame motion uncertainty exceeds half a tile period'
            elif valid:
                pass  # zero-motion measurement already applied
            elif dt > 0 and dt < .6 and self.features is not None and len(self.features) >= self.minimum:
                guess = self._predicted_pixels(self.features, camera, r0, rotation, p0, predicted_delta)
                p, status, _ = cv2.calcOpticalFlowPyrLK(old, gray, self.features, guess.copy(), winSize=(21, 21),
                                                        maxLevel=2, flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
                                                        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .01))
                if p is not None:
                    back, ok, _ = cv2.calcOpticalFlowPyrLK(gray, old, p, self.features.copy(), winSize=(21, 21), maxLevel=2,
                                                           flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
                    if back is not None:
                        a, b = self.features.reshape(-1, 2), p.reshape(-1, 2)
                        good = status.ravel().astype(bool) & ok.ravel().astype(bool)
                        good &= np.linalg.norm(back.reshape(-1, 2) - a, axis=1) < .8
                        # Reject a static cluster (self-occlusion/foreground fixed to the robot)
                        # whenever the predicted floor flow is clearly non-zero.
                        predicted_flow = np.linalg.norm(guess.reshape(-1, 2) - a, axis=1)
                        flow = np.linalg.norm(b - a, axis=1)
                        good &= ~((predicted_flow > 2.5) & (flow < .35))
                        mask = self._mask(gray.shape)
                        ib = np.clip(np.round(b).astype(int), [0, 0], [gray.shape[1] - 1, gray.shape[0] - 1])
                        good &= mask[ib[:, 1], ib[:, 0]] > 0
                        if velocity_known:
                            # Per-feature innovation gate: with a measured velocity the flow of every
                            # floor point is predicted to within bound_px (3 sigma). A feature that
                            # registered one stripe/tile period away (consistent aliasing on dense or
                            # periodic texture, e.g. the compressed texture of the centre floor strip)
                            # is rejected individually instead of biasing the consensus.
                            innovation = np.linalg.norm(b - guess.reshape(-1, 2), axis=1)
                            good &= innovation < max(2.0, bound_px) + .5
                        try:
                            delta, variance, count = metric_translation(a[good], b[good], camera, r0, rotation, p0,
                                                                        plane[:2], self.minimum)
                            measured = delta / dt
                            if np.linalg.norm(measured[:2]) > self.max_speed:
                                raise ValueError('Implausible visual speed')
                            # A registration one tile period away from the prediction is an
                            # alias, not motion: reject it rather than lock onto it.
                            jump_px = float(np.linalg.norm((delta - predicted_delta)[:2])) * pixels_per_m
                            if jump_px > .40 * self.period_px:
                                self.ambiguity_rejections += 1
                                raise ValueError('registration disagrees with prediction by ~one texture period')
                            # Velocity: light smoothing; its variance from the measurement.
                            alpha = 1 - math.exp(-dt / .10)
                            self.velocity = (1 - alpha) * self.velocity + alpha * measured
                            self.velocity_var = max(.01 ** 2, (1 - alpha) * self.velocity_var + alpha * variance / max(dt * dt, 1e-4))
                            velocity = self.velocity.copy()
                            self.last_good = stamp
                            self.xy += delta[:2]
                            self.p_random += variance + self.outage_var
                            self.outage_var, self.outage_velocity = 0., 0.
                            self.distance += float(np.linalg.norm(delta[:2]))
                            valid, reason = True, 'tracking'
                        except ValueError as error:
                            reason = str(error)
            elif dt > 0:
                reason = 'image gap or insufficient texture'
        self.coasting = False
        if not valid and self.previous is not None and gap > 0:
            # No displacement measurement for this interval. Propagate with the last
            # MEASURED velocity (decaying) for at most max_coast; uncertainty grows by
            # the velocity uncertainty plus a physical acceleration bound. Commands
            # are never integrated.
            reference_time = self.last_good if self.last_good is not None else self.first_stamp
            since = stamp - reference_time if reference_time is not None else float('inf')
            sigma_v = math.sqrt(self.velocity_var)
            growth = sigma_v * gap + .5 * self.acceleration_bound * gap * gap
            if self.last_good is not None and since <= self.max_coast:
                # Coasting needs a previously MEASURED velocity; a vehicle that has never
                # tracked (e.g. featureless start) has nothing to coast on.
                velocity = self.velocity * math.exp(-since / .5)
                self.xy += velocity[:2] * gap
                self.distance += float(np.linalg.norm(velocity[:2]) * gap)
                self.coasting, valid = True, True
                reason = 'coasting: ' + reason
            else:
                # Unknown motion during a long outage. An unknown but persistent velocity
                # produces error LINEAR in time, so the outage term is recomputed from the
                # whole outage duration (treated as a 2-sigma bound), not summed per frame.
                if self.outage_velocity == 0. and np.linalg.norm(self.velocity[:2]) > 0:
                    self.outage_velocity = float(np.linalg.norm(self.velocity[:2]))
                self.velocity[:] = 0.
                duration = since if math.isfinite(since) else gap
                bound = min(self.vehicle_speed_bound * duration,
                            self.outage_velocity * duration + .5 * self.acceleration_bound * duration ** 2)
                self.outage_var = max(self.outage_var, (bound / 2.) ** 2)
                growth = 0.
            self.p_random += growth * growth
        self.previous = (gray.copy(), rotation.copy(), plane[:2], float(stamp))
        self.features = self._detect(gray)
        self.last_count, self.last_reason = count, reason
        if stamp - self.keyframes.last_attempt >= self.keyframes.interval:
            self.keyframes.last_attempt = stamp
            features = self.keyframes.features(gray)
            if self.keyframes.references:
                recovered = self.keyframes.match(features, gray.shape, camera, rotation, plane, self.xy, self.variance,
                                                 stamp, metric_translation, camera_height, self.max_speed)
                if recovered is not None:
                    self.xy = recovered['xy'].copy()
                    self.variance = recovered['variance']
                    self.recovery = recovered
                    if recovered['correction_m'] > .08:
                        self.revision += 1
                    if not valid:
                        self.velocity[:] = 0.
                        velocity[:] = 0.
                    valid = True
                    reason = 'tracking with verified keyframe recovery'
                    self.last_good = stamp
                    self.coasting = False
                    count = max(count, recovered['inliers'])
            if (valid and not self.coasting and self.variance < .3 ** 2) or (self.last_good is None and reason == 'initializing'):
                self.keyframes.save(features, rotation, plane, self.xy, self.variance, stamp, camera_height)
        return self.xy.copy(), velocity, valid, count, reason, plane
