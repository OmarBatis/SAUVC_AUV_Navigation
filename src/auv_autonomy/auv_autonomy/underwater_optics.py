"""SIMULATION ONLY: underwater image formation applied to Gazebo's clear-water renders.

Gazebo renders the pool as if it were filled with air: a red flare 15 m away looks
as crisp and saturated as one at 1 m, the water never tints anything and the
camera never blurs or saturates. This module turns each render into what a real
camera in pool water would deliver. It is used ONLY by the simulated camera chain
(water_effects_node: a sensor generator with access to simulation truth, like
sim_sensors); the vehicle software never imports it.

Image formation per colour channel c (linear radiance, 0..1):

    I_c = J_c * E(p) * exp(-K_c * depth(p)) * exp(-beta_c * d)  +  B_c * (1 - exp(-beta_c * d))

  J       Gazebo render of the surface point p seen through the pixel (sRGB -> linear)
  E(p)    illumination: global light level, an optional shadow band, caustics on the floor
  depth   depth of p below the surface (sun/overhead light travels that far through water)
  d       range camera -> p along the pixel ray, ray cast against the pool and the props
          of the private scenario (dynamic balls from /sim/world_state)
  beta_c  beam attenuation (absorption + scattering): red >> green > blue in water
  B_c     veiling light (backscatter of an infinitely long water path)

followed by forward scattering (range-dependent blur), suspended particles, bubble
bursts (partial occlusion), camera auto-exposure (exposure time + analog gain),
motion blur over the exposure time from the true camera motion, defocus,
vignetting, shot + read noise, white balance (auto or fixed) and 8-bit sRGB output.
Rays reaching the water surface see the sky inside Snell's window (48.6 deg from
the zenith) and the total-internal-reflection image of the pool (veiling light)
outside it.

Every random quantity is drawn per run from the layout seed (sample_water), so a
seed reproduces the same water, light and camera; profiles: clear (pass-through),
pool (nominal competition pool), turbid and dim (stress tests).
"""
import math

import cv2
import numpy as np

from .scenario import (POOL_X, POOL_Y, GATE_SPAN, GATE_HEIGHT, GATE_POST, ORANGE_FLARE_DIAMETER,
                       ORANGE_FLARE_HEIGHT, TASK_FLARE_DIAMETER, TASK_FLARE_HEIGHT, DRUM_RADIUS, DRUM_DEPTH,
                       GOLF_BALL_RADIUS, PAYLOAD_BALL_RADIUS, SQUARE_SIZE, SQUARE_TUBE_RADIUS, SQUARE_MARKER_DEPTH,
                       QUAL_GATE_WIDTH, QUAL_GATE_DEPTH, QUAL_POST, payload_ball_pose)
from .geometry import yaw_matrix
from . import pool

SNELL_WINDOW_COS = math.cos(math.radians(48.6))     # critical angle water -> air

# Profiles and the per-run draw live in water_profiles.py (no OpenCV import at launch time).
from .water_profiles import WATER_PROFILES, sample_water  # noqa: F401  (re-exported)


# ── Scene: ray casting against the pool and the props ────────────────────────
class _Cylinder:
    """Finite cylinder with end caps (axis from p0 to p1)."""
    def __init__(self, p0, p1, radius):
        self.p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        axis = p1 - self.p0
        self.length = float(np.linalg.norm(axis))
        self.axis = axis / self.length
        self.radius = float(radius)
        self.centre = (self.p0 + p1) / 2
        self.bound = math.hypot(self.length / 2, self.radius)

    def widened(self, radius):
        return _Cylinder(self.p0, self.p0 + self.axis * self.length, radius)

    def hit(self, origin, dirs):
        a, r = self.axis, self.radius
        w = origin - self.p0
        wa = float(w @ a)
        w_perp = w - wa * a
        c = float(w_perp @ w_perp) - r * r
        da = dirs @ a
        dw = dirs @ w_perp
        A = np.maximum(1. - da * da, 1e-12)
        disc = dw * dw - A * c
        t = np.full(len(dirs), np.inf, np.float32)
        ok = disc >= 0
        if ok.any():
            root = np.sqrt(disc[ok])
            t1 = (-dw[ok] - root) / A[ok]
            t2 = (-dw[ok] + root) / A[ok]
            ts = np.where(t1 > 1e-6, t1, t2)
            s = wa + ts * da[ok]
            valid = (ts > 1e-6) & (s >= 0) & (s <= self.length)
            sub = np.full(ok.sum(), np.inf, np.float32)
            sub[valid] = ts[valid]
            t[ok] = sub
        safe = np.where(np.abs(da) > 1e-9, da, 1e-9)
        for cap in (0., self.length):
            tc = (cap - wa) / safe
            radial = c + r * r + 2 * tc * dw + tc * tc * A
            valid = (tc > 1e-6) & (radial <= r * r)
            t = np.where(valid & (tc < t), tc, t)
        return t


class _Sphere:
    def __init__(self, centre, radius):
        self.centre, self.radius = np.asarray(centre, float), float(radius)
        self.bound = self.radius

    def widened(self, radius):
        return _Sphere(self.centre, radius)

    def hit(self, origin, dirs):
        w = origin - self.centre
        b = dirs @ w
        c = float(w @ w) - self.radius ** 2
        disc = b * b - c
        t = np.full(len(dirs), np.inf, np.float32)
        ok = disc >= 0
        root = np.sqrt(np.where(ok, disc, 0.))
        t1, t2 = -b - root, -b + root
        ts = np.where(t1 > 1e-6, t1, t2)
        valid = ok & (ts > 1e-6)
        t[valid] = ts[valid]
        return t


# Floor of the SAUVC 2027 competition pool (pool.py: 1.28 m -> 2.0 m along the length).
FLOOR, WALL, SURFACE, PROP = 1, 2, 3, 4


def scene_primitives(layout):
    """Static optical primitives of the props (sizes from scenario.py, poses from the layout)."""
    prims = []
    for p in layout.get('props', []):
        kind, x, y, z = p['kind'], p['x'], p['y'], p.get('z', 0.)
        if kind in ('red_flare', 'yellow_flare', 'blue_flare'):
            prims.append(_Cylinder([x, y, z], [x, y, z + TASK_FLARE_HEIGHT], TASK_FLARE_DIAMETER / 2))
            prims.append(_Cylinder([x, y, z], [x, y, z + .02], .06))
        elif kind == 'orange_flare':
            prims.append(_Cylinder([x, y, z], [x, y, z + ORANGE_FLARE_HEIGHT], ORANGE_FLARE_DIAMETER / 2))
        elif kind in ('red_drum', 'blue_drum'):
            prims.append(_Cylinder([x, y, z], [x, y, z + DRUM_DEPTH], DRUM_RADIUS))
        elif kind == 'unknown_obstacle':
            prims.append(_Cylinder([x, y, z], [x, y, z + p['height']], p['radius']))
        elif kind == 'gate':
            tangent = yaw_matrix(p['yaw']) @ np.array([0., 1., 0.])
            base = np.array([x, y, z])
            tops = []
            for sign in (-1, 1):
                foot = base + sign * GATE_SPAN / 2 * tangent
                prims.append(_Cylinder(foot, foot + [0, 0, GATE_HEIGHT], GATE_POST / 2 + .005))
                tops.append(foot + [0, 0, GATE_HEIGHT + .01])
            prims.append(_Cylinder(tops[0], tops[1], .021))
            prims.append(_Cylinder(tops[0] - [0, 0, GATE_HEIGHT - .005], tops[1] - [0, 0, GATE_HEIGHT - .005], .016))
        elif kind == 'qualification_gate':
            tangent = yaw_matrix(p.get('yaw', 0.)) @ np.array([0., 1., 0.])
            base = np.array([x, y, 0.])
            half = (QUAL_GATE_WIDTH + QUAL_POST) / 2
            for sign in (-1, 1):
                top = base + sign * half * tangent
                prims.append(_Cylinder(top - [0, 0, QUAL_GATE_DEPTH], top, QUAL_POST / 2 * 1.2))
            prims.append(_Cylinder(base - half * tangent - [0, 0, QUAL_GATE_DEPTH - QUAL_POST / 2],
                                   base + half * tangent - [0, 0, QUAL_GATE_DEPTH - QUAL_POST / 2], QUAL_POST / 2 * 1.2))
            prims.append(_Cylinder(base - half * tangent - [0, 0, .015], base + half * tangent - [0, 0, .015], .018))
        elif kind == 'surfacing_square':
            rot = yaw_matrix(p['yaw'])
            centre, half = np.array([x, y, 0.]), SQUARE_SIZE / 2
            corners = [centre + rot @ np.array(c) for c in
                       ([half, half, 0.], [-half, half, 0.], [-half, -half, 0.], [half, -half, 0.])]
            for i in range(4):
                prims.append(_Cylinder(corners[i], corners[(i + 1) % 4], SQUARE_TUBE_RADIUS))
            for mx in (-half, 0., half):
                for my in (-half, 0., half):
                    if mx or my:
                        m = centre + rot @ np.array([mx, my, -SQUARE_MARKER_DEPTH])
                        prims.append(_Cylinder(m - [0, 0, .06], m + [0, 0, .06], .04))
    return prims


class OpticalScene:
    """Range image of the pool + props seen from a camera (simulation truth)."""
    def __init__(self, layout):
        self.static = scene_primitives(layout)
        self.radius = {b['name']: GOLF_BALL_RADIUS for b in layout.get('golf_balls', [])}
        self.dynamic = {b['name']: _Sphere([b['x'], b['y'], b['z']], GOLF_BALL_RADIUS)
                        for b in layout.get('golf_balls', [])}
        if layout.get('payload_ball'):
            self.radius['payload_ball'] = PAYLOAD_BALL_RADIUS
            self.dynamic['payload_ball'] = _Sphere(payload_ball_pose(layout), PAYLOAD_BALL_RADIUS)

    def update_objects(self, objects):
        """objects: name -> [x, y, z, ...] world poses (balls move when flares are bumped)."""
        for name, pose in objects.items():
            if name in self.radius:
                self.dynamic[name] = _Sphere(pose[:3], self.radius[name])

    def ranges(self, origin, dirs, axis=None, half_fov=None, pixel_angle=0.):
        """Nearest hit per ray. dirs (N, 3) unit vectors in the world frame.
        Returns (range [m] float32, hit kind uint8: FLOOR/WALL/SURFACE/PROP).
        pixel_angle > 0 widens primitives thinner than ~0.7 ray spacing (thin flare rods at
        range) so a coarse range image cannot miss them."""
        origin = np.asarray(origin, float)
        n = len(dirs)
        best = np.full(n, np.inf, np.float32)
        kind = np.zeros(n, np.uint8)
        dx, dy, dz = dirs[:, 0], dirs[:, 1], dirs[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            # Water surface (z = 0), seen from below.
            t = np.where(dz > 1e-9, -origin[2] / dz, np.inf)
            self._take(best, kind, t, SURFACE)
            # Walls (inner faces), only below the surface.
            for value, comp, o in ((POOL_X, dx, origin[0]), (-POOL_X, dx, origin[0]),
                                   (POOL_Y, dy, origin[1]), (-POOL_Y, dy, origin[1])):
                t = (value - o) / comp
                t = np.where((t > 1e-6) & (origin[2] + t * dz <= 0.), t, np.inf)
                self._take(best, kind, t, WALL)
            # Floor: shallow flat / slope / deep flat planes of the competition pool.
            self._take(best, kind, pool.floor_intersections(origin, dirs).astype(np.float32), FLOOR)
        finite = best[np.isfinite(best)]
        farthest = float(finite.max()) if finite.size else np.inf
        for prim in self.static + list(self.dynamic.values()):
            v = prim.centre - origin
            distance = float(np.linalg.norm(v))
            if distance > prim.bound:
                if distance - prim.bound > farthest:
                    continue
                u = v / distance
                alpha = math.asin(min(1., prim.bound / distance))
                if axis is not None and u @ axis < math.cos(min(math.pi, half_fov + alpha)):
                    continue
                index = np.flatnonzero(dirs @ u >= math.cos(alpha))
            else:
                index = np.arange(n)
            if index.size == 0:
                continue
            minimum = .7 * pixel_angle * distance
            if pixel_angle > 0 and prim.radius < minimum:
                t = prim.widened(minimum).hit(origin, dirs[index])
            else:
                t = prim.hit(origin, dirs[index])
            closer = t < best[index]
            best[index[closer]] = t[closer]
            kind[index[closer]] = PROP
        return best, kind

    @staticmethod
    def _take(best, kind, t, code):
        closer = t < best
        best[closer] = t[closer]
        kind[closer] = code


# ── Camera model ─────────────────────────────────────────────────────────────
def srgb_to_linear(u8):
    x = u8.astype(np.float32) / 255.
    return np.where(x <= .04045, x / 12.92, ((x + .055) / 1.055) ** 2.4).astype(np.float32)


def linear_to_srgb(x):
    x = np.clip(x, 0., 1.)
    y = np.where(x <= .0031308, x * 12.92, 1.055 * np.power(x, 1 / 2.4) - .055)
    return np.clip(y * 255. + .5, 0, 255).astype(np.uint8)


SRGB_TO_LINEAR = srgb_to_linear(np.arange(256, dtype=np.uint8))
LINEAR_TO_SRGB = linear_to_srgb(np.arange(4096, dtype=np.float32) / 4095.)


class WaterCamera:
    """Per-camera state (exposure, white balance, bubbles) and the formation pipeline.

    rotation_optical: base <- optical rotation, mount: camera position in base."""
    def __init__(self, params, k, width, height, rotation_optical, mount, seed=0, name='front', range_scale=.5):
        self.p = params
        self.k = np.asarray(k, float).reshape(3, 3)
        self.width, self.height = int(width), int(height)
        self.rotation_optical, self.mount = np.asarray(rotation_optical, float), np.asarray(mount, float)
        self.name = name
        self.rng = np.random.default_rng([int(seed) & 0xFFFFFFFF, sum(map(ord, name)), 0xC4])
        self.range_scale = float(range_scale)
        sw, sh = max(8, int(round(self.width * self.range_scale))), max(6, int(round(self.height * self.range_scale)))
        self.range_shape = (sh, sw)
        u, v = np.meshgrid((np.arange(sw) + .5) * self.width / sw - .5, (np.arange(sh) + .5) * self.height / sh - .5)
        rays = np.stack([(u - self.k[0, 2]) / self.k[0, 0], (v - self.k[1, 2]) / self.k[1, 1], np.ones_like(u)], -1)
        self.rays = (rays / np.linalg.norm(rays, axis=-1, keepdims=True)).reshape(-1, 3)
        corner = np.array([(0 - self.k[0, 2]) / self.k[0, 0], (0 - self.k[1, 2]) / self.k[1, 1], 1.])
        self.half_fov = math.atan(np.linalg.norm(corner[:2]))
        self.pixel_angle = float(self.width / sw / self.k[0, 0])     # radians per range-image pixel
        self.noise_bank = None
        yy, xx = np.mgrid[0:self.height, 0:self.width].astype(np.float32)
        radius2 = ((xx - self.k[0, 2]) / (self.width / 2)) ** 2 + ((yy - self.k[1, 2]) / (self.height / 2)) ** 2
        self.vignette = (1. - params['vignetting'] * np.clip(radius2 / 2., 0., 1.)).astype(np.float32)[..., None]
        self.gain = None                 # auto-exposure: total gain relative to the base exposure
        self.wb = np.array(params['wb_gains'], np.float32)
        self.last_t = None
        self.bubbles = []                # [x, y, r, vx, vy, t_end, alpha]
        self.stats = {'frames': 0, 'exposure_ms': 0., 'gain': 0., 'blur_px': 0.}

    # Illumination of surface points: light level, shadow band, floor caustics.
    def _illumination(self, points, kind, t):
        p = self.p
        e = np.full(len(points), p['light'], np.float32)
        shadow = p.get('shadow')
        if shadow:
            s = points[:, 0] * shadow['normal'][0] + points[:, 1] * shadow['normal'][1] - shadow['offset']
            e *= (1. - shadow['strength'] / (1. + np.exp(-s / max(.1, shadow['width'] / 4.)))).astype(np.float32)
        if p['caustics'] > 0:
            floor = kind == FLOOR
            if floor.any():
                q = points[floor]
                a0 = p['caustic_angle']
                waves = 0.
                for i, (scale, speed) in enumerate(((13., 1.3), (17., -1.1), (21., .9))):
                    a = a0 + i * 2.1
                    waves = waves + np.sin(scale * (q[:, 0] * math.cos(a) + q[:, 1] * math.sin(a))
                                           + speed * t + p['caustic_phase'][i])
                ridge = (1. - np.abs(waves / 3.)) ** 4
                e[floor] *= (1. + p['caustics'] * (ridge / .22 - 1.)).astype(np.float32)
        return e

    def process(self, rgb, t, rotation_world_base, position_world_base, scene, omega_base=None, velocity_base=None):
        """rgb: HxWx3 uint8 render. Returns the degraded HxWx3 uint8 image (RGB)."""
        p = self.p
        h, w = rgb.shape[:2]
        if (h, w) != (self.height, self.width):
            raise ValueError('image size %dx%d does not match camera info %dx%d' % (w, h, self.width, self.height))
        dt = 0. if self.last_t is None or t <= self.last_t else min(.5, t - self.last_t)
        self.last_t = t
        r_wc = rotation_world_base @ self.rotation_optical
        origin = position_world_base + rotation_world_base @ self.mount
        dirs = (self.rays @ r_wc.T).astype(np.float32)
        d, kind = scene.ranges(origin, dirs, axis=r_wc[:, 2], half_fov=self.half_fov, pixel_angle=self.pixel_angle)
        d = np.minimum(d, 60.).astype(np.float32)
        points = origin + dirs * d[:, None]
        depth = np.clip(-points[:, 2], 0., 6.).astype(np.float32)
        # Per-ray coefficients at range resolution: image = J * A + C.
        beta = np.array(p['beta'], np.float32)
        veil = np.array(p['veil'], np.float32) * p['light']
        transmission = np.exp(-beta * d[:, None])
        a = (self._illumination(points, kind, t)[:, None] * np.exp(-beta * p['downwelling'] * depth[:, None])
             * transmission)
        c = veil * (1. - transmission)
        # Rays reaching the surface: sky inside Snell's window, mirror image (veil) outside.
        surface = kind == SURFACE
        if surface.any():
            window = surface & (dirs[:, 2] > SNELL_WINDOW_COS)
            sky = np.array([.92, .96, 1.], np.float32) * p['sky'] * p['light']
            a[surface] = 0.
            c[surface] = veil
            c[window] = sky * transmission[window] + veil * (1. - transmission[window])
        scatter = (1. - np.exp(-p['forward_scatter'] * d))[:, None]
        coefficients = np.concatenate([a, c, scatter], axis=1).astype(np.float32)
        sh, sw = self.range_shape
        coefficients = coefficients.reshape(sh, sw, 7)
        if (sh, sw) != (h, w):
            coefficients = np.dstack([cv2.resize(coefficients[..., i:i + 4] if i == 0 else coefficients[..., i:],
                                                 (w, h), interpolation=cv2.INTER_LINEAR).reshape(h, w, -1)
                                      for i in (0, 4)])
        image = SRGB_TO_LINEAR[rgb] * coefficients[..., :3] + coefficients[..., 3:6]
        if p['forward_scatter'] > 0:
            weight = coefficients[..., 6:7]
            image = image + (cv2.GaussianBlur(image, (0, 0), 1.6) - image) * weight
        image = self._particles(image)
        image = self._bubbles(image, t, dt)
        image *= self.vignette
        # Auto-exposure: exposure time first (motion blur), then analog gain (noise).
        level = float(np.mean(image[::4, ::4]))
        wanted = p['target_level'] / max(level, 1e-4)
        if self.gain is None:
            self.gain = wanted
        else:
            self.gain += (wanted - self.gain) * (1. - math.exp(-dt / .35))
        base = p['exposure_ms']
        exposure = float(np.clip(base * self.gain, .5, p['max_exposure_ms']))
        analog = float(np.clip(self.gain * base / exposure, 1., p['max_gain']))
        image *= exposure / base * analog
        blur = self._motion_blur(rotation_world_base, omega_base, velocity_base, float(np.median(d)), exposure)
        if blur is not None:
            image = cv2.filter2D(image, -1, blur, borderType=cv2.BORDER_REFLECT)
        if p['defocus'] >= .3:
            image = cv2.GaussianBlur(image, (0, 0), p['defocus'])
        # Sensor noise (linear, 0..255 DN): shot noise grows with signal, read noise with gain.
        dn = np.clip(image, 0., 1.) * 255.
        sigma = np.sqrt(p['shot_noise'] * dn + (p['read_noise'] * analog) ** 2)
        dn += self._noise(dn.shape) * sigma
        image = self._white_balance(dn * (1. / 255.), dt)
        self.stats['frames'] += 1
        self.stats['exposure_ms'], self.stats['gain'] = exposure, analog
        return LINEAR_TO_SRGB[np.clip(image * 4095. + .5, 0, 4095).astype(np.int16)]

    def _noise(self, shape):
        """Unit Gaussian noise from a small bank of frames, randomly shifted (fast)."""
        if self.noise_bank is None or self.noise_bank[0].shape != shape:
            self.noise_bank = [self.rng.standard_normal(shape, dtype=np.float32) for _ in range(3)]
        bank = self.noise_bank[int(self.rng.integers(3))]
        dy, dx = int(self.rng.integers(shape[0])), int(self.rng.integers(shape[1]))
        return np.roll(bank, (dy, dx), axis=(0, 1))

    def _white_balance(self, image, dt):
        """Camera white balance. Auto: grey-world estimate restricted to the gains a camera
        ISP can reach for natural illuminants (red/green 0.85-1.9, blue/green 0.75-1.35)
        and applied at 75 % (cameras do not fully neutralise a water cast). Fixed: the
        per-run preset gains (no adaptation; the pool stays cyan)."""
        if self.p['auto_white_balance']:
            sample = image[::6, ::6].reshape(-1, 3)
            lum = sample.mean(axis=1)
            mid = (lum > .03) & (lum < .9)
            if mid.sum() > 50:
                means = sample[mid].mean(axis=0) + 1e-4
                target = np.array([np.clip(means[1] / means[0], .85, 1.9), 1.,
                                   np.clip(means[1] / means[2], .75, 1.35)], np.float32)
                target = 1. + .75 * (target - 1.)
                self.wb += (target - self.wb) * (1. - math.exp(-dt / 1.)) if dt > 0 else (target - self.wb)
        return image * self.wb

    def _particles(self, image):
        p = self.p
        n = p['particles']
        if n <= 0:
            return image
        h, w = image.shape[:2]
        xs = self.rng.integers(0, w, n)
        ys = self.rng.integers(0, h, n)
        level = (self.rng.uniform(.3, 1., n) * p['particle_level']).astype(np.float32)
        overlay = np.zeros((h, w), np.float32)
        overlay[ys, xs] = level
        big = n // 6
        if big:
            overlay[ys[:big], np.minimum(xs[:big] + 1, w - 1)] = level[:big]
            overlay[np.minimum(ys[:big] + 1, h - 1), xs[:big]] = level[:big]
        overlay = cv2.GaussianBlur(overlay, (0, 0), .7)
        return image + overlay[..., None] * np.array([.85, .95, 1.], np.float32)

    def _bubbles(self, image, t, dt):
        p = self.p
        h, w = image.shape[:2]
        scale = w / 400.
        if dt > 0 and self.rng.random() < 1. - math.exp(-p['bubble_rate'] * dt):
            cx, cy = self.rng.uniform(.1 * w, .9 * w), self.rng.uniform(.4 * h, 1.1 * h)
            for _ in range(int(self.rng.integers(4, 20))):
                self.bubbles.append([cx + self.rng.normal(0, 25 * scale), cy + self.rng.normal(0, 20 * scale),
                                     self.rng.uniform(2., 10.) * scale, self.rng.normal(0, 10 * scale),
                                     -self.rng.uniform(40, 110) * scale, t + self.rng.uniform(.6, 1.8),
                                     self.rng.uniform(.35, .8)])
        alive = []
        for b in self.bubbles:
            b[0] += b[3] * dt
            b[1] += b[4] * dt
            if t < b[5] and -b[2] < b[1] < h + b[2]:
                alive.append(b)
        self.bubbles = alive
        if not alive:
            return image
        mask = np.zeros((h, w), np.float32)
        rim = np.zeros((h, w), np.float32)
        for x, y, r, _, _, _, alpha in alive:
            centre = (int(round(x)), int(round(y)))
            cv2.circle(mask, centre, int(round(r)), alpha, -1, cv2.LINE_AA)
            cv2.circle(rim, centre, int(round(r)), alpha, max(1, int(round(r / 4))), cv2.LINE_AA)
        mask = np.clip(mask, 0., 1.)[..., None]
        rim = np.clip(rim, 0., 1.)[..., None]
        bright = np.array([.75, .82, .88], np.float32) * self.p['light']
        image = image * (1. - .55 * mask) + bright * .45 * mask
        return image * (1. - .35 * rim) + bright * rim * .35

    def _motion_blur(self, rotation_world_base, omega_base, velocity_base, distance, exposure_ms):
        """Linear blur over the exposure from the camera's true rotation and translation."""
        if omega_base is None:
            return None
        omega_c = self.rotation_optical.T @ np.asarray(omega_base, float)
        v_c = self.rotation_optical.T @ np.asarray(velocity_base if velocity_base is not None else [0, 0, 0], float)
        f = self.k[0, 0]
        z = max(.3, distance)
        flow = np.array([f * (-omega_c[1] - v_c[0] / z), f * (omega_c[0] - v_c[1] / z)])
        length = float(np.linalg.norm(flow)) * exposure_ms * 1e-3
        self.stats['blur_px'] = length
        if length < .75:
            return None
        length = min(length, 25.)
        size = 2 * int(math.ceil(length / 2)) + 1
        kernel = np.zeros((size, size), np.float32)
        direction = flow / np.linalg.norm(flow)
        c = size // 2
        a = (c - direction * length / 2, c + direction * length / 2)
        cv2.line(kernel, tuple(int(round(v)) for v in a[0]), tuple(int(round(v)) for v in a[1]), 1., 1, cv2.LINE_AA)
        total = kernel.sum()
        return None if total <= 0 else kernel / total
