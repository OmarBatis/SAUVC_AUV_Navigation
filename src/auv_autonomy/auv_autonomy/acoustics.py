"""45 kHz pinger: waveform simulation, detection, direction, localization, association.

Pinger: RJE ULB-362B/45 - 45 kHz (+/-1 kHz), pulse >= 9 ms, about one pulse per
second (manufacturer manual). Frequency detection, direction estimation and
position estimation are separate stages; range is NEVER inferred from frequency.

XYZ Octagon array (v4): TWO piezo hydrophones on a 0.42 m port/starboard baseline
(vehicle.HYDROPHONES). A pair measures one time difference of arrival, i.e. the cosine
of the angle between the source direction and the baseline:

    kappa = u . b_hat = -c (t_1 - t_0) / |b|          (u: unit vector toward the source)

The source lies on a CONE around the baseline: in the horizontal plane two azimuths
(mirror images ahead / behind the baseline), and the pinger's depth below the vehicle
shrinks the horizontal angle at short range. `detect_tdoa` measures kappa (envelope
leading edge for the coarse delay, carrier phase for the fine delay); `ConeAssociation`
and `ConeMap` use kappa directly in a 3-D measurement model, so the mirror ambiguity is
resolved by the vehicle's own motion and heading changes (survey along the mat) and the
elevation is handled exactly. The v3 four-element phase array (`detect_bearing`,
`BearingMap`, `BearingAssociation`) is kept for 4-channel captures.
"""
from dataclasses import dataclass, field
import math

import numpy as np
from scipy.signal import hilbert

from .vehicle import HYDROPHONES as _OCTAGON_HYDROPHONES

SOUND_SPEED = 1480.
# base_link [m]: XYZ Octagon pair (port, starboard). The v3 4-element array is kept for tests.
HYDROPHONES = np.array(_OCTAGON_HYDROPHONES, float)
HYDROPHONES_V3 = np.array([[.214, -.006, -.17], [.226, -.006, -.17], [.214, .006, -.17], [.214, -.006, -.158]])
POOL_WALLS = (-12.5, 12.5, -25., 25.)      # competition pool (simulation default; pass `walls`)


@dataclass
class Bearing:
    valid: bool = False
    frequency: float = 0.
    snr: float = 0.
    direction: np.ndarray = field(default_factory=lambda: np.zeros(3))
    sigma: float = .25
    reason: str = ''
    horizontal_norm: float = 0.


def image_sources(source, floor_z, walls=POOL_WALLS, surface=-.95, floor=.35, wall=.40):
    """First/second-order image sources: (position, reflection coefficient, label)."""
    s = np.asarray(source, float)
    images = [(s, 1., 'direct'), (np.array([s[0], s[1], -s[2]]), surface, 'surface'),
              (np.array([s[0], s[1], 2 * floor_z - s[2]]), floor, 'floor'),
              (np.array([s[0], s[1], -(2 * floor_z - s[2])]), surface * floor, 'floor_surface'),
              (np.array([s[0], s[1], 2 * floor_z + s[2]]), surface * floor, 'surface_floor')]
    xmin, xmax, ymin, ymax = walls
    for axis, limit, name in ((0, xmin, 'wall_x-'), (0, xmax, 'wall_x+'), (1, ymin, 'wall_y-'), (1, ymax, 'wall_y+')):
        mirrored = s.copy()
        mirrored[axis] = 2 * limit - s[axis]
        images.append((mirrored, wall, name))
    return images


def synthesize(source, position, rotation, sample_rate=192000, frequency=45000., snr_db=24., rng=None,
               reflection=None, enabled=True, floor_z=-1.4, multipath=True, interference=None, window=.026,
               array=None, walls=POOL_WALLS):
    """Simulated N-channel PCM for one capture window (truth used only here).
    array: hydrophone positions in base_link (default: the Octagon pair)."""
    rng = np.random.default_rng() if rng is None else rng
    t = np.arange(int(sample_rate * window)) / sample_rate
    array = HYDROPHONES if array is None else np.asarray(array, float)
    microphones = np.asarray(position) + array @ np.asarray(rotation).T
    paths = image_sources(source, floor_z, walls) if multipath else [(np.asarray(source, float), 1., 'direct')]
    if reflection is not None and not multipath:
        paths.append((np.asarray(source, float), float(reflection), 'legacy_echo'))
    direct = np.linalg.norm(np.asarray(source) - microphones, axis=1)
    reference = direct.min()
    phase = rng.uniform(-np.pi, np.pi)
    start = .006
    output = []
    for i in range(len(microphones)):
        signal = np.zeros_like(t)
        for image, coefficient, label in paths:
            distance = np.linalg.norm(image - microphones[i])
            delay = (distance - reference) / SOUND_SPEED + (.0018 if label == 'legacy_echo' else 0.)
            local = t - start - delay
            envelope = np.where((local >= 0) & (local < .009), np.sin(np.pi * np.clip(local / .009, 0, 1)) ** .25, 0.)
            signal += coefficient * envelope * np.sin(2 * np.pi * frequency * local + phase) * direct.min() / max(distance, .3)
        amplitude = 1 / max(.5, direct[i])
        noise = amplitude * 10 ** (-snr_db / 20) * rng.normal(size=len(t))
        if interference:
            f, level = interference
            noise += amplitude * level * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
        output.append((signal * amplitude if enabled else np.zeros_like(signal)) + noise)
    return np.array(output, dtype=np.float32)


def detect_bearing(samples, sample_rate, microphones=HYDROPHONES_V3, target=45000., tolerance=1500., minimum_snr=8.,
                   sound_speed=SOUND_SPEED, window_start=.00005, window_length=.00025):
    """Detect the pinger burst and estimate its direction (base frame)."""
    samples = np.asarray(samples, dtype=float)
    if samples.ndim != 2 or samples.shape[0] != 4 or samples.shape[1] < 512 or not np.isfinite(samples).all():
        return Bearing(reason='invalid four-channel PCM')
    if sample_rate <= 2 * (target + tolerance):
        return Bearing(reason='sample rate violates Nyquist requirement')
    spectrum = np.fft.rfft(samples, axis=1)
    frequencies = np.fft.rfftfreq(samples.shape[1], 1 / sample_rate)
    band = (frequencies >= target - tolerance) & (frequencies <= target + tolerance)
    power = np.abs(spectrum) ** 2
    total = power.mean(axis=0)
    if not band.any() or total[band].sum() < 1e-12:
        return Bearing(reason='no pinger energy')
    index = np.flatnonzero(band)[np.argmax(total[band])]
    frequency = float(frequencies[index])
    noise_band = (frequencies > target - 12000) & (frequencies < target + 12000) & ~band
    noise_density = max(1e-18, float(np.median(total[noise_band])))
    snr = 10 * np.log10(max(1e-18, float(total[band].sum()) / (noise_density * band.sum())))
    if snr < minimum_snr:
        return Bearing(frequency=frequency, snr=snr, reason='pinger SNR below threshold')
    # Narrow band-pass around the detected tone, then the analytic signal.
    wide = (frequencies > frequency - 2500) & (frequencies < frequency + 2500)
    filtered = np.fft.irfft(spectrum * wide[None, :], n=samples.shape[1], axis=1)
    analytic = hilbert(filtered, axis=1)
    envelope = np.abs(analytic)
    level = envelope.mean(axis=0)
    low, high = np.percentile(level, [10, 99])
    if high < 2.0 * max(low, 1e-12):
        return Bearing(frequency=frequency, snr=snr, reason='pulse envelope not observable (continuous tone or noise)')
    starts = np.flatnonzero(level > low + .2 * (high - low))
    if not len(starts):
        return Bearing(frequency=frequency, snr=snr, reason='no pulse onset')
    onset = int(starts[0])
    # Pulse duration check (>= ~5 ms above half level) rejects clicks/impulsive noise.
    above = level > low + .5 * (high - low)
    if above.sum() / sample_rate < .004:
        return Bearing(frequency=frequency, snr=snr, reason='burst shorter than the pinger pulse')
    a = onset + int(window_start * sample_rate)
    b = min(samples.shape[1], a + max(16, int(window_length * sample_rate)))
    if onset < int(.0005 * sample_rate) or b - a < 16:
        return Bearing(frequency=frequency, snr=snr, reason='need a capture containing the pulse leading edge')
    baselines = np.asarray(microphones)[1:] - microphones[0]
    if np.max(np.linalg.norm(baselines, axis=1)) >= sound_speed / (2 * (target + tolerance)):
        return Bearing(frequency=frequency, snr=snr, reason='array baseline needs a phase-unwrapping backend')
    # Leading-edge window: direct path first; surface/floor images share its azimuth.
    window = np.hanning(b - a)
    cross = np.sum(analytic[1:, a:b] * np.conj(analytic[0, a:b]) * window[None, :], axis=1)
    delays = -np.angle(cross) / (2 * np.pi * frequency)
    direction = np.linalg.lstsq(baselines, -sound_speed * np.array(delays), rcond=None)[0]
    horizontal = float(np.linalg.norm(direction[:2]))
    if horizontal > 1.25:
        return Bearing(frequency=frequency, snr=snr, reason='inconsistent horizontal phase (multipath/interference)',
                       horizontal_norm=horizontal)
    if horizontal < .25:
        return Bearing(frequency=frequency, snr=snr, reason='source nearly below/above: azimuth ill-conditioned',
                       horizontal_norm=horizontal)
    azimuth = math.atan2(direction[1], direction[0])
    elevation = math.atan2(direction[2], max(horizontal, 1e-6)) if np.linalg.norm(direction) > 1e-6 else 0.
    unit = np.array([math.cos(azimuth) * math.cos(elevation), math.sin(azimuth) * math.cos(elevation), math.sin(elevation)])
    # Engineering uncertainty (not an empirically calibrated interval): SNR and horizontal consistency.
    sigma = max(.06, min(.35, .05 + abs(min(horizontal, 1.) - .9) * .3 + 1.5 * 10 ** (-snr / 20)))
    return Bearing(True, frequency, float(snr), unit, float(sigma), 'leading-edge phase bearing; range unobserved', horizontal)


class BearingMap:
    """Motion-baseline triangulation of horizontal bearings (local odom frame)."""

    def __init__(self, minimum_baseline=.7):
        self.observations = []
        self.minimum_baseline = minimum_baseline
        self.position, self.covariance = None, None
        self.reason = 'need observations from separated positions'
        self.baseline = 0.

    def add(self, origin, direction, sigma, stamp):
        origin = np.asarray(origin, dtype=float)[:2]
        direction = np.asarray(direction, dtype=float)[:2]
        length = np.linalg.norm(direction)
        if length < .2 or not np.isfinite(origin).all():
            return False
        direction = direction / length
        if self.observations:
            last = self.observations[-1]
            if stamp <= last[3]:
                return False
            if np.linalg.norm(origin - last[0]) < .08:
                return self.position is not None
        self.observations.append((origin, direction, max(.035, float(sigma)), float(stamp)))
        self.observations = self.observations[-100:]
        origins = np.array([o[0] for o in self.observations])
        self.baseline = float(np.max(np.linalg.norm(origins - origins[0], axis=1)))
        if len(origins) < 3 or self.baseline < self.minimum_baseline:
            self.reason = 'insufficient motion baseline; acoustic range unobservable'
            return False
        normals = np.array([[-o[1][1], o[1][0]] for o in self.observations])
        b = np.sum(normals * origins, axis=1)
        weights = np.ones(len(origins))
        x = None
        for _ in range(4):
            info = normals.T @ (weights[:, None] * normals)
            if np.linalg.cond(info) > 1500:
                self.reason = 'bearing rays have insufficient angular separation'
                return False
            x = np.linalg.solve(info, normals.T @ (weights * b))
            ranges = np.linalg.norm(x - origins, axis=1)
            angles = np.arcsin(np.clip((normals @ x - b) / np.maximum(ranges, .3), -1, 1))
            sigma = np.array([o[2] for o in self.observations])
            robust = np.minimum(1., 2.5 * sigma / np.maximum(np.abs(angles), 1e-6))
            weights = robust / (np.maximum(ranges, .5) * sigma) ** 2
        ranges = np.linalg.norm(x - origins, axis=1)
        forward = np.sum((x - origins) * np.array([o[1] for o in self.observations]), axis=1) > 0
        if forward.mean() < .8 or np.median(np.abs(angles)) > .25:
            self.reason = 'inconsistent bearing intersection'
            return False
        covariance = np.linalg.inv(normals.T @ (weights[:, None] * normals))
        covariance *= max(1., len(origins) / 6.)
        covariance += np.eye(2) * (.10 ** 2 + (.05 * float(ranges.min())) ** 2)
        self.position, self.covariance = x, covariance
        self.reason = 'triangulated from bearing and estimated robot motion'
        return True


class BearingAssociation:
    """Posterior over mapped RED drums plus an explicit 'pinger in an unmapped drum'
    hypothesis, from the horizontal bearing history.

    Likelihood of bearing i for a source at p: robust Student-t (nu = 4) in the angle
    between the measured horizontal bearing and the direction from the robot (at that
    ping) to p, with variance sigma_i^2 + (position_std / range)^2. Repeated pings share
    array/multipath errors, so log-likelihoods are tempered by an effective-correlation
    factor.

    'Unmapped' is NOT a uniform angle: it is the marginal likelihood of a source
    anywhere on the target-zone prior (the published mat area in the start frame plus
    a placement/odometry margin) away from the mapped drums. Bearings that point at a
    part of the zone where no drum is mapped therefore favour 'unmapped', and a lone
    mapped drum cannot win merely because nothing better has been seen. Priors: each
    red drum 1/3 (three red drums exist); the unmapped hypothesis carries the prior of
    the red drums not yet mapped (a small floor remains for wrong/duplicate tracks).
    Without a configured zone the model falls back to a uniform angle (documented
    weaker alternative).
    """

    def __init__(self, history=60, correlation=3., red_drums=3, zone=None, grid=.25, exclusion=.6,
                 unmapped_floor=.02):
        self.history, self.correlation, self.red_drums = history, correlation, red_drums
        self.zone, self.grid, self.exclusion, self.unmapped_floor = zone, grid, exclusion, unmapped_floor
        self.bearings = []
        self._zone_points = None if zone is None else self._make_zone_points(zone, grid)

    @staticmethod
    def _make_zone_points(zone, grid):
        cx, cy = zone['center']
        half_x = zone['width'] / 2 + zone.get('margin', 1.5)
        half_y = zone['length'] / 2 + zone.get('margin', 1.5)
        xs = np.arange(cx - half_x, cx + half_x + 1e-9, grid)
        ys = np.arange(cy - half_y, cy + half_y + 1e-9, grid)
        return np.array([[x, y] for x in xs for y in ys])

    def add(self, origin_xy, bearing_xy, sigma, stamp):
        b = np.asarray(bearing_xy, float)[:2]
        if np.linalg.norm(b) < .2:
            return
        self.bearings.append((np.asarray(origin_xy, float)[:2], b / np.linalg.norm(b), float(sigma), float(stamp)))
        self.bearings = self.bearings[-self.history:]

    def reset(self):
        self.bearings = []

    def _loglik(self, points, stds):
        """Tempered bearing log-likelihood of each candidate source point (vectorised)."""
        points = np.asarray(points, float).reshape(-1, 2)
        stds = np.broadcast_to(np.asarray(stds, float), (len(points),))
        total = np.zeros(len(points))
        for origin, bearing, sigma, _ in self.bearings:
            to = points - origin
            r = np.linalg.norm(to, axis=1)
            err = np.arctan2(bearing[0] * to[:, 1] - bearing[1] * to[:, 0], to @ bearing)
            var = sigma ** 2 + (stds / np.maximum(r, .3)) ** 2
            term = -2.5 * np.log1p(err * err / (4 * var)) - .5 * np.log(var)
            total += np.where(r < .3, 0., term)
        return total / self.correlation

    def posterior(self, drums):
        """drums: iterable of (track_id, xy, std). Returns dict with posterior and diagnostics."""
        drums = list(drums)
        if not self.bearings:
            return {'posterior': {}, 'unmapped': 1., 'ambiguous': True, 'bearings': 0, 'baseline_m': 0.,
                    'reason': 'no valid bearings'}
        origins = np.array([b[0] for b in self.bearings])
        baseline = float(np.max(np.linalg.norm(origins - origins.mean(axis=0), axis=1)) * 2)
        logs = {}
        if drums:
            values = self._loglik([d[1] for d in drums], [d[2] for d in drums])
            logs = {int(d[0]): float(v) for d, v in zip(drums, values)}
        n_mapped = len(logs)
        per_drum = 1. / max(self.red_drums, n_mapped)
        prior_unmapped = max(self.unmapped_floor, (self.red_drums - n_mapped) * per_drum)
        if self._zone_points is not None:
            points = self._zone_points
            if drums:
                mapped = np.array([d[1] for d in drums])
                far = np.min(np.linalg.norm(points[:, None, :] - mapped[None, :, :], axis=2), axis=1) > self.exclusion
                points = points[far]
            if len(points):
                values = self._loglik(points, .05)
                top = values.max()
                unmapped_log = float(top + math.log(np.mean(np.exp(values - top))))
            else:
                unmapped_log = -1e9
            model = 'target-zone prior'
        else:
            unmapped_log = len(self.bearings) * (-math.log(2 * math.pi)) / self.correlation
            model = 'uniform angle (no zone prior configured)'
        hypotheses = {k: v + math.log(per_drum) for k, v in logs.items()}
        hypotheses['unmapped'] = unmapped_log + math.log(prior_unmapped)
        top = max(hypotheses.values())
        weights = {k: math.exp(v - top) for k, v in hypotheses.items()}
        norm = sum(weights.values())
        probs = {k: w / norm for k, w in weights.items()}
        ranked = sorted(probs.items(), key=lambda kv: -kv[1])
        ambiguous = len(ranked) < 2 or ranked[0][0] == 'unmapped' or ranked[0][1] - ranked[1][1] < .35 or ranked[0][1] < .8
        return {'posterior': {str(k): v for k, v in probs.items() if k != 'unmapped'}, 'unmapped': probs['unmapped'],
                'ambiguous': bool(ambiguous), 'best': None if ranked[0][0] == 'unmapped' else int(ranked[0][0]),
                'bearings': len(self.bearings), 'baseline_m': baseline, 'unmapped_model': model,
                'reason': 'association from %d bearings over %.1f m baseline' % (len(self.bearings), baseline)}



# ── Two-hydrophone array (XYZ Octagon) ───────────────────────────────────────
@dataclass
class ConeMeasurement:
    """One ping on a two-element array: kappa = cos(angle(source direction, baseline))."""
    valid: bool = False
    frequency: float = 0.
    snr: float = 0.
    kappa: float = 0.
    sigma: float = .1            # std of kappa
    tdoa: float = 0.             # t_1 - t_0 [s]
    coarse_tdoa: float = 0.
    baseline: np.ndarray = field(default_factory=lambda: np.zeros(3))      # unit, base frame, 0 -> 1
    reason: str = ''

    def azimuths(self):
        """The two horizontal source azimuths (base frame, rad) of a level baseline, elevation ignored."""
        return cone_azimuths(self.kappa, self.baseline)


def cone_azimuths(kappa, baseline_unit):
    """Horizontal directions u (|u| = 1, u_z = 0) with u . b = kappa for a horizontal baseline b."""
    b = np.asarray(baseline_unit, float)[:2]
    b = b / max(np.linalg.norm(b), 1e-9)
    k = float(np.clip(kappa, -1., 1.))
    normal = np.array([-b[1], b[0]])
    along, across = k * b, math.sqrt(max(0., 1. - k * k))
    return [math.atan2(*(along + s * across * normal)[::-1]) for s in (1., -1.)]


def _crossing_time(envelope, start, stop, level, sample_rate):
    """First time (s) in [start, stop) where the envelope rises through `level` (linear interpolation)."""
    segment = envelope[start:stop]
    above = np.flatnonzero(segment >= level)
    if not len(above):
        return None
    i = int(above[0]) + start
    if i == 0:
        return 0.
    a, b = envelope[i - 1], envelope[i]
    f = 0. if b <= a else (level - a) / (b - a)
    return (i - 1 + float(np.clip(f, 0., 1.))) / sample_rate


def detect_tdoa(samples, sample_rate, microphones=None, target=45000., tolerance=1500., minimum_snr=8.,
                sound_speed=SOUND_SPEED, edge_sigmas=6., edge_fraction=.2, half_band=5000.):
    """Pinger detection and time difference of arrival on a TWO-hydrophone array.

    1. spectral peak in target +- tolerance, SNR (dB, in-band energy over the +-12 kHz
       noise density) and a burst >= 4 ms long;
    2. CAUSAL 4th-order Butterworth band-pass (peak +- half_band) on each channel - an FFT
       brick-wall filter rings BEFORE the edge and moved the threshold crossing by tens of
       microseconds in development tests - and the analytic envelope;
    3. per-channel leading edge: first crossing of max(edge_sigmas x the channel's noise
       envelope, edge_fraction x the envelope 0.15 ms after the edge). The crossing lies in
       the first tens of microseconds of the rise, before the surface image (>= 0.1 ms
       later in a 2 m pool) changes the envelope; the identical filter delay cancels;
    4. baselines shorter than half a wavelength: carrier phase after the later edge (v3,
       unambiguous). The Octagon's 0.42 m baseline spans ~13 wavelengths: edge delay;
    5. kappa = -c * tdoa / |b|; sigma from the in-band SNR (simulated pings: 4-6 us timing
       error at 30 dB, ~12 us at 20 dB; occasional multipath outliers are handled by the
       robust likelihoods and the homing filter)."""
    samples = np.asarray(samples, dtype=float)
    microphones = HYDROPHONES if microphones is None else np.asarray(microphones, float)
    if samples.ndim != 2 or samples.shape[0] != 2 or samples.shape[1] < 512 or not np.isfinite(samples).all():
        return ConeMeasurement(reason='invalid two-channel PCM')
    if sample_rate <= 2 * (target + tolerance + half_band):
        return ConeMeasurement(reason='sample rate violates Nyquist requirement')
    baseline = microphones[1] - microphones[0]
    length = float(np.linalg.norm(baseline))
    if length < 1e-3:
        return ConeMeasurement(reason='hydrophone baseline too short')
    unit = baseline / length
    spectrum = np.fft.rfft(samples, axis=1)
    frequencies = np.fft.rfftfreq(samples.shape[1], 1 / sample_rate)
    band = (frequencies >= target - tolerance) & (frequencies <= target + tolerance)
    power = np.abs(spectrum) ** 2
    total = power.mean(axis=0)
    if not band.any() or total[band].sum() < 1e-12:
        return ConeMeasurement(baseline=unit, reason='no pinger energy')
    index = np.flatnonzero(band)[np.argmax(total[band])]
    frequency = float(frequencies[index])
    noise_band = (frequencies > target - 12000) & (frequencies < target + 12000) & ~band
    noise_density = max(1e-18, float(np.median(total[noise_band])))
    snr = 10 * np.log10(max(1e-18, float(total[band].sum()) / (noise_density * band.sum())))
    if snr < minimum_snr:
        return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit, reason='pinger SNR below threshold')
    from scipy.signal import butter, sosfilt
    sos = butter(4, [frequency - half_band, frequency + half_band], btype='bandpass', fs=sample_rate, output='sos')
    filtered = sosfilt(sos, samples, axis=1)
    analytic = hilbert(filtered, axis=1)
    envelope = np.abs(analytic)
    level = envelope.mean(axis=0)
    low, high = np.percentile(level, [10, 99])
    if high < 2.0 * max(low, 1e-12):
        return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit,
                               reason='pulse envelope not observable (continuous tone or noise)')
    if (level > low + .5 * (high - low)).sum() / sample_rate < .004:
        return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit, reason='burst shorter than the pinger pulse')
    starts = np.flatnonzero(level > low + .2 * (high - low))
    onset = int(starts[0]) if len(starts) else 0
    max_lag = int(math.ceil((length / sound_speed + 3e-5) * sample_rate))
    quiet = onset - 2 * max_lag - int(.0001 * sample_rate)
    settle = int(.0002 * sample_rate)                  # filter start-up transient at the capture start
    if quiet < settle + int(.0002 * sample_rate):
        return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit,
                               reason='need a capture containing the pulse leading edge')
    stop = min(samples.shape[1], onset + max_lag + int(.0003 * sample_rate))
    edges = []
    for channel in range(2):
        noise = envelope[channel, settle:quiet]
        floor = float(np.median(noise))
        spread = 1.4826 * float(np.median(np.abs(noise - floor)))
        rising = np.flatnonzero(envelope[channel, quiet:stop] > floor + edge_sigmas * spread)
        if not len(rising):
            return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit, reason='leading edge not resolved on both channels')
        first = int(rising[0]) + quiet
        peak = float(envelope[channel, first:min(stop, first + int(.00015 * sample_rate))].max())
        threshold = max(floor + edge_sigmas * spread, floor + edge_fraction * (peak - floor))
        crossing = _crossing_time(envelope[channel], quiet, stop, threshold, sample_rate)
        if crossing is None:
            return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit, reason='leading edge not resolved on both channels')
        edges.append(crossing)
    coarse = edges[1] - edges[0]
    if abs(coarse) > length / sound_speed + 2.5e-5:
        return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit, coarse_tdoa=coarse,
                               reason='time difference exceeds the baseline (multipath/interference)')
    tdoa = coarse
    method = 'two-element TDOA (causal band-pass, noise-referenced leading edges)'
    sigma_t = max(5e-6, 8e-6 * 10 ** ((30. - snr) / 20.))
    if length < sound_speed / (2 * (target + tolerance)):
        # Short baseline: carrier phase after the LATER edge (both channels on the direct path).
        w0 = int(max(edges) * sample_rate) + int(.00002 * sample_rate)
        w1 = min(samples.shape[1], w0 + max(16, int(.00025 * sample_rate)))
        window = np.hanning(w1 - w0)
        cross = np.sum(analytic[1, w0:w1] * np.conj(analytic[0, w0:w1]) * window)
        tdoa = -float(np.angle(cross)) / (2 * math.pi * frequency)
        method = 'two-element TDOA (carrier phase, baseline < lambda/2)'
        sigma_t = max(4e-7, 1.5e-6 * 10 ** ((20. - snr) / 20.))
    kappa = -sound_speed * tdoa / length
    if abs(kappa) > 1.08:
        return ConeMeasurement(frequency=frequency, snr=snr, baseline=unit, tdoa=tdoa, coarse_tdoa=coarse,
                               reason='inconsistent time difference |kappa| > 1')
    sigma = float(min(.35, sound_speed * sigma_t / length + .005))
    return ConeMeasurement(True, frequency, float(snr), float(np.clip(kappa, -1., 1.)), sigma, float(tdoa), float(coarse),
                           unit, method + '; front/back ambiguous')


def predicted_kappa(points, origin, baseline_world):
    """kappa expected for sources at `points` (N, 3) seen from `origin` with a world baseline."""
    d = np.asarray(points, float) - np.asarray(origin, float)
    r = np.maximum(np.linalg.norm(d, axis=1), 1e-6)
    return (d @ np.asarray(baseline_world, float)) / r


class ConeAssociation:
    """Posterior over mapped RED drums plus an explicit 'pinger in an unmapped drum'
    hypothesis, from two-hydrophone cone measurements (kappa).

    Likelihood of one ping for a source at p (3-D: pinger depth from the surveyed floor):
    robust Student-t (nu = 4) on kappa_i - kappa(p). Both mirror solutions of a single ping
    are equally likely; the vehicle's motion and heading changes separate them. Repeated
    pings share array / multipath errors, so log-likelihoods are tempered (effective
    correlation). Every hypothesis is a MARGINAL likelihood over its position uncertainty:
    a drum track is integrated over a Gaussian disc of its own std (a track 0.2 m off must
    not lose against an exact grid point once hundreds of pings accumulate), 'unmapped'
    over the target-zone prior away from the mapped drums. A decision also needs >= 6
    pings and either >= 1 m of motion or >= 0.3 rad of heading change (both mirror cones)."""

    def __init__(self, history=80, correlation=3., red_drums=3, zone=None, grid=.25, exclusion=.6,
                 unmapped_floor=.02, source_z=None, min_pings=6):
        self.history, self.correlation, self.red_drums = history, correlation, red_drums
        self.zone, self.grid, self.exclusion, self.unmapped_floor = zone, grid, exclusion, unmapped_floor
        self.source_z = source_z            # pinger z in odom (from the surveyed floor), None = drum track z
        self.min_pings = min_pings
        self.measurements = []
        self._zone_points = None if zone is None else BearingAssociation._make_zone_points(zone, grid)
        offsets = np.linspace(-2.5, 2.5, 7)
        self._disc = np.array([[a, b] for a in offsets for b in offsets])
        self._disc_logw = -.5 * (self._disc ** 2).sum(axis=1)
        self._disc_logw -= math.log(np.exp(self._disc_logw).sum())

    def add(self, origin_xyz, baseline_world, kappa, sigma, stamp):
        b = np.asarray(baseline_world, float)
        if np.linalg.norm(b) < .5 or not np.isfinite(kappa):
            return
        self.measurements.append((np.asarray(origin_xyz, float), b / np.linalg.norm(b), float(kappa), float(sigma),
                                  float(stamp)))
        self.measurements = self.measurements[-self.history:]

    def reset(self):
        self.measurements = []

    def _points3(self, points_xy, z):
        points_xy = np.asarray(points_xy, float).reshape(-1, 2)
        zs = np.broadcast_to(np.asarray(z, float), (len(points_xy),))
        return np.column_stack([points_xy, zs])

    def loglik(self, points3, stds=0.):
        """Tempered log-likelihood of exact source positions (stds: extra position std, small)."""
        points3 = np.asarray(points3, float).reshape(-1, 3)
        stds = np.broadcast_to(np.asarray(stds, float), (len(points3),))
        total = np.zeros(len(points3))
        for origin, baseline, kappa, sigma, _ in self.measurements:
            d = points3 - origin
            r = np.maximum(np.linalg.norm(d, axis=1), .3)
            predicted = (d @ baseline) / r
            var = sigma ** 2 + (stds * np.sqrt(np.maximum(1e-4, 1. - predicted ** 2)) / r) ** 2
            err = kappa - predicted
            total += -2.5 * np.log1p(err * err / (4 * var)) - .5 * np.log(var)
        return total / self.correlation

    def drum_loglik(self, xy, z, std):
        """Marginal log-likelihood of a drum whose position is N(xy, std^2 I)."""
        std = max(float(std), .03)
        points = np.asarray(xy, float)[:2] + self._disc * std
        values = self.loglik(self._points3(points, z), 0.) + self._disc_logw
        top = values.max()
        return float(top + math.log(np.exp(values - top).sum()))

    def diversity(self):
        if not self.measurements:
            return 0., 0.
        origins = np.array([m[0][:2] for m in self.measurements])
        baseline = float(np.max(np.linalg.norm(origins - origins.mean(axis=0), axis=1)) * 2)
        headings = np.unwrap(np.array([math.atan2(m[1][1], m[1][0]) for m in self.measurements]))
        return baseline, float(np.ptp(headings)) if len(headings) > 1 else 0.

    def posterior(self, drums):
        """drums: iterable of (track_id, xyz or xy, std). Same output format as BearingAssociation."""
        drums = list(drums)
        if not self.measurements:
            return {'posterior': {}, 'unmapped': 1., 'ambiguous': True, 'bearings': 0, 'baseline_m': 0.,
                    'reason': 'no valid pings'}
        baseline, heading_spread = self.diversity()
        logs = {}
        for d in drums:
            xyz = np.asarray(d[1], float)
            z = self.source_z if self.source_z is not None else (xyz[2] - .09 if len(xyz) > 2 else -1.9)
            logs[int(d[0])] = self.drum_loglik(xyz[:2], z, d[2])
        n_mapped = len(logs)
        per_drum = 1. / max(self.red_drums, n_mapped)
        prior_unmapped = max(self.unmapped_floor, (self.red_drums - n_mapped) * per_drum)
        if self._zone_points is not None:
            points = self._zone_points
            if drums:
                mapped = np.array([np.asarray(d[1], float)[:2] for d in drums])
                radius = np.array([max(self.exclusion, 2.5 * float(d[2])) for d in drums])
                far = np.all(np.linalg.norm(points[:, None, :] - mapped[None, :, :], axis=2) > radius[None, :], axis=1)
                points = points[far]
            if len(points):
                z = self.source_z if self.source_z is not None else -1.9
                values = self.loglik(self._points3(points, z), 0.)
                top = values.max()
                unmapped_log = float(top + math.log(np.mean(np.exp(values - top))))
            else:
                unmapped_log = -1e9
            model = 'target-zone prior'
        else:
            unmapped_log = len(self.measurements) * (-math.log(2.)) / self.correlation
            model = 'uniform kappa (no zone prior configured)'
        hypotheses = {k: v + math.log(per_drum) for k, v in logs.items()}
        hypotheses['unmapped'] = unmapped_log + math.log(prior_unmapped)
        top = max(hypotheses.values())
        weights = {k: math.exp(v - top) for k, v in hypotheses.items()}
        norm = sum(weights.values())
        probs = {k: w / norm for k, w in weights.items()}
        ranked = sorted(probs.items(), key=lambda kv: -kv[1])
        enough = len(self.measurements) >= self.min_pings and (baseline >= 1.0 or heading_spread >= .3)
        ambiguous = not enough or len(ranked) < 2 or ranked[0][0] == 'unmapped' or \
            ranked[0][1] - ranked[1][1] < .35 or ranked[0][1] < .8
        return {'posterior': {str(k): v for k, v in probs.items() if k != 'unmapped'}, 'unmapped': probs['unmapped'],
                'ambiguous': bool(ambiguous), 'best': None if ranked[0][0] == 'unmapped' else int(ranked[0][0]),
                'bearings': len(self.measurements), 'baseline_m': baseline, 'heading_spread_rad': heading_spread,
                'unmapped_model': model, 'array': 'two-element cone (kappa)',
                'reason': 'association from %d pings over %.1f m and %.0f deg of heading%s' % (
                    len(self.measurements), baseline, math.degrees(heading_spread),
                    '' if enough else ' (not enough pings / diversity yet)')}


class ConeMap:
    """Pinger position from two-hydrophone cone measurements: posterior on a grid over the
    target-zone prior (plus margin) at the pinger depth. Output: the MAP cell, the covariance
    of the posterior mass around it, and whether a mirror solution keeps significant mass."""

    def __init__(self, zone, grid=.2, source_z=-1.9, margin=3.0):
        cx, cy = zone['center']
        half_x = zone['width'] / 2 + margin
        half_y = zone['length'] / 2 + margin
        xs = np.arange(cx - half_x, cx + half_x + 1e-9, grid)
        ys = np.arange(cy - half_y, cy + half_y + 1e-9, grid)
        self.points = np.array([[x, y] for x in xs for y in ys])
        self.source_z, self.grid = source_z, grid
        self.association = ConeAssociation(zone=None, source_z=source_z)
        self.position = self.covariance = None
        self.reason, self.mirror_mass = 'need pings', 1.

    @property
    def observations(self):
        return self.association.measurements

    @property
    def baseline(self):
        return self.association.diversity()[0]

    def add(self, origin_xyz, baseline_world, kappa, sigma, stamp):
        self.association.add(origin_xyz, baseline_world, kappa, sigma, stamp)
        if len(self.association.measurements) < 4:
            self.reason = 'need >= 4 pings'
            return False
        logs = self.association.loglik(np.column_stack([self.points, np.full(len(self.points), self.source_z)]), 0.)
        weights = np.exp(logs - logs.max())
        weights /= weights.sum()
        best = int(np.argmax(weights))
        centre = self.points[best]
        near = np.linalg.norm(self.points - centre, axis=1) < 1.5
        mass = weights[near]
        if mass.sum() < 1e-9:
            return False
        mean = (self.points[near] * mass[:, None]).sum(axis=0) / mass.sum()
        d = self.points[near] - mean
        covariance = (d * mass[:, None]).T @ d / mass.sum() + np.eye(2) * (self.grid / 2) ** 2
        self.mirror_mass = float(1. - mass.sum())
        self.position, self.covariance = mean, covariance
        self.reason = 'grid posterior from %d pings (%.0f %% of the mass elsewhere)' % (
            len(self.association.measurements), 100 * self.mirror_mass)
        return self.mirror_mass < .35
