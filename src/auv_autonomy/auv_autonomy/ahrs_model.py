"""SIMULATION ONLY: IMU / AHRS error model (pure functions; ROS node: imu_error_model).

Gazebo's IMU reports the exact world attitude; a real low-cost AHRS does not. This
node relays /imu/data_sim -> /imu/data and adds the errors of a consumer AHRS
(BNO085-class "game rotation vector", magnetometer unusable near the steel of a pool):

  roll / pitch   gravity-referenced: constant bias (per run) + white noise
  yaw            gyro-integrated: constant offset (irrelevant: the vehicle defines its
                 start heading) + drift = rate * t + random walk; this is the heading
                 error the vehicle's floor-line heading correction must remove
  angular rate   bias + white noise;  linear acceleration  bias + white noise

Parameters come from the run's `environment.imu` entry of the private scenario
(sample_imu); `None` = pass-through. Stamps and covariances are unchanged.
"""
import math

import numpy as np

from .geometry import yaw_matrix

IMU_PROFILES = {
    # Consumer AHRS (BNO085 game rotation vector class), calibrated at power-up.
    'ahrs': {'yaw_drift_deg_min': .35, 'yaw_random_walk_deg': .02, 'tilt_bias_deg': .4, 'tilt_noise_deg': .05,
             'yaw_noise_deg': .05, 'gyro_bias': .002, 'gyro_noise': .004, 'accel_bias': .05, 'accel_noise': .03},
    # Stress: poor heading (uncalibrated gyro, warm-up drift): 1.5 deg/min.
    'poor': {'yaw_drift_deg_min': 1.5, 'yaw_random_walk_deg': .05, 'tilt_bias_deg': .8, 'tilt_noise_deg': .1,
             'yaw_noise_deg': .1, 'gyro_bias': .005, 'gyro_noise': .008, 'accel_bias': .1, 'accel_noise': .05},
}


def sample_imu(seed, profile='ahrs'):
    """Per-run AHRS error parameters (JSON-serialisable) or None for a perfect IMU."""
    if profile in (None, '', 'perfect', 'none'):
        return None
    if profile not in IMU_PROFILES:
        raise ValueError('imu profile must be perfect, ' + ', '.join(IMU_PROFILES))
    spec = IMU_PROFILES[profile]
    rng = np.random.default_rng([int(seed) & 0xFFFFFFFF, 0x1A0])
    rad = math.radians
    return {'profile': profile,
            'yaw_offset': float(rng.uniform(-math.pi, math.pi)),
            'yaw_rate': rad(float(rng.uniform(-1., 1.)) * spec['yaw_drift_deg_min']) / 60.,
            'yaw_random_walk': rad(spec['yaw_random_walk_deg']),          # rad / sqrt(s)
            'roll_bias': rad(float(rng.normal(0., spec['tilt_bias_deg']))),
            'pitch_bias': rad(float(rng.normal(0., spec['tilt_bias_deg']))),
            'tilt_noise': rad(spec['tilt_noise_deg']), 'yaw_noise': rad(spec['yaw_noise_deg']),
            'gyro_bias': [float(v) for v in rng.normal(0., spec['gyro_bias'], 3)], 'gyro_noise': spec['gyro_noise'],
            'accel_bias': [float(v) for v in rng.normal(0., spec['accel_bias'], 3)], 'accel_noise': spec['accel_noise']}


def _rotation(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    if axis == 'x':
        return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


class AhrsErrors:
    """Stateful error generator (testable without ROS)."""
    def __init__(self, params, seed=0):
        self.p = params
        self.rng = np.random.default_rng([int(seed) & 0xFFFFFFFF, 0x1A1])
        self.walk, self.t0, self.last = 0., None, None

    def yaw_error(self, t):
        if self.t0 is None:
            self.t0 = self.last = t
        dt = max(0., t - self.last)
        self.last = max(self.last, t)
        self.walk += self.p['yaw_random_walk'] * math.sqrt(dt) * float(self.rng.standard_normal())
        return self.p['yaw_offset'] + self.p['yaw_rate'] * (t - self.t0) + self.walk

    def apply(self, t, rotation, omega, accel):
        """rotation: true world <- body; returns (rotation, omega, accel) as reported."""
        p, rng = self.p, self.rng
        yaw = self.yaw_error(t) + p['yaw_noise'] * float(rng.standard_normal())
        roll = p['roll_bias'] + p['tilt_noise'] * float(rng.standard_normal())
        pitch = p['pitch_bias'] + p['tilt_noise'] * float(rng.standard_normal())
        # Heading error about the world vertical, tilt error about the body axes.
        reported = yaw_matrix(yaw) @ rotation @ _rotation('x', roll) @ _rotation('y', pitch)
        omega = np.asarray(omega, float) + p['gyro_bias'] + p['gyro_noise'] * rng.standard_normal(3)
        accel = np.asarray(accel, float) + p['accel_bias'] + p['accel_noise'] * rng.standard_normal(3)
        return reported, omega, accel
