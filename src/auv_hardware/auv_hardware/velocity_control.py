"""Body-velocity controller: /cmd_vel_ramped (surge, sway, heave rate, yaw rate) -> wrench.

The autonomy controller already closes the depth loop (it outputs a heave VELOCITY)
and ramps every command with the planner's acceleration limits; this layer turns
those velocities into forces for the thrusters:

    F = D_lin * v_cmd + D_quad * v_cmd |v_cmd|          (feed-forward: hydrodynamic drag)
      + K_p * (v_cmd - v_meas) + K_i * integral(...)    (feedback when a velocity is measured)

per axis (surge/sway/heave from the odometry twist, yaw rate from the IMU gyro). Pitch and
roll are held level with PDs on the IMU attitude (XYZ Octagon: four vertical thrusters at
the sides give roll and pitch authority; the battery tube on top and the winch / ball below
make the trim depend on the payload, so the attitude is actively held).
Integrators are clamped (anti-windup) and reset on disarm. Gains and drag
coefficients are per-vehicle: identify them in the pool (docs/THRUSTERS.md).
"""
from dataclasses import dataclass, field
import math

import numpy as np

AXES = ('surge', 'sway', 'heave', 'yaw')


@dataclass
class AxisGains:
    linear_drag: float          # N per m/s   (N m per rad/s for yaw)
    quadratic_drag: float       # N per (m/s)^2
    kp: float
    ki: float
    integral_limit: float       # N


DEFAULT_GAINS = {
    # XYZ Octagon ~12-13 kg, 0.585 x 0.461 x 0.412 m: rough starting values (identify in the pool).
    'surge': AxisGains(12., 45., 30., 6., 15.),
    'sway': AxisGains(18., 70., 35., 6., 15.),
    'heave': AxisGains(20., 80., 40., 8., 20.),
    'yaw': AxisGains(1.5, 2.0, 4., .8, 2.),
}


@dataclass
class VelocityController:
    gains: dict = field(default_factory=lambda: dict(DEFAULT_GAINS))
    pitch_kp: float = 12.               # N m per rad
    pitch_kd: float = 3.                # N m per rad/s
    roll_kp: float = 10.                # N m per rad
    roll_kd: float = 2.5                # N m per rad/s
    feedback: bool = True
    integral: dict = field(default_factory=lambda: {a: 0. for a in AXES})
    last_t: float = None

    def reset(self):
        self.integral = {a: 0. for a in AXES}
        self.last_t = None

    def wrench(self, t, command, measured=None, pitch=0., pitch_rate=0., roll=0., roll_rate=0.):
        """command / measured: dict axis -> velocity (m/s, rad/s); measured None or a
        missing axis = feed-forward only on that axis. Returns dict DOF -> force/moment."""
        dt = 0. if self.last_t is None else max(0., min(.2, t - self.last_t))
        self.last_t = t
        out = {}
        for axis in AXES:
            g = self.gains[axis]
            v = float(command.get(axis, 0.))
            force = g.linear_drag * v + g.quadratic_drag * v * abs(v)
            if self.feedback and measured is not None and measured.get(axis) is not None and \
                    math.isfinite(measured[axis]):
                error = v - float(measured[axis])
                self.integral[axis] = float(np.clip(self.integral[axis] + g.ki * error * dt,
                                                    -g.integral_limit, g.integral_limit))
                force += g.kp * error + self.integral[axis]
            out[axis] = force
        out['pitch'] = -self.pitch_kp * pitch - self.pitch_kd * pitch_rate
        out['roll'] = -self.roll_kp * roll - self.roll_kd * roll_rate
        return out
