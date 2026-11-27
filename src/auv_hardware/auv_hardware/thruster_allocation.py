"""Thruster allocation (XYZ Octagon: eight thrusters): body wrench -> per-thruster thrust -> ESC pulse.

Pure Python (numpy), no ROS: used by thruster_manager_node and the unit tests.

Geometry (config/thrusters.yaml): every thruster has a position r_i [m] in base_link
(X forward, Y left, Z up) and a unit direction d_i of POSITIVE thrust. Its unit
wrench is [d_i, r_i x d_i] (force, moment). The allocation matrix B (6 x n) maps
thrusts to the body wrench [Fx, Fy, Fz, Mx, My, Mz].

Only the degrees of freedom the layout can actually produce are controlled
(`controlled`, e.g. surge, sway, heave, pitch, yaw for 4 vectored horizontal + 2
vertical thrusters on the centre line; roll is then passive, from the vehicle's
buoyancy/weight separation). The thrust vector is the minimum-norm solution
t = B_c^+ w_c. Saturation keeps the commanded wrench DIRECTION inside each group of
thrusters that act on disjoint degrees of freedom (horizontal / vertical): the group
is scaled down uniformly, so a large surge request cannot steal heave authority.

Thrust -> pulse width uses a measured thrust curve (default: Blue Robotics T200 at
16 V, approximate) with the ESC dead band; `reversed` flips a thruster whose
propeller or wiring is reversed.
"""
from dataclasses import dataclass, field
import math

import numpy as np

DOF = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')
NEUTRAL_US = 1500

# Approximate T200 @ 16 V curve (manufacturer data, rounded): pulse width [us] -> thrust [N].
# The ESC dead band is 1475-1525 us. Replace with your own bench measurement
# (docs/THRUSTERS.md, "thrust stand").
T200_16V = [(1100, -40.0), (1200, -28.0), (1300, -15.5), (1400, -5.0), (1475, 0.0), (1525, 0.0),
            (1600, 6.5), (1700, 19.0), (1800, 35.0), (1900, 51.5)]


@dataclass
class Thruster:
    name: str
    position: np.ndarray
    direction: np.ndarray
    reversed: bool = False
    max_forward: float = 40.0        # N, limited below the curve maximum (battery sag, margin)
    max_reverse: float = 32.0        # N (magnitude)

    def __post_init__(self):
        self.position = np.asarray(self.position, float)
        d = np.asarray(self.direction, float)
        norm = np.linalg.norm(d)
        if norm < 1e-9:
            raise ValueError('thruster %s: zero direction' % self.name)
        self.direction = d / norm


def default_layout():
    """XYZ Octagon (CAD): 4 vectored horizontal thrusters at the corners (45 deg) -> surge, sway,
    yaw; 4 vertical thrusters at the sides -> heave, roll, pitch. Directions are the CAD shroud
    axes (sign checked on the bench, docs/THRUSTERS.md)."""
    c = math.sqrt(.5)
    return [
        Thruster('h_front_left', [.2419, .1821, 0.], [c, -c, 0.]),
        Thruster('h_front_right', [.2419, -.1821, 0.], [c, c, 0.]),
        Thruster('h_rear_left', [-.2419, .1821, 0.], [-c, -c, 0.]),
        Thruster('h_rear_right', [-.2419, -.1821, 0.], [-c, c, 0.]),
        Thruster('v_front_left', [.113, .1867, 0.], [0., 0., 1.]),
        Thruster('v_front_right', [.113, -.1867, 0.], [0., 0., 1.]),
        Thruster('v_rear_left', [-.113, .1867, 0.], [0., 0., 1.]),
        Thruster('v_rear_right', [-.113, -.1867, 0.], [0., 0., 1.]),
    ]


def default_layout_v3():
    """v3 six-thruster layout (4 vectored horizontal + 2 vertical on the centre line)."""
    c = math.sqrt(.5)
    return [
        Thruster('h_front_left', [.20, .14, 0.], [c, -c, 0.]),
        Thruster('h_front_right', [.20, -.14, 0.], [c, c, 0.]),
        Thruster('h_rear_left', [-.20, .14, 0.], [c, c, 0.]),
        Thruster('h_rear_right', [-.20, -.14, 0.], [c, -c, 0.]),
        Thruster('v_front', [.18, 0., .02], [0., 0., 1.]),
        Thruster('v_rear', [-.18, 0., .02], [0., 0., 1.]),
    ]


def layout_from_config(entries):
    return [Thruster(e['name'], e['position'], e['direction'], bool(e.get('reversed', False)),
                     float(e.get('max_forward', 40.)), float(e.get('max_reverse', 32.))) for e in entries]


@dataclass
class Allocator:
    thrusters: list
    controlled: tuple = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')
    matrix: np.ndarray = field(init=False)

    def __post_init__(self):
        if len(self.thrusters) < 1:
            raise ValueError('no thrusters')
        self.matrix = np.array([np.r_[t.direction, np.cross(t.position, t.direction)] for t in self.thrusters]).T
        rows = [DOF.index(d) for d in self.controlled]
        self.rows = rows
        controlled = self.matrix[rows]
        if np.linalg.matrix_rank(controlled, tol=1e-6) < len(rows):
            raise ValueError('thruster layout cannot produce all of %s (rank %d)' % (
                self.controlled, np.linalg.matrix_rank(controlled, tol=1e-6)))
        self.pinv = np.linalg.pinv(controlled)
        # Thruster groups acting on disjoint DOF sets (saturation is handled per group).
        used = np.abs(controlled) > 1e-9
        groups, assigned = [], set()
        for i in range(len(self.thrusters)):
            if i in assigned:
                continue
            group, dofs, changed = {i}, set(np.flatnonzero(used[:, i])), True
            while changed:
                changed = False
                for j in range(len(self.thrusters)):
                    if j not in group and dofs & set(np.flatnonzero(used[:, j])):
                        group.add(j)
                        dofs |= set(np.flatnonzero(used[:, j]))
                        changed = True
            groups.append(sorted(group))
            assigned |= group
        self.groups = groups

    def thrusts(self, wrench):
        """wrench: dict (DOF name -> N or N m) or a 6-vector [Fx Fy Fz Mx My Mz]. Returns
        (thrusts [N], saturation scale per thruster in (0, 1])."""
        if isinstance(wrench, dict):
            w = np.array([float(wrench.get(d, 0.)) for d in DOF])
        else:
            w = np.asarray(wrench, float)
        t = self.pinv @ w[self.rows]
        scale = np.ones(len(t))
        for group in self.groups:
            limits = np.array([self.thrusters[i].max_forward if t[i] >= 0 else self.thrusters[i].max_reverse
                               for i in group])
            ratio = np.abs(t[group]) / limits
            worst = float(ratio.max()) if len(ratio) else 0.
            if worst > 1.:
                t[group] /= worst
                scale[group] = 1. / worst
        return t, scale

    def wrench(self, thrusts):
        """Body wrench produced by the given thrusts (6-vector)."""
        return self.matrix @ np.asarray(thrusts, float)


class ThrustCurve:
    """Thrust [N] <-> pulse width [us] through a monotonic table with a dead band."""
    def __init__(self, table=T200_16V, min_us=1100, max_us=1900):
        table = sorted(table)
        self.us = np.array([p for p, _ in table], float)
        self.newton = np.array([f for _, f in table], float)
        if np.any(np.diff(self.newton) < 0):
            raise ValueError('thrust table must be monotonic in pulse width')
        self.min_us, self.max_us = int(min_us), int(max_us)
        zero = np.flatnonzero(self.newton == 0.)
        self.dead_low, self.dead_high = (self.us[zero[0]], self.us[zero[-1]]) if len(zero) else (NEUTRAL_US, NEUTRAL_US)

    def pulse(self, thrust):
        """Pulse width for a thrust; exactly NEUTRAL for |thrust| < 0.05 N."""
        if abs(thrust) < .05:
            return NEUTRAL_US
        if thrust > 0:
            mask = self.us >= self.dead_high
        else:
            mask = self.us <= self.dead_low
        us = float(np.interp(thrust, self.newton[mask], self.us[mask]))
        return int(round(min(self.max_us, max(self.min_us, us))))

    def thrust(self, pulse):
        if self.dead_low <= pulse <= self.dead_high:
            return 0.
        return float(np.interp(pulse, self.us, self.newton))


def pulses(thrusters, thrusts, curve):
    """Per-thruster pulse widths (applies the `reversed` flag)."""
    return [curve.pulse(-t if th.reversed else t) for th, t in zip(thrusters, thrusts)]


class SlewLimiter:
    """Limits the change of each thrust [N/s] (smooth acceleration, protects the ESCs and
    the battery from current spikes). Reset to zero on disarm / e-stop."""
    def __init__(self, n, rate=80.):
        self.rate, self.value, self.time = float(rate), np.zeros(n), None

    def reset(self):
        self.value[:] = 0.
        self.time = None

    def __call__(self, target, t):
        target = np.asarray(target, float)
        if self.time is None:
            dt = 0.
        else:
            dt = max(0., min(.2, t - self.time))
        self.time = t
        step = self.rate * dt
        self.value = self.value + np.clip(target - self.value, -step, step)
        return self.value.copy()
