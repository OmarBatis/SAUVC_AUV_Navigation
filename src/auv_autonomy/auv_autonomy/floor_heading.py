"""Heading correction from straight floor lines (lane stripes, tile joints).

A low-cost AHRS without a usable magnetometer drifts in yaw (tenths of a degree per
minute), and a hand-placed vehicle starts a few degrees off the pool axis. Pool floors
are covered with straight lines that are parallel or perpendicular to the pool axes
(lane stripes, tile joints), so the down camera measures heading modulo 90 deg: a
floor line projected onto the floor with the current heading estimate should point
along 0 or 90 deg; the folded residual is the heading error.

`floor_line_angles` extracts the residuals of one down-camera frame;
`FloorHeading` is a 1-D Kalman filter on the heading correction (added to the IMU
heading by the VO node). Measurements are gated (|residual| < gate) and need several
agreeing lines, so drums, the claw, the mat edges (laid only approximately along the
pool) and blur do not pull the estimate. The assumption that floor lines are aligned
with the pool axes is configurable (`floor_heading_enabled`) because a competition
pool is not guaranteed to have them (docs/LOCALIZATION.md).
"""
import math

import cv2
import numpy as np


def fold(angle, period=math.pi / 2):
    """Angle folded to [-period/2, period/2)."""
    return (angle + period / 2) % period - period / 2


def floor_line_angles(gray, camera, rotation_world_camera, mask=None, min_length_fraction=.3, max_lines=40):
    """Folded world-frame directions (rad) and lengths (px) of long straight lines.

    gray: uint8 down-camera frame; camera: geometry.Camera; rotation_world_camera:
    odom <- optical rotation with the CURRENT heading estimate; mask: uint8 (255 =
    usable). Lines are projected onto a horizontal plane below the camera (the
    direction of a floor line does not depend on the altitude)."""
    h, w = gray.shape[:2]
    blurred = cv2.GaussianBlur(gray, (5, 5), 1.2)
    edges = cv2.Canny(blurred, 25, 70)
    if mask is not None:
        edges[mask == 0] = 0
    segments = cv2.HoughLinesP(edges, 1, math.pi / 360, threshold=int(.18 * min(h, w)),
                               minLineLength=int(min_length_fraction * min(h, w)), maxLineGap=5)
    if segments is None:
        return np.zeros(0), np.zeros(0)
    segments = segments.reshape(-1, 4)[:max_lines].astype(float)
    ends = camera.rays(segments.reshape(-1, 2)) @ np.asarray(rotation_world_camera).T
    down = ends[:, 2] < -.2                      # both ends must look down at the floor
    ok = down[0::2] & down[1::2]
    if not ok.any():
        return np.zeros(0), np.zeros(0)
    ends = ends / -ends[:, 2:3]                  # intersection with the plane 1 m below
    a, b = ends[0::2][ok], ends[1::2][ok]
    angles = fold(np.arctan2(b[:, 1] - a[:, 1], b[:, 0] - a[:, 0]))
    lengths = np.hypot(segments[ok, 2] - segments[ok, 0], segments[ok, 3] - segments[ok, 1])
    return angles, lengths


class FloorHeading:
    """1-D Kalman filter on the heading correction delta (rad, added to the IMU heading)."""
    def __init__(self, initial_std=math.radians(4.), drift_std=math.radians(.05), measurement_std=math.radians(1.5),
                 gate=math.radians(6.), min_lines=3, agreement=math.radians(1.5)):
        self.delta, self.variance = 0., initial_std ** 2
        self.drift_var, self.measurement_var = drift_std ** 2, measurement_std ** 2
        self.gate, self.min_lines, self.agreement = gate, int(min_lines), agreement
        self.last_t, self.accepted, self.rejected, self.last_residual = None, 0, 0, None

    def predict(self, t):
        if self.last_t is not None and t > self.last_t:
            self.variance += self.drift_var * (t - self.last_t)      # random walk per second
        self.last_t = t if self.last_t is None else max(self.last_t, t)

    def update(self, t, angles, lengths):
        """angles: folded residuals measured WITH the current correction applied."""
        self.predict(t)
        if len(angles) < self.min_lines:
            return False
        order = np.argsort(angles)
        cumulative = np.cumsum(np.asarray(lengths, float)[order])
        median = float(np.asarray(angles)[order][np.searchsorted(cumulative, cumulative[-1] / 2)])
        support = np.abs(np.asarray(angles) - median) <= self.agreement
        if support.sum() < self.min_lines or abs(median) > self.gate:
            self.rejected += 1
            return False
        residual = float(np.average(np.asarray(angles)[support], weights=np.asarray(lengths, float)[support]))
        gain = self.variance / (self.variance + self.measurement_var)
        self.delta -= gain * residual
        self.variance *= 1. - gain
        self.accepted += 1
        self.last_residual = residual
        return True
