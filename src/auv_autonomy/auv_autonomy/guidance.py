"""Progress-aware path following and the shared vector acceleration bound.

Only measured pose/velocity and a collision-checked route enter this module. The
vehicle is omnidirectional: the planner commands surge and sway together (no
stop-to-turn heading guidance).
"""
import numpy as np


class RouteFollower:
    def __init__(self):
        self.reset([])

    def reset(self, path):
        self.points = np.asarray(path, dtype=float).reshape(-1, 2)
        lengths = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        self.arcs = np.r_[0., np.cumsum(lengths)]
        self.progress = 0.

    def point_at(self, arc):
        if len(self.points) == 1:
            return self.points[0].copy()
        i = min(len(self.points)-2, max(0, int(np.searchsorted(self.arcs, arc, side='right')-1)))
        fraction = np.clip((arc-self.arcs[i])/max(1e-9, self.arcs[i+1]-self.arcs[i]), 0., 1.)
        return self.points[i]+fraction*(self.points[i+1]-self.points[i])

    def waypoint(self, position, lookahead=.65, grid=None, blocked=None):
        if not len(self.points):
            return None
        position = np.asarray(position)[:2]
        if len(self.points) == 1:
            return self.points[0].copy()
        best = None
        for i, (a, b) in enumerate(zip(self.points[:-1], self.points[1:])):
            span = b-a
            fraction = float(np.clip((position-a)@span/max(1e-9, span@span), 0., 1.))
            arc = self.arcs[i]+fraction*np.linalg.norm(span)
            if arc < self.progress-.05:
                continue
            distance = np.linalg.norm(position-(a+fraction*span))
            if best is None or distance < best[0]:
                best = distance, arc
        if best is not None:
            self.progress = max(self.progress, best[1])
        arc = min(self.arcs[-1], self.progress+lookahead)
        # A lookahead chord must not cut an inflated grid corner.
        while True:
            point = self.point_at(arc)
            if grid is None or blocked is None:
                return point
            count = max(2, int(np.linalg.norm(point-position)/(grid.resolution*.4))+1)
            cells = [grid.cell(p) for p in np.linspace(position, point, count)]
            if all(grid.inside(c) and (c == cells[0] or not blocked[c]) for c in cells):
                return point
            if arc-self.progress <= .08:
                return None
            arc = self.progress+.5*(arc-self.progress)


def ramp_vector(current, desired, acceleration, dt):
    """A vector acceleration bound, matching the braking-distance model."""
    current, desired = np.asarray(current), np.asarray(desired)
    delta = desired-current
    norm = np.linalg.norm(delta)
    return current+delta*min(1., acceleration*dt/max(norm, 1e-12))
