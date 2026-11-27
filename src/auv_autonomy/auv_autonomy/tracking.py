import copy
import numpy as np
from .models import Target
from .timing import is_fresh


class TargetTracker:
    """Static-landmark filter with one-to-one, class-aware association per image.

    Track management: a track is TENTATIVE until it has `confirm_hits`
    associated observations. A tentative track that is not re-observed within
    `tentative_age` seconds is deleted (a single mis-ranged or misclassified
    detection must not persist as a large, uncertain obstacle). Confirmed
    tracks are kept for `max_age` seconds after their last observation.

    Odometry drift: observations are made relative to the vehicle and mapped
    with its CURRENT pose estimate. If `vehicle_var` (absolute XY variance of
    the pose estimate) is given, the association gate adds the growth of that
    variance since the track was last updated, so a re-observation of the same
    object after drift is associated instead of spawning a duplicate track.

    Uninformative observations: an observation whose XY standard deviation exceeds
    `informative_sigma` (e.g. a range whose two cues disagree and whose covariance was
    inflated to cover the disagreement) neither starts a track nor counts as a hit
    towards confirmation; if it associates with a track it is consumed without
    changing that track. Fusion is covariance intersection with the trace-based
    weight w = tr(R) / (tr(P) + tr(R)) on the track (P track, R observation): a less
    precise observation moves the track only a little, instead of inflating the
    track covariance by 1/w as the previous fixed w = 0.55 did.
    """
    def __init__(self, max_age=30.0, gate=11.34, process_noise=0.005, confirm_hits=3, tentative_age=4.0,
                 informative_sigma=None):
        self.max_age, self.gate, self.process_noise = max_age, gate, process_noise
        self.confirm_hits, self.tentative_age = confirm_hits, tentative_age
        self.informative_sigma = informative_sigma
        self.tracks = {}
        self.vehicle_var = {}
        self.next_id = 1
        self.last_time = None

    def drift(self, track_id, vehicle_var):
        if vehicle_var is None:
            return np.zeros((3, 3))
        growth = max(0., float(vehicle_var) - self.vehicle_var.get(track_id, float(vehicle_var)))
        return np.diag([growth, growth, 0.])

    def informative(self, obs):
        if self.informative_sigma is None:
            return True
        sigma = float(np.sqrt(max(0., np.linalg.eigvalsh(np.asarray(obs.covariance)[:2, :2]).max())))
        return sigma <= self.informative_sigma

    def alive(self, track, now):
        limit = self.max_age if track.hits >= self.confirm_hits else min(self.max_age, self.tentative_age)
        return is_fresh(now, track.stamp, limit)

    def update(self, observations, now, vehicle_var=None):
        if self.last_time is not None and now < self.last_time-0.05:
            self.tracks.clear()
            self.vehicle_var.clear()
        self.last_time = now
        self.tracks = {i:t for i,t in self.tracks.items() if self.alive(t, now)}
        self.vehicle_var = {i:v for i,v in self.vehicle_var.items() if i in self.tracks}
        pairs = []
        for oi, obs in enumerate(observations):
            for ti, track in self.tracks.items():
                if obs.label != track.label:
                    continue
                age = max(0, obs.stamp-track.stamp)
                p = track.covariance + np.eye(3)*self.process_noise*age + self.drift(ti, vehicle_var)
                residual = obs.position-track.position
                distance = float(residual @ np.linalg.solve(p+obs.covariance+np.eye(3)*1e-8,residual))
                if distance < self.gate and np.linalg.norm(residual) < 2.0:
                    pairs.append((distance, oi, ti))
        used_obs, used_tracks = set(), set()
        for _, oi, ti in sorted(pairs):
            if oi in used_obs or ti in used_tracks:
                continue
            obs, track = observations[oi], self.tracks[ti]
            if obs.stamp<=track.stamp or not self.informative(obs):
                # Late, or too uncertain to add information: consumed by its track (so it
                # cannot spawn a duplicate) but the track is left unchanged.
                used_obs.add(oi);used_tracks.add(ti);continue
            if obs.label=='gate' and track.normal is not None and obs.normal is None:
                # An approximate box cannot replace previously measured post
                # geometry or refresh its timestamp. Keep association so it
                # also cannot create a second solid obstacle in the opening.
                # It does confirm the fitted gate is there (v4.0.5): count it as a
                # sighting, so one or two fits plus the boxes around them confirm the
                # gate instead of the track expiring as tentative while the vehicle
                # looks straight at it.
                track.hits += 1
                used_obs.add(oi);used_tracks.add(ti);continue
            p = track.covariance + np.eye(3)*self.process_noise*max(0,obs.stamp-track.stamp) + self.drift(ti, vehicle_var)
            # Conservative covariance intersection avoids fictitious certainty from
            # correlated repeated image measurements and shared odometry errors. The
            # trace-based weight keeps an uninformative observation from inflating the track.
            weight = float(np.trace(obs.covariance)) / max(float(np.trace(p) + np.trace(obs.covariance)), 1e-12)
            weight = min(max(weight, .02), .98)
            inv = weight*np.linalg.inv(p+np.eye(3)*1e-8)+(1-weight)*np.linalg.inv(obs.covariance+np.eye(3)*1e-8)
            covariance = np.linalg.inv(inv)
            position = covariance @ (weight*np.linalg.solve(p+np.eye(3)*1e-8,track.position)
                                     +(1-weight)*np.linalg.solve(obs.covariance+np.eye(3)*1e-8,obs.position))
            normal = track.normal
            if obs.normal is not None:
                n = obs.normal.copy()
                if normal is not None:
                    if np.dot(n,normal) < 0:
                        n = -n
                    n = 0.6*normal+0.4*n
                normal = n/np.linalg.norm(n)
            updated = copy.deepcopy(obs)
            updated.position, updated.covariance = position, covariance
            updated.normal, updated.track_id = normal, ti
            updated.hits = track.hits + 1
            self.tracks[ti] = updated
            if vehicle_var is not None:
                self.vehicle_var[ti] = float(vehicle_var)
            used_obs.add(oi)
            used_tracks.add(ti)
        for oi, obs in enumerate(observations):
            if oi not in used_obs and self.informative(obs):
                obj = copy.deepcopy(obs)
                obj.track_id = self.next_id
                self.tracks[self.next_id] = obj
                if vehicle_var is not None:
                    self.vehicle_var[self.next_id] = float(vehicle_var)
                self.next_id += 1
        return self.snapshot(now)

    def snapshot(self, now):
        return [copy.deepcopy(t) for t in self.tracks.values() if self.alive(t, now)]
