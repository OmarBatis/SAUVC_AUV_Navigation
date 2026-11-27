"""Acoustic pinger processing: detection -> direction -> localization -> drum association.

Two-hydrophone array (XYZ Octagon, 2-channel captures): time difference of arrival ->
cone measurement kappa (front/back ambiguous) -> ConeAssociation over the mapped red
drums + ConeMap grid posterior over the target zone. Four-channel captures (v3 array)
keep the phase-bearing path.

  sub /acoustics/pcm (auv_nav_msgs/HydrophoneFrame), /localization/odom,
      /localization/revision, /perception/tracked_targets (red drum tracks only)
  pub /acoustics/bearing      PingerBearing (base frame direction; range unobserved)
  pub /acoustics/estimate     PingerEstimate (triangulated XY in odom, Z unobserved)
  pub /acoustics/association  String JSON: posterior over mapped RED drum track ids,
                              'unmapped' probability and an explicit ambiguity flag
No randomized layout, pinger identity or drum truth is received.
"""
import json

import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, UInt32
from scipy.signal import hilbert

from auv_nav_msgs.msg import HydrophoneFrame, PingerBearing, PingerEstimate, TargetArray
from .acoustics import (detect_bearing, BearingMap, BearingAssociation, HYDROPHONES, detect_tdoa, ConeAssociation,
                        ConeMap, cone_azimuths)
from .ros_utils import PoseHistory, seconds, from_target_message
from .runtime import run


class AcousticEstimator(Node):
    def __init__(self):
        super().__init__('acoustic_estimator')
        self.declare_parameter('hydrophone_positions', HYDROPHONES.ravel().tolist())
        self.declare_parameter('channel_phase_offsets_rad', [0., 0., 0., 0.])
        self.declare_parameter('sound_speed_m_s', 1480.)
        self.declare_parameter('target_frequency_hz', 45000.)
        self.declare_parameter('frequency_tolerance_hz', 1500.)
        # Published arena layout in the START frame (not the randomized placement): the
        # mat on which the drums stand, for the 'pinger in an unmapped drum' hypothesis.
        self.declare_parameter('arena_target_zone_xy', [21.3, 5.5])
        self.declare_parameter('arena_target_zone_length', 8.)
        self.declare_parameter('arena_target_zone_width', 2.)
        self.declare_parameter('association_zone_margin', 1.5)
        # Pinger depth below the surface (drum floor + 6 cm) from the surveyed main-arena depth.
        self.declare_parameter('pinger_depth', 1.94)
        self.declare_parameter('channel_delays_s', [0., 0.])      # measured channel timing offsets (bench)
        self.array = np.array(self.get_parameter('hydrophone_positions').value, float).reshape(-1, 3)
        self.channels = len(self.array)
        offsets = list(self.get_parameter('channel_phase_offsets_rad').value) + [0.] * 4
        self.phase = np.array(offsets[:self.channels])
        self.delays = (list(self.get_parameter('channel_delays_s').value) + [0., 0.])[:2]
        self.poses = PoseHistory()
        self.zone = {'center': list(self.get_parameter('arena_target_zone_xy').value),
                     'length': float(self.get_parameter('arena_target_zone_length').value),
                     'width': float(self.get_parameter('arena_target_zone_width').value),
                     'margin': float(self.get_parameter('association_zone_margin').value)}
        self.source_z = -float(self.get_parameter('pinger_depth').value)
        if self.channels == 2:
            self.mapper = ConeMap(self.zone, source_z=self.source_z)
            self.association = ConeAssociation(zone=self.zone, source_z=self.source_z)
        else:
            self.mapper, self.association = BearingMap(), BearingAssociation(zone=self.zone)
        self.last_valid, self.revision, self.minimum_stamp = -1., 0, -1.
        self.drums = []
        self.stats = {'frames': 0, 'valid': 0, 'reasons': {}}
        self.bearing_pub = self.create_publisher(PingerBearing, '/acoustics/bearing', 10)
        self.estimate_pub = self.create_publisher(PingerEstimate, '/acoustics/estimate', 10)
        self.association_pub = self.create_publisher(String, '/acoustics/association', 10)
        self.create_subscription(Odometry, '/localization/odom', self.poses.add, 30)
        self.create_subscription(HydrophoneFrame, '/acoustics/pcm', self.frame, 5)
        self.create_subscription(UInt32, '/localization/revision', self.on_revision, 10)
        self.create_subscription(TargetArray, '/perception/tracked_targets', self.on_targets, 10)
        self.create_timer(.5, self.publish_estimate)

    def on_targets(self, msg):
        if msg.header.frame_id != 'odom':
            return
        drums = []
        for t in msg.targets:
            target = from_target_message(t)
            if target.label == 'red_drum' and target.hits >= 3:
                std = float(np.sqrt(max(1e-6, np.linalg.eigvalsh(target.covariance[:2, :2]).max())))
                drums.append((target.track_id, target.position[:2].copy(), std))
        self.drums = drums

    def on_revision(self, msg):
        if msg.data == self.revision:
            return
        self.revision = msg.data
        if self.poses.samples:
            self.minimum_stamp = self.poses.samples[-1][0]
        self.poses.samples.clear()
        self.mapper, self.last_valid = self.new_mapper(), -1.
        self.association.reset()

    def new_mapper(self):
        return ConeMap(self.zone, source_z=self.source_z) if self.channels == 2 else BearingMap()

    def frame(self, msg):
        t = seconds(msg.header.stamp)
        if t <= self.minimum_stamp:
            return
        self.stats['frames'] += 1
        out = PingerBearing()
        out.header = msg.header
        if t < self.last_valid - .1:
            self.mapper, self.last_valid = self.new_mapper(), -1.
            self.association.reset()
        if self.channels == 2:
            self.frame_pair(msg, t, out)
            return
        try:
            if msg.channels != 4 or len(msg.samples) != 4 * msg.samples_per_channel:
                raise ValueError('PCM shape mismatch')
            samples = np.array(msg.samples).reshape(4, -1)
            if np.any(self.phase):
                samples = np.real(hilbert(samples, axis=1) * np.exp(-1j * self.phase[:, None]))
            bearing = detect_bearing(samples, msg.sample_rate, microphones=self.array,
                                     target=self.get_parameter('target_frequency_hz').value,
                                     tolerance=self.get_parameter('frequency_tolerance_hz').value,
                                     sound_speed=self.get_parameter('sound_speed_m_s').value)
            out.valid, out.frequency_hz, out.snr_db = bearing.valid, float(bearing.frequency), float(bearing.snr)
            out.angular_std_rad, out.reason = float(bearing.sigma), bearing.reason
            if bearing.valid:
                out.direction.x, out.direction.y, out.direction.z = map(float, bearing.direction)
                position, rotation, _ = self.poses.at(t, .2)
                world = rotation @ bearing.direction
                origin = position + rotation @ self.array[0]
                self.mapper.add(origin, world, bearing.sigma + .02, t)
                self.association.add(origin[:2], world[:2], bearing.sigma + .02, t)
                self.last_valid = t
                self.stats['valid'] += 1
            else:
                self.stats['reasons'][bearing.reason] = self.stats['reasons'].get(bearing.reason, 0) + 1
        except Exception as error:
            out.valid, out.reason = False, str(error)
        self.bearing_pub.publish(out)

    def frame_pair(self, msg, t, out):
        """Two-element array: kappa measurement, association and grid map."""
        try:
            if msg.channels != 2 or len(msg.samples) != 2 * msg.samples_per_channel:
                raise ValueError('PCM shape mismatch: the two-hydrophone array expects 2 channels, got %d' % msg.channels)
            samples = np.array(msg.samples, float).reshape(2, -1)
            if any(self.delays):
                # Channel timing calibration: shift each channel back by its measured delay (FFT shift).
                n = samples.shape[1]
                f = np.fft.rfftfreq(n, 1. / msg.sample_rate)
                samples = np.fft.irfft(np.fft.rfft(samples, axis=1) * np.exp(2j * np.pi * f[None, :] *
                                                                                np.array(self.delays)[:, None]), n=n, axis=1)
            m = detect_tdoa(samples, msg.sample_rate, microphones=self.array,
                            target=self.get_parameter('target_frequency_hz').value,
                            tolerance=self.get_parameter('frequency_tolerance_hz').value,
                            sound_speed=self.get_parameter('sound_speed_m_s').value)
            out.valid, out.frequency_hz, out.snr_db = m.valid, float(m.frequency), float(m.snr)
            out.angular_std_rad, out.reason = float(m.sigma), m.reason
            if m.valid:
                position, rotation, _ = self.poses.at(t, .2)
                centre = position + rotation @ self.array.mean(axis=0)
                baseline_world = rotation @ m.baseline
                self.mapper.add(centre, baseline_world, m.kappa, m.sigma + .01, t)
                self.association.add(centre, baseline_world, m.kappa, m.sigma + .01, t)
                # Published direction: the mirror candidate that points at the current pinger
                # estimate (or the target-zone prior); the reason carries kappa and both azimuths.
                azimuths = cone_azimuths(m.kappa, m.baseline)
                goal = self.mapper.position if self.mapper.position is not None else np.asarray(self.zone['center'], float)
                to_goal = goal - position[:2]
                heading = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
                def score(a):
                    world = heading + a
                    return float(np.cos(world) * to_goal[0] + np.sin(world) * to_goal[1])
                best = max(azimuths, key=score)
                out.direction.x, out.direction.y, out.direction.z = float(np.cos(best)), float(np.sin(best)), 0.
                out.reason = 'kappa %.3f azimuths %.1f / %.1f deg (chosen %.1f toward the estimate); %s' % (
                    m.kappa, np.degrees(azimuths[0]), np.degrees(azimuths[1]), np.degrees(best), m.reason)
                self.last_valid = t
                self.stats['valid'] += 1
            else:
                self.stats['reasons'][m.reason] = self.stats['reasons'].get(m.reason, 0) + 1
        except Exception as error:
            out.valid, out.reason = False, str(error)
        self.bearing_pub.publish(out)

    def publish_estimate(self):
        now = self.get_clock().now().to_msg()
        out = PingerEstimate()
        out.header.stamp, out.header.frame_id = now, 'odom'
        out.valid = self.mapper.position is not None and 0 <= seconds(now) - self.last_valid < 3.
        out.reason, out.observations, out.baseline_m = self.mapper.reason, len(self.mapper.observations), self.mapper.baseline
        if self.mapper.position is not None:
            out.position.x, out.position.y = map(float, self.mapper.position)
            cov = np.zeros((3, 3))
            cov[:2, :2] = self.mapper.covariance
            cov[2, 2] = 100.
            out.covariance = cov.ravel().tolist()
        self.estimate_pub.publish(out)
        result = self.association.posterior(self.drums)
        result['red_drums_mapped'] = len(self.drums)
        result['ping_stats'] = {'frames': self.stats['frames'], 'valid': self.stats['valid'],
                                'rejections': self.stats['reasons']}
        self.association_pub.publish(String(data=json.dumps(result)))


def main():
    run(AcousticEstimator)
