#!/usr/bin/env python3
"""Record mission diagnostics to JSON lines (evaluation / debugging tool).

    python3 scripts/mission_recorder.py OUTPUT.jsonl [--duration S] [--odom-rate HZ]

JSON string topics are parsed; odometry is summarised at --odom-rate; the
manipulator state is recorded on change. Runs until --duration (wall seconds)
or Ctrl-C. Uses simulation time when /clock is present.
"""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, UInt32
from nav_msgs.msg import Odometry

STRING_TOPICS = ['/mission/status', '/mission/fsm', '/planner/status', '/planner/events', '/localization/status',
                 '/control/status', '/perception/gate_sonar_status', '/acoustics/association', '/perception/mat',
                 '/perception/surfacing_square', '/comms/status', '/mission/flare_order',
                 '/evaluation/localization', '/evaluation/score', '/evaluation/events', '/sim/referee/events',
                 '/sim/comms_log', '/sim/gripper_state']
THROTTLE = {'/mission/status': .5, '/planner/status': .5, '/localization/status': .5, '/control/status': 1.,
            '/perception/mat': 1., '/perception/surfacing_square': 1., '/acoustics/association': 1.,
            '/evaluation/localization': 1., '/evaluation/score': 2., '/comms/status': 2., '/sim/gripper_state': .5,
            '/perception/gate_sonar_status': 1.}


class Recorder(Node):
    def __init__(self, path, odom_rate):
        super().__init__('mission_recorder')
        self.out = open(path, 'w', buffering=1)
        self.period = 1.0 / odom_rate
        self.last = {}
        self.last_manip = None
        for topic in STRING_TOPICS:
            self.create_subscription(String, topic, lambda m, t=topic: self.on_string(t, m), 50)
        for topic in ['/ground_truth', '/localization/odom']:
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_odom(t, m), 50)
        self.create_subscription(Bool, '/localization/valid', lambda m: self.on_simple('/localization/valid', m.data), 10)
        self.create_subscription(UInt32, '/localization/revision', lambda m: self.on_simple('/localization/revision', m.data), 10)
        try:
            from auv_nav_msgs.msg import ManipulatorState, TargetArray, BallObservationArray
            self.create_subscription(ManipulatorState, '/manipulator/state', self.on_manip, 10)
            self.create_subscription(TargetArray, '/perception/tracked_targets', self.on_targets, 10)
            self.create_subscription(BallObservationArray, '/perception/balls', self.on_balls, 20)
        except ImportError:
            pass

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def write(self, topic, data):
        self.out.write(json.dumps({'t_wall': time.time(), 't_sim': self.sim_now(), 'topic': topic, 'data': data}) + '\n')

    def throttled(self, topic, period):
        now = self.sim_now()
        if now - self.last.get(topic, -1e9) < period:
            return True
        self.last[topic] = now
        return False

    def on_string(self, topic, msg):
        if topic in THROTTLE and self.throttled(topic, THROTTLE[topic]):
            return
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            data = msg.data
        self.write(topic, data)

    def on_simple(self, topic, value):
        if topic == '/localization/valid' and self.throttled(topic, .5):
            return
        self.write(topic, value)

    def on_manip(self, msg):
        record = {'extension': round(msg.extension, 3), 'fingers_closed': msg.fingers_closed,
                  'fingers_open': msg.fingers_open, 'ball_present': msg.ball_present,
                  'visual_possession': msg.visual_possession, 'stalled': msg.stalled, 'state': msg.state,
                  'last_event': msg.last_event}
        if record != self.last_manip:
            self.last_manip = record
            self.write('/manipulator/state', record)

    def on_balls(self, msg):
        """Golf balls (front camera) every frame; payload-ball frames (down camera) at 2 Hz."""
        if not msg.balls:
            return
        golf = any(b.label == 'golf_ball' for b in msg.balls)
        if not golf and self.throttled('/perception/balls:down', .5):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.write('/perception/balls', {'stamp': stamp, 'balls': [
            {'label': b.label, 'camera': b.camera, 'colour': b.flare_colour, 'context': b.context,
             'base': [round(b.position.x, 3), round(b.position.y, 3), round(b.position.z, 3)],
             'confidence': round(float(b.confidence), 2)} for b in msg.balls]})

    def on_targets(self, msg):
        if self.throttled('/perception/tracked_targets', 1.0):
            return
        stamp = self.sim_now()
        items = []
        for t in msg.targets:
            cov = list(t.position_covariance)
            seen = t.observed_at.sec + t.observed_at.nanosec * 1e-9
            items.append({'label': t.label, 'id': int(t.track_id), 'hits': int(t.hits), 'camera': t.camera,
                          'method': t.method, 'p': [round(t.position.x, 3), round(t.position.y, 3), round(t.position.z, 3)],
                          'std_xy': round(max(cov[0], cov[4], 0.) ** .5, 3), 'std_z': round(max(cov[8], 0.) ** .5, 3),
                          'age': round(stamp - seen, 2)})
        self.write('/perception/tracked_targets', items)

    def on_odom(self, topic, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp - self.last.get(topic, -1e9) < self.period:
            return
        self.last[topic] = stamp
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        cov = list(msg.pose.covariance)
        self.write(topic, {'stamp': stamp, 'p': [p.x, p.y, p.z], 'q': [q.x, q.y, q.z, q.w],
                           'v': [msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z],
                           'cov_xy': [cov[0], cov[1], cov[6], cov[7]]})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--duration', type=float, default=1e9)
    parser.add_argument('--odom-rate', type=float, default=5.0)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder(args.output, args.odom_rate)
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    end = time.time() + args.duration
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
