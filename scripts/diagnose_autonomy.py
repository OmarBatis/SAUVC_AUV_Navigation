#!/usr/bin/env python3
"""Live runtime diagnostics for the advanced stack (no ground-truth input).

Prints one line whenever the mission state, motion mode or hold reason changes
(and every 3 s): command, speed, localization quality, the limiting obstacle of
the collision check, claw state and task progress. Saves all samples to JSON.

  bash scripts/diagnose_autonomy.sh --seconds 120
"""
import argparse
from collections import Counter
from datetime import datetime
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Diagnostics(Node):
    def __init__(self):
        super().__init__('autonomy_diagnostics')
        self.samples, self.localization, self.control, self.fsm = [], {}, {}, []
        self.previous, self.printed, self.started = None, 0., time.monotonic()
        self.create_subscription(String, '/mission/status', self.on_status, 10)
        self.create_subscription(String, '/localization/status', self.on_json('localization'), 10)
        self.create_subscription(String, '/control/status', self.on_json('control'), 10)
        self.create_subscription(String, '/mission/fsm', self.on_fsm, 50)

    def on_json(self, field):
        def callback(msg):
            try:
                setattr(self, field, json.loads(msg.data))
            except ValueError:
                pass
        return callback

    def on_fsm(self, msg):
        try:
            record = json.loads(msg.data)
        except ValueError:
            return
        self.fsm.append(record)
        if 'from' in record:
            print('FSM %s -> %s: %s' % (record['from'], record['to'], record.get('reason')), flush=True)

    def on_status(self, msg):
        try:
            sample = json.loads(msg.data)
        except ValueError:
            return
        sample['elapsed_wall_s'] = time.monotonic() - self.started
        sample['localization_status'] = dict(self.localization)
        sample['controller'] = dict(self.control)
        self.samples.append(sample)
        key = (sample.get('state'), sample.get('motion'), sample.get('reason'))
        if key == self.previous and time.monotonic() - self.printed < 3.:
            return
        command = sample.get('command') or [0., 0., 0.]
        check = sample.get('collision_check') or {}
        manip = sample.get('manipulator') or {}
        action = sample.get('reason') or ('moving' if np.linalg.norm(command[:2]) > .01 else 'holding')
        limiting = ''
        if check.get('limiting_obstacle'):
            limiting = ' | limiting=%s clearance=%.2fm safe=%s/%s' % (
                check.get('limiting_obstacle'), check.get('desired_clearance_m', float('nan')),
                check.get('safe_candidates'), check.get('candidates'))
        print('%s | %s | %s | cmd=[%.2f %.2f %.2f] v=%.2f m/s | loc=%s std=%.2fm (%s) | claw=%s ball=%s | planner %.1f ms%s'
              % (sample.get('state'), sample.get('motion'), action, *command[:3], sample.get('speed_m_s') or 0.,
                 sample.get('tracking_state'), sample.get('localization_std_m') or 0.,
                 self.localization.get('reason', '?'), manip.get('state', '-'), manip.get('ball_present', '-'),
                 sample.get('planner_compute_ms') or 0., limiting), flush=True)
        self.previous, self.printed = key, time.monotonic()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--output', type=Path,
                        default=Path('runs') / ('diagnostics_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.json'))
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Diagnostics()
    try:
        while rclpy.ok() and time.monotonic() - node.started < args.seconds:
            rclpy.spin_once(node, timeout_sec=.2)
    except KeyboardInterrupt:
        pass
    finally:
        compute = [s['planner_compute_ms'] for s in node.samples if s.get('planner_compute_ms') is not None]
        report = {'scope': 'ROS runtime status capture; no ground-truth scoring',
                  'received_samples': len(node.samples),
                  'hold_samples': dict(Counter(s.get('reason') for s in node.samples if s.get('reason'))),
                  'planner_ms_p50_p95_max': np.percentile(compute, [50, 95, 100]).tolist() if compute else [],
                  'fsm_transitions': node.fsm, 'samples': node.samples}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, default=str))
        print('Diagnostics saved:', args.output)
        if not node.samples:
            print('No /mission/status received. Is the advanced launch running?')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
