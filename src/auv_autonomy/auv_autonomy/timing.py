"""Timestamp freshness checks.

Every node keeps its own ROS clock, updated from /clock (simulation) or the
system clock (vehicle). A sensor message can therefore carry a stamp slightly
AHEAD of the receiving node's clock: in simulation the image is rendered at
sim time t while the node has only processed /clock up to t - (transport
delay). Such data is fresh, not stale. A lead of more than CLOCK_LEAD seconds
indicates a clock fault and is rejected.
"""
import math

CLOCK_LEAD = .25


def is_fresh(now, stamp, timeout, future=CLOCK_LEAD):
    age = float(now) - float(stamp)
    return math.isfinite(age) and -future <= age < timeout
