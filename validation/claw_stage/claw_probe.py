"""Drive the claw stage through gz topics and log its joint position (no ROS)."""
import sys, time, threading
from gz.transport13 import Node
from gz.msgs10 import double_pb2, model_pb2, clock_pb2
node = Node()
state = {'ext': None, 'vel': None, 'fing': None, 'simt': None}
lock = threading.Lock()
def on_js(msg):
    with lock:
        f = []
        for j in msg.joint:
            if j.name == 'claw_extend':
                state['ext'], state['vel'] = j.axis1.position, j.axis1.velocity
            elif j.name.startswith('claw_finger_'):
                f.append(round(j.axis1.position, 3))
        state['fing'] = f
def on_clock(msg):
    with lock:
        state['simt'] = msg.sim.sec + msg.sim.nsec * 1e-9
node.subscribe(model_pb2.Model, '/model/auv/joint_state', on_js)
node.subscribe(clock_pb2.Clock, '/clock', on_clock)
pub = node.advertise('/model/auv/claw/extend_cmd', double_pb2.Double)
fpub = node.advertise('/model/auv/claw/finger_cmd', double_pb2.Double)
plan = [float(a) for a in sys.argv[1].split(',')]     # extension targets
hold = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0  # sim seconds per target
while state['simt'] is None:
    time.sleep(.2)
for target in plan:
    t0 = state['simt']
    last = -1
    while state['simt'] - t0 < hold:
        m = double_pb2.Double(); m.data = target; pub.publish(m)
        f = double_pb2.Double(); f.data = 0.0; fpub.publish(f)
        with lock:
            k = int((state['simt'] - t0) * 10)
            if k != last:
                last = k
                print('t=%7.2f cmd=%.3f ext=%s vel=%s fingers=%s' % (state['simt'], target,
                      None if state['ext'] is None else round(state['ext'], 4),
                      None if state['vel'] is None else round(state['vel'], 4), state['fing']), flush=True)
        time.sleep(.02)
