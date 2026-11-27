import sys, time, threading
from gz.transport13 import Node
from gz.msgs10 import double_pb2, model_pb2, clock_pb2
node = Node(); st = {}; lock = threading.Lock(); simt = [None]
names = ['A_neg_vel', 'B_pos_vel', 'C_neg_force', 'D_neg_vel_nohit']
def mk(n):
    def cb(msg):
        for j in msg.joint:
            if j.name == 'claw_extend':
                with lock: st[n] = (round(j.axis1.position, 4), round(j.axis1.velocity, 3))
    return cb
for n in names: node.subscribe(model_pb2.Model, '/%s/js' % n, mk(n))
node.subscribe(clock_pb2.Clock, '/clock', lambda m: simt.__setitem__(0, m.sim.sec + m.sim.nsec * 1e-9))
pubs = {n: node.advertise('/%s/cmd' % n, double_pb2.Double) for n in names}
plan = [(0.2, 3.0), (0.1, 2.0), (0.4, 3.0), (0.0, 4.0)]
while simt[0] is None: time.sleep(.1)
for target, hold in plan:
    t0 = simt[0]; last = -1
    while simt[0] - t0 < hold:
        for n in names:
            m = double_pb2.Double(); m.data = (-target if n == 'B_pos_vel' else target); pubs[n].publish(m)
        k = int((simt[0] - t0) * 2)
        if k != last:
            last = k
            with lock: print('t=%6.2f cmd=%.2f %s' % (simt[0], target, {n: st.get(n) for n in names}), flush=True)
        time.sleep(.01)
