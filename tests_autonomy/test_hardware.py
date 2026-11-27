"""Vehicle hardware layer (no ROS, no hardware): XYZ Octagon eight-thruster allocation (and the
v3 six-thruster layout), thrust curve, velocity control with roll / pitch hold, STM32 serial
protocol, hub firmware model (arming, failsafe, e-stop, slew, ball winch + electromagnet) and
the hydrophone capture link."""
from pathlib import Path
import math
import struct
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/auv_hardware'))
from auv_hardware.thruster_allocation import (Allocator, ThrustCurve, SlewLimiter, Thruster, default_layout, pulses,
                                              layout_from_config, DOF, default_layout_v3)
from auv_hardware.velocity_control import VelocityController
from auv_hardware import protocol as P
from auv_hardware.hub_model import HubModel, DISARMED, ARMED, FAILSAFE, ESTOPPED
from auv_hardware.hydrophone_link import chunks, CaptureAssembler, deskew

VECTOR_CRC = '2247'   # CRC-16/CCITT-FALSE of the body, little endian (0x4722)


class AllocationTests(unittest.TestCase):
    def setUp(self):
        self.alloc = Allocator(default_layout())

    def test_octagon_layout_controls_six_dof_and_decouples_groups(self):
        """XYZ Octagon: 4 vectored horizontal (surge, sway, yaw) + 4 vertical (heave, roll, pitch)."""
        self.assertEqual(len(self.alloc.thrusters), 8)
        self.assertEqual(sorted(map(sorted, self.alloc.groups)), [[0, 1, 2, 3], [4, 5, 6, 7]])
        for dof in DOF:
            request = {dof: 5. if dof in ('surge', 'sway', 'heave') else 1.}
            thrusts, scale = self.alloc.thrusts(request)
            produced = self.alloc.wrench(thrusts)
            expected = np.zeros(6)
            expected[DOF.index(dof)] = request[dof]
            np.testing.assert_allclose(produced, expected, atol=1e-9, err_msg=dof)
            self.assertTrue(np.all(scale == 1.))
            # each request uses only its own group (a heave request never spins a horizontal motor)
            group = [0, 1, 2, 3] if dof in ('surge', 'sway', 'yaw') else [4, 5, 6, 7]
            other = sorted(set(range(8)) - set(group))
            np.testing.assert_allclose(np.asarray(thrusts)[other], 0., atol=1e-9)

    def test_v3_layout_still_rejects_roll(self):
        # two centre-line vertical thrusters (v3 vehicle) cannot hold roll
        alloc = Allocator(default_layout_v3(), ('surge', 'sway', 'heave', 'pitch', 'yaw'))
        self.assertEqual(sorted(map(sorted, alloc.groups)), [[0, 1, 2, 3], [4, 5]])
        with self.assertRaises(ValueError):
            Allocator(default_layout_v3(), ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw'))

    def test_saturation_keeps_direction_and_spares_the_other_group(self):
        thrusts, scale = self.alloc.thrusts({'surge': 400., 'yaw': 20., 'heave': 10.})
        produced = self.alloc.wrench(thrusts)
        horizontal = produced[[0, 1, 5]]
        self.assertAlmostEqual(horizontal[1], 0., places=6)                      # no sway appears
        self.assertAlmostEqual(horizontal[2] / horizontal[0], 20. / 400., places=6)   # direction kept
        self.assertTrue(np.all(scale[:4] < 1.))
        self.assertAlmostEqual(produced[2], 10., places=6)                       # heave untouched
        self.assertTrue(np.all(scale[4:] == 1.))
        for th, t in zip(self.alloc.thrusters, thrusts):
            self.assertLessEqual(t, th.max_forward + 1e-9)
            self.assertGreaterEqual(t, -th.max_reverse - 1e-9)

    def test_config_layout_and_reversed_thruster(self):
        entries = [{'name': t.name, 'position': t.position.tolist(), 'direction': t.direction.tolist()}
                   for t in default_layout()]
        entries[0]['reversed'] = True
        layout = layout_from_config(entries)
        curve = ThrustCurve()
        out = pulses(layout, [10., 10., 0., 0., 0., 0., 0., 0.], curve)
        self.assertLess(out[0], 1475)                # reversed: positive thrust -> reverse pulse
        self.assertGreater(out[1], 1525)
        self.assertEqual(out[2:], [1500] * 6)


class ThrustCurveTests(unittest.TestCase):
    def test_neutral_deadband_monotonic_and_limits(self):
        c = ThrustCurve()
        self.assertEqual(c.pulse(0.), 1500)
        self.assertGreater(c.pulse(.5), 1525)
        self.assertLess(c.pulse(-.5), 1475)
        values = [c.pulse(t) for t in np.linspace(-45, 55, 101)]
        self.assertTrue(all(b >= a for a, b in zip(values, values[1:])))
        self.assertEqual(c.pulse(500.), 1900)
        self.assertEqual(c.pulse(-500.), 1100)
        for t in (-30., -6., 7., 20., 40.):
            self.assertAlmostEqual(c.thrust(c.pulse(t)), t, delta=.6)

    def test_slew_limiter(self):
        s = SlewLimiter(2, rate=80.)
        s([0., 0.], 0.)
        out = s([40., -40.], .1)
        np.testing.assert_allclose(out, [8., -8.])
        s.reset()
        np.testing.assert_allclose(s([40., 0.], 5.), [0., 0.])


class VelocityControlTests(unittest.TestCase):
    def test_feedforward_feedback_and_antiwindup(self):
        c = VelocityController()
        w = c.wrench(0., {'surge': .3}, None)
        self.assertGreater(w['surge'], 0.)
        self.assertEqual(w['sway'], 0.)
        stuck = None
        for i in range(500):
            stuck = c.wrench(.02 * (i + 1), {'surge': .3}, {'surge': 0.})
        self.assertLessEqual(c.integral['surge'], c.gains['surge'].integral_limit + 1e-9)
        self.assertGreater(stuck['surge'], w['surge'])
        level = c.wrench(11., {}, None, pitch=.1, pitch_rate=0.)
        self.assertLess(level['pitch'], 0.)          # nose-up pitch -> nose-down moment
        self.assertEqual(level['roll'], 0.)
        level = c.wrench(12., {}, None, roll=.1, roll_rate=.05)
        self.assertLess(level['roll'], 0.)           # starboard-down roll -> restoring moment
        self.assertAlmostEqual(level['roll'], -(c.roll_kp * .1 + c.roll_kd * .05))


class ProtocolTests(unittest.TestCase):
    def test_crc_vector_and_roundtrip(self):
        self.assertEqual(P.crc16(b'123456789'), 0x29B1)
        data = P.thrust_frame(7, [1500, 1600, 1400, 1500, 1550, 1450])
        # byte vector shared with firmware/tests/test_host.c (same bytes and CRC there)
        self.assertEqual(data.hex(), 'a55a010f070006dc0540067805dc050e06aa05' + VECTOR_CRC)
        frames = P.Decoder().feed(data)
        self.assertEqual(frames[0][0], P.THRUST)
        self.assertEqual(P.parse_thrust(frames[0][1]), (7, [1500, 1600, 1400, 1500, 1550, 1450]))

    def test_decoder_resyncs_and_counts_crc_errors(self):
        d = P.Decoder()
        good = P.frame(P.PING, struct.pack('<H', 9))
        bad = bytearray(P.frame(P.PING, struct.pack('<H', 10)))
        bad[-1] ^= 0xFF
        out = d.feed(b'\x00\xA5garbage' + bytes(bad) + good[:3])
        out += d.feed(good[3:] + b'\xA5')
        self.assertEqual([k for k, _ in out], [P.PING])
        self.assertEqual(d.errors, 1)

    def test_status_roundtrip(self):
        payload = P.status_payload(3, 1, P.FLAG_LEAK, 15800, 1234, 99000, 2, [1500] * 6)
        s = P.parse_status(payload)
        self.assertEqual((s['state'], s['leak'], s['kill_switch_open'], s['battery_v'], s['pulses']),
                         ('ARMED', True, False, 15.8, [1500] * 6))
        self.assertNotIn('winch_m', s)               # old hub firmware without the winch
        s = P.parse_status(P.status_payload(3, 1, P.FLAG_PRESENCE, 15800, 0, 99000, 0, [1500] * 8, (412, True)))
        self.assertEqual((len(s['pulses']), s['winch_m'], s['magnet'], s['claw_presence']), (8, .412, True, True))

    def test_winch_frame_bytes(self):
        data = P.winch_frame(.3004, True)
        kind, payload = P.Decoder().feed(data)[0]
        self.assertEqual((kind, struct.unpack('<HB', payload)), (P.WINCH, (300, 1)))
        self.assertEqual(struct.unpack('<HB', P.Decoder().feed(P.winch_frame(-1., False))[0][1]), (0, 0))


class HubModelTests(unittest.TestCase):
    def armed_hub(self):
        hub = HubModel()
        hub.receive(P.thrust_frame(1, [1500] * 8) + P.arm_frame())
        self.assertEqual(hub.state, ARMED)
        return hub

    def test_arming_requires_key_neutral_and_closed_kill_switch(self):
        hub = HubModel()
        hub.receive(P.frame(P.ARM, struct.pack('<I', 1234)))
        self.assertEqual(hub.state, DISARMED)
        hub.receive(P.thrust_frame(1, [1700] * 8) + P.arm_frame())
        self.assertEqual(hub.state, DISARMED)                       # not neutral
        hub = HubModel()
        hub.kill_switch_open = True
        hub.receive(P.thrust_frame(1, [1500] * 8) + P.arm_frame())
        self.assertEqual(hub.state, DISARMED)

    def test_slew_saturation_and_link_timeout(self):
        hub = self.armed_hub()
        command = [2500, 1000, 1500, 1500, 1500, 1500, 1500, 1700]
        hub.receive(P.thrust_frame(2, command))
        hub.tick(50)
        self.assertEqual((hub.applied[0], hub.applied[7]), (1600, 1600))   # 2 us/ms slew, eighth ESC too
        for _ in range(20):
            hub.receive(P.thrust_frame(2, command))
            hub.tick(20)
        self.assertEqual(hub.applied[:2], [1900, 1100])             # clamped to 1100..1900
        hub.tick(251)
        self.assertEqual(hub.state, FAILSAFE)
        self.assertEqual(hub.applied, [1500] * 8)                   # neutral at once, no slew
        hub.receive(P.thrust_frame(3, [1700] * 8))
        hub.tick(1)
        self.assertEqual(hub.state, FAILSAFE)                       # must see neutral first
        hub.receive(P.thrust_frame(4, [1500] * 8))
        self.assertEqual(hub.state, ARMED)

    def test_short_thrust_frame_updates_only_its_channels(self):
        hub = self.armed_hub()
        hub.receive(P.thrust_frame(2, [1500] * 6 + [1600, 1600]))
        hub.receive(P.thrust_frame(3, [1550] * 6))                  # v3 host: six pulses
        for _ in range(100):
            hub.tick(1)
        self.assertEqual(len(hub.applied), 8)
        self.assertEqual(hub.applied, [1550] * 6 + [1600, 1600])

    def test_winch_follows_rope_target_and_never_drops_the_ball_on_stop(self):
        hub = HubModel()
        self.assertTrue(hub.magnet)                                 # loaded ball held at power-up
        hub.receive(P.winch_frame(.30, True))                       # works while DISARMED
        hub.tick(10)
        self.assertLessEqual(hub.winch_rate, hub.winch_accel * .01 + 1e-9)   # acceleration limit
        peak = 0.
        for _ in range(400):
            hub.tick(10)
            peak = max(peak, hub.winch_rate)
        self.assertLessEqual(peak, hub.winch_max_rate + 1e-6)      # 120 mm/s
        self.assertEqual(hub.winch_mm(), 300)
        hub.receive(P.winch_frame(.90, False))                     # beyond the travel: clamped; magnet off
        self.assertFalse(hub.magnet)
        for _ in range(600):
            hub.tick(10)
        self.assertEqual(hub.winch_mm(), 800)
        hub = self.armed_hub()
        hub.receive(P.winch_frame(.50, True))
        for _ in range(100):
            hub.tick(10)
        hub.receive(P.frame(P.ESTOP))
        hub.tick(1)
        position = hub.winch_mm()
        for _ in range(100):
            hub.tick(10)
        self.assertEqual((hub.state, hub.winch_rate, hub.winch_mm(), hub.magnet), (ESTOPPED, 0., position, True))
        status = P.parse_status(P.Decoder().feed(hub.status())[0][1])
        self.assertEqual((status['winch_m'], status['magnet']), (position / 1000., True))

    def test_estop_kill_switch_and_leak_latch(self):
        hub = self.armed_hub()
        hub.receive(P.frame(P.ESTOP))
        hub.tick(1)
        self.assertEqual((hub.state, hub.applied), (ESTOPPED, [1500] * 8))
        hub.receive(P.thrust_frame(5, [1500] * 8) + P.arm_frame())
        self.assertEqual(hub.state, ESTOPPED)                       # latched until DISARM
        hub.receive(P.frame(P.DISARM))
        self.assertEqual(hub.state, DISARMED)
        hub = self.armed_hub()
        hub.leak = True
        hub.tick(1)
        self.assertEqual(hub.state, ESTOPPED)
        status = P.parse_status(P.Decoder().feed(hub.status())[0][1])
        self.assertTrue(status['leak'])
        self.assertEqual(status['state'], 'ESTOP')


class HydrophoneLinkTests(unittest.TestCase):
    def test_chunked_capture_roundtrip_and_deskew(self):
        rate, skew_ns, f = 500000., 500, 45000.
        n = 400
        t = np.arange(n) / rate
        # channel k sampled k * skew late (sequential ADC scan) -> deskew must realign
        raw = np.array([1500 * np.sin(2 * np.pi * f * (t + k * skew_ns * 1e-9)) for k in range(4)])
        assembler = CaptureAssembler()
        result = None
        for kind, payload in chunks(11, rate, np.round(raw).astype(np.int16), skew_ns):
            framed = P.Decoder().feed(P.frame(kind, payload))[0]
            result = assembler.feed(*framed) or result
        self.assertIsNotNone(result)
        self.assertEqual(result['pcm'].shape, (4, n))
        middle = slice(50, n - 50)
        for k in range(1, 4):
            np.testing.assert_allclose(result['pcm'][k][middle], result['pcm'][0][middle], atol=.01)
        unaligned = raw / 2048.
        self.assertGreater(np.abs(unaligned[3][middle] - unaligned[0][middle]).max(), .05)


if __name__ == '__main__':
    unittest.main()
