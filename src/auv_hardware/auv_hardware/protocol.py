"""Binary serial protocol between the main computer and the STM32 thruster/sensor hub.

Same layout as firmware/common/sauvc_protocol.c (the C and Python implementations are
tested against the same byte vectors). Little endian.

    0xA5 0x5A | type u8 | length u8 | payload (length bytes) | CRC-16/CCITT-FALSE u16

CRC over type, length and payload (poly 0x1021, init 0xFFFF, no reflection;
"123456789" -> 0x29B1).

Host -> hub
  0x01 THRUST   seq u16, n u8, n x pulse u16 [us]   (pulses are applied only when ARMED)
  0x02 ARM      key u32 (0x41524D21 'ARM!') ; 0x03 DISARM (no payload)
  0x04 ESTOP    (no payload): latch neutral + ESTOP until DISARM
  0x05 PING     seq u16 (heartbeat when no thrust is sent)
  0x06 SERVO    channel u8, pulse u16 [us] (camera tilt / spare servos, ARMED or not)
  0x07 WINCH    rope payout mm u16, magnet u8 (XYZ Octagon ball winch + electromagnet; accepted
                in every state, frozen in ESTOP / FAILSAFE, the magnet is never switched off by them)
Hub -> host
  0x81 STATUS   seq u16 (last host seq), state u8, flags u8, battery mV u16, current cA u16,
                uptime ms u32, rx_errors u16, n u8, n x applied pulse u16,
                [winch payout mm u16, magnet u8]  (hub firmware with the winch)
                state: 0 DISARMED, 1 ARMED, 2 FAILSAFE (link timeout), 3 ESTOP
                flags: bit0 kill switch open, bit1 leak, bit2 low battery, bit3 watchdog reset,
                       bit4 ball held (hall sensor at the magnet face; v3: claw switch)
  0x82 SENSORS  pressure Pa u32, temperature cdegC i16, leak raw u16
"""
import struct

MAGIC = b'\xA5\x5A'
THRUST, ARM, DISARM, ESTOP, PING, SERVO, WINCH = 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07
STATUS, SENSORS = 0x81, 0x82
ARM_KEY = 0x41524D21
STATES = {0: 'DISARMED', 1: 'ARMED', 2: 'FAILSAFE', 3: 'ESTOP'}
FLAG_KILL, FLAG_LEAK, FLAG_LOW_BATTERY, FLAG_WATCHDOG, FLAG_PRESENCE = 1, 2, 4, 8, 16


def crc16(data, crc=0xFFFF):
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(kind, payload=b''):
    if len(payload) > 255:
        raise ValueError('payload too long')
    body = bytes([kind, len(payload)]) + payload
    return MAGIC + body + struct.pack('<H', crc16(body))


def thrust_frame(seq, pulses):
    return frame(THRUST, struct.pack('<HB', seq & 0xFFFF, len(pulses)) + struct.pack('<%dH' % len(pulses), *pulses))


def arm_frame():
    return frame(ARM, struct.pack('<I', ARM_KEY))


def winch_frame(payout_m, magnet):
    mm = int(round(max(0., float(payout_m)) * 1000.))
    return frame(WINCH, struct.pack('<HB', min(mm, 0xFFFF), 1 if magnet else 0))


def status_payload(seq, state, flags, battery_mv, current_ca, uptime_ms, rx_errors, pulses, winch=None):
    out = struct.pack('<HBBHHIHB', seq & 0xFFFF, state, flags, battery_mv, current_ca, uptime_ms & 0xFFFFFFFF,
                      rx_errors & 0xFFFF, len(pulses)) + struct.pack('<%dH' % len(pulses), *pulses)
    if winch is not None:
        out += struct.pack('<HB', int(winch[0]) & 0xFFFF, 1 if winch[1] else 0)
    return out


def parse_status(payload):
    seq, state, flags, mv, ca, uptime, errors, n = struct.unpack_from('<HBBHHIHB', payload)
    pulses = list(struct.unpack_from('<%dH' % n, payload, 15))
    out = {'seq': seq, 'state': STATES.get(state, 'UNKNOWN'), 'kill_switch_open': bool(flags & FLAG_KILL),
           'leak': bool(flags & FLAG_LEAK), 'low_battery': bool(flags & FLAG_LOW_BATTERY),
           'watchdog_reset': bool(flags & FLAG_WATCHDOG), 'claw_presence': bool(flags & FLAG_PRESENCE),
           'battery_v': mv / 1000., 'current_a': ca / 100.,
           'uptime_s': uptime / 1000., 'rx_errors': errors, 'pulses': pulses}
    if len(payload) >= 15 + 2 * n + 3:
        mm, magnet = struct.unpack_from('<HB', payload, 15 + 2 * n)
        out['winch_m'], out['magnet'] = mm / 1000., bool(magnet)
    return out


def parse_thrust(payload):
    seq, n = struct.unpack_from('<HB', payload)
    return seq, list(struct.unpack_from('<%dH' % n, payload, 3))


class Decoder:
    """Streaming decoder: feed bytes, get (type, payload) frames; resynchronises on the
    magic bytes and drops frames with a bad CRC (counted in `errors`)."""
    def __init__(self):
        self.buffer, self.errors = bytearray(), 0

    def feed(self, data):
        self.buffer += data
        frames = []
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                del self.buffer[:-1]           # keep a possible first magic byte
                return frames
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 4:
                return frames
            length = self.buffer[3]
            total = 4 + length + 2
            if len(self.buffer) < total:
                return frames
            body = bytes(self.buffer[2:4 + length])
            (crc,) = struct.unpack_from('<H', self.buffer, 4 + length)
            if crc16(body) == crc:
                frames.append((body[0], body[2:]))
                del self.buffer[:total]
            else:
                self.errors += 1
                del self.buffer[:2]            # skip this magic, resync
