"""Green-light order link: the team's top-side lamp sends the flare order to the AUV.

Rule 9.4 / 10.4: after Navigation the team receives the order (e.g. R-B-Y) and may send it to
the AUV with its own communication equipment; top-side equipment stays in the starting zone
(a single tether, may be submerged). XYZ Octagon link: a green lamp in the starting zone,
ON = 1, OFF = 0 (plain on/off keying, NRZ), received by the AUV's camera.

Frame (bit period T, default 0.4 s):

    1 1 1 1 0 | b2 b1 b0 p | 0 0 0
    preamble    payload       gap (lamp off)

  b2 b1 b0  index of the order among the six permutations (FLARE_ORDERS, MSB first)
  p         even parity over b2 b1 b0
Indices 6 and 7 are invalid, so the payload carries 1 parity bit + an invalid-code check.
The payload never contains more than two consecutive ONs (checked in the tests), so the
4-bit ON run of the preamble is unique: the receiver finds it, measures T from it (no
clock agreement needed beyond +-20 %), samples the next five bit centres and validates.
One frame lasts 12 T (4.8 s); the lamp repeats it continuously. The receiver forwards a
validated order as the standard text frame `$SAUVC,ORDER,R-B-Y*hh` to /comms/modem_rx;
comms_receiver latches the first valid order and replaces it only after two identical
different frames (a team correction).

Pure Python; used by green_light_receiver (vehicle), sim_topside_light (simulation) and the
transmitter firmware (firmware/topside_green_light, same table and frame).
"""
from collections import deque
import itertools

import numpy as np

FLARE_ORDERS = tuple('-'.join(p) for p in itertools.permutations('RYB'))   # R-Y-B, R-B-Y, Y-R-B, Y-B-R, B-R-Y, B-Y-R
PREAMBLE = (1, 1, 1, 1, 0)
GAP = (0, 0, 0)
BIT_PERIOD = 0.4


def order_index(order):
    from .comms import normalise_order
    return FLARE_ORDERS.index(normalise_order(order))


def payload_bits(index):
    if not 0 <= int(index) < len(FLARE_ORDERS):
        raise ValueError('order index must be 0..5')
    b = [(int(index) >> k) & 1 for k in (2, 1, 0)]
    return b + [b[0] ^ b[1] ^ b[2]]


def encode_order(order):
    """Bit sequence (one frame incl. gap) for an order such as 'R-B-Y'."""
    return list(PREAMBLE) + payload_bits(order_index(order)) + list(GAP)


def decode_payload(bits):
    """Order string from the 4 payload bits, or None (parity / invalid index)."""
    if len(bits) != 4 or any(b not in (0, 1) for b in bits):
        return None
    b2, b1, b0, p = bits
    if b2 ^ b1 ^ b0 != p:
        return None
    index = b2 * 4 + b1 * 2 + b0
    return FLARE_ORDERS[index] if index < len(FLARE_ORDERS) else None


def lamp_state(bits, t, start, period=BIT_PERIOD):
    """Lamp ON/OFF at time t for a frame sequence repeated from `start`."""
    if t < start:
        return False
    k = int((t - start) // period) % len(bits)
    return bool(bits[k])


class GreenLightDecoder:
    """Bit recovery from a time series of lamp intensity samples (any sensor).

    add(t, intensity) -> list of decoded orders completed by this sample.
    The ON/OFF threshold adapts to the recent intensity range (the lamp's brightness at the
    camera changes with range and water); frames need a minimum contrast. Runs shorter than
    0.3 T are glitches (merged). The preamble's 4-bit ON run sets the bit period T (accepted
    0.78 - 1.3 x the nominal period: a 2-bit payload run can never pass), each payload bit
    is the state at its bit centre. An order is RETURNED only after `confirmations`
    consecutive identical frames (one parity bit and the invalid-code check catch most,
    not all, bit errors)."""

    def __init__(self, period=BIT_PERIOD, window=20., min_contrast=12., min_samples_per_bit=1, confirmations=2):
        self.period, self.window, self.min_contrast = float(period), float(window), float(min_contrast)
        self.min_samples_per_bit = int(min_samples_per_bit)
        self.confirmations = max(1, int(confirmations))
        self.streak = (None, 0)
        self.samples = deque()
        self.decoded, self.rejected, self.last_frame_end = [], 0, -1e9
        self.status = 'no samples'

    def threshold(self):
        values = np.array([v for _, v in self.samples], float)
        if len(values) < 8:
            return None, 0.
        low, high = np.percentile(values, 15), np.percentile(values, 97)
        return .5 * (low + high), float(high - low)

    def add(self, t, intensity):
        t, intensity = float(t), float(intensity)
        if self.samples and t <= self.samples[-1][0]:
            if t < self.samples[-1][0] - 1.:          # clock reset (new run)
                self.samples.clear()
                self.last_frame_end = -1e9
            return []
        self.samples.append((t, intensity))
        while self.samples and self.samples[0][0] < t - self.window:
            self.samples.popleft()
        level, contrast = self.threshold()
        if level is None or contrast < self.min_contrast:
            self.status = 'no lamp contrast (%.1f < %.1f)' % (contrast, self.min_contrast)
            return []
        return self._scan(level)

    def _runs(self, level):
        """[(state, t_start, t_end)] with edges midway between samples. Glitches (runs shorter
        than 0.3 T: a reflection, a bubble, a dropped frame) are merged into their neighbours."""
        times = [s[0] for s in self.samples]
        values = np.array([s[1] for s in self.samples], float)
        if len(values) >= 3:            # 3-sample median: isolated misread frames do not split a run
            padded = np.r_[values[0], values, values[-1]]
            values = np.median(np.stack([padded[:-2], padded[1:-1], padded[2:]]), axis=0)
        states = list(values > level)
        runs = []
        start = times[0]
        for i in range(1, len(times)):
            if states[i] != states[i - 1]:
                edge = .5 * (times[i] + times[i - 1])
                runs.append([states[i - 1], start, edge])
                start = edge
        runs.append([states[-1], start, times[-1]])
        shortest = .3 * self.period
        changed = True
        while changed and len(runs) > 2:
            changed = False
            for k in range(1, len(runs) - 1):
                if runs[k][2] - runs[k][1] < shortest:
                    # absorb the glitch and merge the (equal-state) neighbours
                    runs[k - 1][2] = runs[k + 1][2]
                    del runs[k:k + 2]
                    changed = True
                    break
        return [tuple(r) for r in runs]

    def _value_at_runs(self, runs, centre):
        for state, a, b in runs:
            if a <= centre < b:
                return int(state)
        return None

    def _value_at(self, level, centre, half):
        values = [v > level for t, v in self.samples if abs(t - centre) <= half]
        if len(values) < self.min_samples_per_bit:
            return None
        ones = sum(values)
        return 1 if ones * 2 > len(values) else 0 if ones * 2 < len(values) else None

    def _scan(self, level):
        out = []
        runs = self._runs(level)
        last_t = self.samples[-1][0]
        for i, (state, a, b) in enumerate(runs[:-1]):
            if not state or b <= self.last_frame_end:
                continue
            measured = (b - a) / 4.
            if not .78 * self.period <= measured <= 1.3 * self.period:
                continue
            # Both ends keep their clocks to << 1 %: use the configured period unless the
            # preamble says otherwise by > 12 %, and place the frame from BOTH preamble edges
            # (each is known to half a camera frame).
            period = self.period if abs(measured / self.period - 1.) < .12 else measured
            b = .5 * ((a + 4. * period) + b)
            # The preamble's trailing 0, then 4 payload bits: the frame needs data up to b + 5 T.
            if last_t < b + 5. * period:
                break
            zero = self._value_at_runs(runs, b + .5 * period)
            bits = [self._value_at_runs(runs, b + (1.5 + k) * period) for k in range(4)]
            if zero != 0 or None in bits:
                self.rejected += 1
                self.status = 'frame with unreadable bits'
                self.last_frame_end = b + 5. * period
                self.streak = (None, 0)
                continue
            order = decode_payload(bits)
            self.last_frame_end = b + 5. * period
            if order is None:
                self.rejected += 1
                self.status = 'frame failed parity / code check %s' % bits
                self.streak = (None, 0)
                continue
            self.decoded.append((b, order))
            count = self.streak[1] + 1 if self.streak[0] == order else 1
            self.streak = (order, count)
            self.status = 'decoded %s (T = %.2f s, %d/%d consecutive)' % (order, period, count, self.confirmations)
            if count >= self.confirmations:
                out.append(order)
        return out
