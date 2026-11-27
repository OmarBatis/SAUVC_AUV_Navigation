"""Reference model of the STM32 thruster hub firmware (firmware/thruster_hub).

Same state machine as the C firmware; used by the host-side loopback mode of
stm32_bridge (bench and CI without hardware) and by the unit tests.

  DISARMED  outputs neutral (1500 us); ARM with the key is accepted only if the kill
            switch is closed, no leak, and the last commanded pulses were neutral
  ARMED     applies THRUST pulses: clamped to [min_us, max_us], slew-limited
            (slew_us_per_ms), so a step from neutral to full takes ~0.2 s
  FAILSAFE  no valid frame for link_timeout_ms while ARMED: neutral immediately; a
            new valid THRUST frame re-enters ARMED only after the pulses are neutral
  ESTOP     ESTOP frame, kill switch opened or leak: neutral, latched until DISARM
            (and the kill switch closed again)
Ball winch (XYZ Octagon): WINCH frames set the rope payout target and the electromagnet;
the rope follows with a speed / acceleration limit in DISARMED and ARMED, is frozen in
FAILSAFE and ESTOP; the magnet keeps its last command (a stop never drops the ball).
The kill switch on the real vehicle ALSO cuts thruster power in hardware (rulebook:
kill switch turns off all propulsion); the firmware state only reports it.
"""
from .protocol import (THRUST, ARM, DISARM, ESTOP, PING, SERVO, WINCH, STATUS, ARM_KEY, FLAG_KILL, FLAG_LEAK,
                       FLAG_LOW_BATTERY, FLAG_PRESENCE, Decoder, frame, parse_thrust, status_payload)
import struct

DISARMED, ARMED, FAILSAFE, ESTOPPED = 0, 1, 2, 3


class HubModel:
    def __init__(self, channels=8, min_us=1100, max_us=1900, slew_us_per_ms=2., link_timeout_ms=250,
                 low_battery_mv=13600, winch_steps_per_mm=14.15, winch_max_mm_s=120., winch_accel_mm_s2=400.,
                 winch_max_mm=800):
        self.channels, self.min_us, self.max_us = channels, min_us, max_us
        self.slew, self.timeout, self.low_battery = slew_us_per_ms, link_timeout_ms, low_battery_mv
        self.state, self.applied, self.target = DISARMED, [1500] * channels, [1500] * channels
        self.servos = {}
        self.decoder, self.last_rx, self.now_ms, self.seq = Decoder(), 0, 0, 0
        self.kill_switch_open, self.leak, self.battery_mv, self.presence = False, False, 16000, False
        self.spm, self.winch_max_rate, self.winch_accel, self.winch_max_mm = (
            winch_steps_per_mm, winch_max_mm_s * winch_steps_per_mm, winch_accel_mm_s2 * winch_steps_per_mm, winch_max_mm)
        self.winch_position = self.winch_target = self.winch_rate = 0.
        self.magnet = True

    def receive(self, data):
        for kind, payload in self.decoder.feed(data):
            self.last_rx = self.now_ms
            if kind == THRUST:
                self.seq, pulses = parse_thrust(payload)
                # like the C firmware: the first n channels are updated, the others keep their target
                for i, pulse in enumerate(pulses[:self.channels]):
                    self.target[i] = min(self.max_us, max(self.min_us, pulse))
                if self.state == FAILSAFE and all(p == 1500 for p in self.target):
                    self.state = ARMED
            elif kind == ARM and len(payload) == 4 and struct.unpack('<I', payload)[0] == ARM_KEY:
                if self.state == DISARMED and not self.kill_switch_open and not self.leak and \
                        all(p == 1500 for p in self.target):
                    self.state = ARMED
            elif kind == DISARM:
                self.state, self.target = DISARMED, [1500] * self.channels
            elif kind == ESTOP:
                self.state = ESTOPPED
            elif kind == PING:
                self.seq = struct.unpack('<H', payload)[0]
            elif kind == SERVO:
                channel, pulse = struct.unpack('<BH', payload)
                self.servos[channel] = min(2500, max(500, pulse))
            elif kind == WINCH and len(payload) == 3:
                mm, magnet = struct.unpack('<HB', payload)
                self.winch_target = min(mm, self.winch_max_mm) * self.spm
                self.magnet = bool(magnet)

    def winch_mm(self):
        return int(round(max(0., self.winch_position / self.spm)))

    def _winch(self, dt_ms):
        dt = dt_ms / 1000.
        desired = 0.
        if self.state not in (ESTOPPED, FAILSAFE):
            error = self.winch_target - self.winch_position
            desired = max(-self.winch_max_rate, min(self.winch_max_rate, 8. * error)) if abs(error) >= .5 else 0.
        step = self.winch_accel * dt
        self.winch_rate += max(-step, min(step, desired - self.winch_rate))
        if self.state in (ESTOPPED, FAILSAFE):
            self.winch_rate = 0.
        self.winch_position += self.winch_rate * dt

    def tick(self, dt_ms=1):
        """Advance the firmware by dt_ms (1 ms control loop)."""
        self.now_ms += dt_ms
        if self.kill_switch_open or self.leak:
            if self.state != DISARMED:
                self.state = ESTOPPED
        if self.state == ARMED and self.now_ms - self.last_rx > self.timeout:
            self.state = FAILSAFE
        if self.state != ARMED:
            # neutral immediately (no slew: stopping is never rate limited)
            self.applied = [1500] * self.channels
            if self.state != FAILSAFE:
                self.target = [1500] * self.channels
            self._winch(dt_ms)
            return
        step = self.slew * dt_ms
        self.applied = [int(round(a + max(-step, min(step, t - a)))) for a, t in zip(self.applied, self.target)]
        self._winch(dt_ms)

    def status(self):
        flags = (FLAG_KILL if self.kill_switch_open else 0) | (FLAG_LEAK if self.leak else 0) | \
            (FLAG_LOW_BATTERY if self.battery_mv < self.low_battery else 0) | (FLAG_PRESENCE if self.presence else 0)
        return frame(STATUS, status_payload(self.seq, self.state, flags, self.battery_mv, 0, self.now_ms,
                                            self.decoder.errors, self.applied, (self.winch_mm(), self.magnet)))
