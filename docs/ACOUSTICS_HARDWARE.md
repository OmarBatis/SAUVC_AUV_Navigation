# Low-cost pinger receiver (45 kHz) and order link

**v4.0 — XYZ Octagon: two piezo hydrophones.** The receiver digitises 2 channels
(`CAP_CHANNELS 2`, STM32G474 ADC1 + ADC2 dual simultaneous at 500 kS/s); the pair sits port /
starboard on the frame bottom, 0.42 m apart, and measures the time difference of arrival
(leading edge), not the carrier phase. Use identical preamps and cable lengths, then measure
the residual channel delay (common transducer at broadside → `channel_delays_s`). Method,
accuracy and the mission use: docs/XYZ_OCTAGON_V4.md §3. The four-channel description below
is the v3 array (still built with `-DCAP_CHANNELS=4`).


**Requirement (rulebook 2027.3.2, Target Acquisition):** one red drum, chosen at
random and possibly changed between attempts, holds an **RJE ULB-362B/45 kHz**
pinger (manual: 45 kHz ± 1 kHz, pulse ≥ 9 ms, ~1 pulse/s, ≥ 160.5 dB re 1 µPa @ 1 m).
Dropping the ball in that drum is worth 50 points (blue 30, other red 10). No
sonar is required by the rules: a passive receiver that measures the **direction**
of the pings, combined with the drums the cameras map, selects the drum. Ranging is
never inferred from frequency or amplitude.

Target cost: **≈ $55–80** for the complete 4-channel receiver (vs. $500–2,000 for
commercial hydrophone arrays / USBL heads).

## Block diagram

Rendered: [img/acoustic_receiver.svg](img/acoustic_receiver.svg).

```mermaid
flowchart LR
  H[4 × PZT element<br/>Ø6-10 mm, potted<br/>12 mm baselines] --> P[preamp<br/>40 dB, low noise]
  P --> BP[MFB band-pass<br/>45 kHz, Q≈4, ×2]
  BP --> G[gain select<br/>×1 / ×10]
  G --> ADC[STM32G474<br/>4 ADCs simultaneous<br/>500 kS/s, 12 bit]
  ADC --> D[Goertzel 45 kHz<br/>onset + guard bands]
  D -->|capture window<br/>1 ms before + 2 ms after onset| USB[USB-CDC]
  ADC --> OOK[Goertzel 38 kHz<br/>on/off-key decoder]
  OOK -->|text lines| USB
  USB --> HD[hydrophone_driver<br/>deskew, float PCM]
  HD -->|/acoustics/pcm| AE[acoustic_estimator<br/>frequency, SNR, phase bearing, confidence]
  HD -->|/comms/modem_rx| CR[comms_receiver]
  AE -->|/acoustics/bearing, /acoustics/association| FSM[mission FSM: SELECT_DRUM]
```

## Components and prices

| Part | Choice | Approx. cost |
|---|---|---|
| Elements | 4 radially poled PZT tubes or discs, Ø 6–10 mm (resonance > 100 kHz → flat at 45 kHz); sensitivity ≈ −200 dB re 1 V/µPa | 4 × $3–5 |
| Potting | 2-part polyurethane (acoustically close to water), shielded twisted-pair cable | $15 |
| Preamp + filter | quad op-amp OPA1679 or MCP6024 (≥ 10 MHz GBW) ×2, 1 % resistors, C0G capacitors, analog switch for gain (TS5A3159), 2-layer PCB | $12–18 |
| Digitiser / detector | WeAct STM32G474 core board (5 × 12-bit ADC, 4 Msps each) | $10 |
| Alternative digitiser | STM32F411 BlackPill, one ADC scanning 4 channels (500 ns skew, corrected on the host) | $6 |
| **Total** | | **≈ $55–80** |

## Circuit concept (per channel, single 3.3 V supply, 1.65 V mid-rail bias)

1. **Preamp**: non-inverting, gain 101 (R_f = 100 kΩ, R_g = 1 kΩ), 1 MΩ bias resistor
   at the element, input high-pass ~1 kHz (removes thruster rumble), output
   centred at 1.65 V.
2. **Band-pass**: multiple-feedback, f₀ = 45 kHz, Q ≈ 4 (−3 dB 39.5–50.5 kHz,
   covers the ±1 kHz tolerance with a flat phase-matched region), gain 2:
   C₁ = C₂ = 1 nF (C0G), R₁ = 7.15 kΩ, R₂ = 28.0 kΩ, R₃ = 475 Ω (E96 values,
   from f₀ = (1/2πC)·√((R₁+R₃)/(R₁R₂R₃)), Q = πf₀CR₂, gain = R₂/2R₁).
3. **Gain select**: ×1 / ×10 under MCU control (analog switch in the feedback
   path): the signal is ~0.4 mV at 25 m and ~10 mV at 1 m at the element, so a
   fixed gain clips near the drum. The MCU lowers the gain when the last ping
   exceeded 70 % of full scale.
4. **ADC**: 500 kS/s per channel (11 samples per 45 kHz period; the acoustic
   estimator resamples to its own rate). Anti-alias: the band-pass + an RC at
   ~150 kHz.

Channel matching matters more than noise: the bearing uses **phase differences**
(12 mm baselines ≈ 0.36 λ, unambiguous below ~61 kHz), and a 1 % component
mismatch in a Q = 4 filter shifts phase by a few degrees. That offset is constant
and is calibrated away (`channel_phase_offsets_rad`, below).

## Signal processing

On the MCU (`firmware/hydrophone`, host-tested in `firmware/tests/test_host.c`):
* Goertzel power at 45 kHz on 256-sample blocks (0.5 ms) with guard bands at 40
  and 50 kHz; onset = 12 dB above an adaptive noise floor AND 6 dB above the
  guards for 2 blocks (rejects thruster noise, clicks, other teams' pingers).
* Capture window from 1 ms before to 2 ms after the onset on all 4 channels,
  sent as chunked frames; 0.5 s hold-off against reverberation.
* 38 kHz on/off-keyed text decoder for the flare-order link (below).

On the Jetson (`auv_autonomy/acoustics.py`, unchanged from v3.0 and unit-tested):
* frequency check (peak within 45 kHz ± 1.5 kHz) and SNR → *detected / not*;
* onset window only (the first cycles arrive before surface/floor echoes);
* phase differences between the reference element and the three orthogonal
  ones → 3-D direction; the **horizontal** bearing is used (pool multipath
  corrupts elevation), with a reported σ (confidence);
* `BearingAssociation`: bearings from several vehicle positions are matched to
  the mapped drums (posterior per drum, margin, ambiguity flag); the FSM selects
  the drum at p ≥ 0.8 with margin ≥ 0.35, else falls back to blue / nearest red.

ROS 2 interface: `hydrophone_driver` (auv_hardware) → `/acoustics/pcm`
(`auv_nav_msgs/HydrophoneFrame`) → `acoustic_estimator` → `/acoustics/bearing`
(frequency, SNR, direction, σ), `/acoustics/estimate`, `/acoustics/association`.
The simulator publishes the same `/acoustics/pcm` (4-channel synthesis with
multipath, interferers and dropouts), so the identical estimator runs in both.

## Flare-order link for tens of dollars

The rulebook lets the team transmit the order with its own equipment from the
starting zone. Instead of a $700+ acoustic modem: an ESP32 keys a 38 kHz carrier
(`firmware/topside_ook_tx/topside_ook_tx.ino`, H-bridge + potted 20–30 mm piezo
disc, ≈ $30–60), 50 bit/s, UART-like framing, repeating
`$SAUVC,ORDER,R-B-Y*55` five times. The hydrophone board decodes it
(`ook_rx.c`, tested with noise in `test_host.c`) and the line reaches
`comms_receiver` on `/comms/modem_rx`, which validates the checksum and the
permutation. 38 kHz stays outside the 45 kHz detector's guard bands.
Not validated in water: range and reverberation in the competition pool must be
tested (procedure below); lower the bit rate if bytes fail.

## Calibration

1. **Geometry**: measure element positions in `base_link` (±1 mm) →
   `config/acoustics.yaml hydrophone_positions`.
2. **Channel phase/gain**: at the pool edge (tethered calibration is allowed with
   the vehicle stationary), place the pinger 3–5 m away at a surveyed bearing,
   record 30 pings (`ros2 bag record /acoustics/pcm`), run
   `scripts/detect_pinger_wav.py` / the estimator offline and set
   `channel_phase_offsets_rad` so the mean bearing matches the surveyed one; repeat
   at three bearings (0°, ±60°) to check.
3. **Detection threshold**: with thrusters running at typical power and the pinger
   off, verify no detections in 5 minutes; with the pinger at 25 m, ≥ 95 % of pings
   detected.

## Pool test procedure

1. Bench (air): inject a 45 kHz burst from a signal generator through 10 kΩ into
   each channel; check onset, capture frames, deskew (`tests_autonomy/test_hardware.py`
   covers the host side).
2. Static in water: vehicle at 1 m depth, pinger at 5, 10, 20 m, bearings
   −90…+90° in 30° steps: report detection rate, bearing error (median/90 %).
3. Thruster noise: repeat at 50 % thrust.
4. Moving: run `SELECT_DRUM` with four drums on a mat and the pinger in one;
   count correct selections over ≥ 10 placements (the simulated equivalent is
   in docs/VALIDATION.md: acoustic interference / dropout stress runs).
5. Order link: transmit from the starting zone while the vehicle sits at the far
   end; count decoded frames per transmission (`/comms/status`).
