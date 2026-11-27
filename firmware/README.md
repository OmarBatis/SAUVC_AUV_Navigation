# Firmware (STM32 thruster hub, hydrophone board, top-side order transmitter)

| Folder | Target | Content |
|---|---|---|
| `common/` | any | `sauvc_protocol.c/h`: framing (0xA5 0x5A, type, length, payload, CRC-16/CCITT-FALSE), streaming decoder — byte-identical to `src/auv_hardware/auv_hardware/protocol.py` |
| `thruster_hub/` | STM32F411 "BlackPill" | `hub.c/h`: arming, link failsafe (250 ms), ESTOP latch (frame, kill switch, leak), saturation 1100–1900 µs, 2 µs/ms slew, status frame (state, flags incl. kill switch / leak / low battery / claw presence, battery, applied pulses); `hal.h` board abstraction; `main_blackpill.c` board glue (timers, USB-CDC, ADC, IWDG) |
| `hydrophone/` | STM32G474 (or F411) | `goertzel.c/h` (45 kHz detection with guard bands), `capture.c/h` (4-channel ring buffer, onset trigger, chunked capture frames), `ook_rx.c/h` (38 kHz on/off-keyed text link for the flare order), `main_g474.c` board glue |
| `topside_ook_tx/` | ESP32 (Arduino) | transmitter of `$SAUVC,ORDER,R-B-Y*hh` frames from the starting zone |
| `tests/test_host.c` | PC (gcc) | unit tests of all the logic above, including the shared protocol byte vector and an end-to-end OOK decode with noise |

```bash
make -C firmware test        # 25 checks, 0 failures (gcc, -Wall -Wextra -Werror)
```

**Compiled and tested here:** the portable logic (protocol, hub state machine,
Goertzel, capture, OOK decoder) on the host. **Not compiled here:** the board files
(`main_blackpill.c`, `main_g474.c`, the `.ino`) — they need an STM32CubeIDE project
(CubeMX-generated clock/peripheral init, USB-CDC middleware) or the Arduino-ESP32
core; they document the wiring and how the tested logic is called. Nothing has run
on a microcontroller.

Behaviour reference (Python, used by the loopback bridge and the tests):
`src/auv_hardware/auv_hardware/hub_model.py`.
