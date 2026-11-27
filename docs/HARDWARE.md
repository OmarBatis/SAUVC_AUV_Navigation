# Low-cost vehicle hardware (recommended architecture)

**v4.0 — XYZ Octagon:** 8 ESC outputs on the hub, ball winch (STEP TIM2 CH3 PB10, DIR PB2,
EN PB5, magnet MOSFET PB15 with a flyback diode, hall sensor PB14), 2-channel hydrophone
board, top-side green lamp (`firmware/topside_green_light`). Pin map in
`firmware/thruster_hub/main_blackpill.c`; overview in docs/XYZ_OCTAGON_V4.md.


Goal: the cheapest hardware that the software in this repository can actually use
to score in SAUVC 2027, with optional upgrades where a part buys a measurable
improvement. Prices are approximate street prices (USD, late 2026, single units,
before shipping/taxes) — check before ordering. Nothing here was built or tested
by the author of this repository: it is a design, consistent with the interfaces
the software expects (docs/INTERFACES.md, docs/SIM_TO_REAL.md).

## Computing: is "Jetson Nano + STM32 BlackPill / ESP32" right?

| Option | Verdict |
|---|---|
| **Jetson Nano (original, 4 GB)** | Usable only with care: it is end-of-life on JetPack 4.6 / Ubuntu 18.04, so ROS 2 Humble runs in a container (e.g. `dustynv/ros:humble` for L4T r32.7). Its 4 × Cortex-A57 struggle with this Python stack (VO + detector + planner): use the reduced camera profile (400 × 300, front 6 Hz / down 15 Hz — the profile every simulation in validation/ used) and a TensorRT-exported detector. Keep it if you already own it; measure CPU load on the bench first. |
| **Jetson Orin Nano 8 GB ("Super" dev kit)** — recommended main computer | JetPack 6 / Ubuntu 22.04 → native ROS 2 Humble; 6 × Cortex-A78AE ≈ 5–7× the Nano's CPU and a much faster GPU for YOLO. The single biggest risk-reducer for ~$250. |
| **STM32F411 "BlackPill"** — recommended low-level hub | Hardware timers give 8+ jitter-free PWM outputs at 1 µs resolution, deterministic 1 kHz safety loop, independent watchdog, USB-CDC. Runs `firmware/thruster_hub`. |
| ESP32 as low-level hub | Works (LEDC PWM) but its ADC is non-linear, Wi-Fi/BT is useless underwater and real-time behaviour under FreeRTOS + Wi-Fi is less predictable. Use it top-side (comms transmitter) rather than as the thruster hub. |
| **STM32G474** for the hydrophones | 5 independent 12-bit ADCs at up to 4 Msps sample 4 channels **simultaneously** (no inter-channel skew); a WeAct core board costs ~$10. An F411 also works (one ADC scanning 4 channels, skew corrected on the host: `hydrophone_link.deskew`). |

Split of work: Jetson = cameras, detector, colour, VO + heading, mapping, acoustic
bearing, mission FSM, planner, controller, thruster allocation (`auv_hardware`);
STM32 hub = ESC pulses, arming/failsafe/e-stop, kill-switch + leak + battery
sensing, pressure sensor; STM32 hydrophone board = synchronous capture + 45 kHz
detection.

## Bill of materials

Suite **low_cost** (what the software needs; `suite:=low_cost` in simulation) and
optional upgrades. "Required" = needed to attempt every task.

| Component | Purpose | Approx. cost | Interface | Required / optional | Low-cost alternative |
|---|---|---|---|---|---|
| Jetson Orin Nano 8 GB dev kit (+ 128 GB NVMe) | ROS 2, YOLO, VO, planning | $250 + $25 | — | required (one computer) | existing Jetson Nano 4 GB (container, reduced rates) |
| STM32F411 BlackPill (WeAct) | thruster/sensor hub (`firmware/thruster_hub`) | $6 | USB-CDC to the Jetson; 6 × PWM; I²C; GPIO | required | Arduino Nano/Pro Mini (8 PWM via timers, no USB-CDC speed) |
| Front camera: USB UVC 1080p low-light module (Sony IMX291/IMX323 class) | gate, flares, drums, square template | $45 | USB 2.0 (UVC → `v4l2_camera`) | required | Logitech C270 class webcam ($20, poor low light) |
| Down camera: same module (wide lens ~100–110°) | VO, floor heading, drums from above, claw view | $45 | USB 2.0 | required | Arducam IMX219 CSI ($25, needs a GStreamer → ROS bridge) |
| Up camera: USB module | Surfacing-Square marker fix (+20 bonus only) | $35 | USB 2.0 | optional | none (the vehicle surfaces normally) |
| Back camera | reversing view | $35 | USB 2.0 | optional | omit (the planner never reverses blind: sonar/priors) |
| Camera housings (acrylic tube + end caps, or one shared hull with flat ports) | waterproofing | $40–120 | — | required | DIY PVC + acrylic window, epoxy |
| IMU / AHRS: BNO085 (game rotation vector) | attitude, yaw rate | $20 | I²C/UART to the Jetson (ROS driver) | required | BNO055 ($25; worse yaw drift), MPU-9250 + own filter |
| Pressure sensor: MS5837-30BA (Bar30 class) | depth | $25 bare / $85 Blue Robotics Bar30 | I²C to the STM32 hub (SENSORS frame) | required | MS5803-14BA, MPX5700 + potting (worse) |
| Hydrophones: 4 × PZT ceramic tubes/discs Ø ≤ 10 mm, potted in polyurethane | 45 kHz pinger bearing | 4 × $4 + $15 potting | analog | required for the 50-point drum | DIY from 15 mm piezo buzzer discs ($0.5 each; lower sensitivity) |
| Hydrophone front end: 4 × (preamp 40 dB + MFB band-pass 45 kHz) on one PCB | gain, filtering | $15 (OPA1679/MCP6024 + passives + PCB) | analog → ADC | required | perfboard build |
| STM32G474 core board (WeAct) | 4-channel synchronous capture, Goertzel detection (`firmware/hydrophone`) | $10 | USB-CDC (2 Mbaud) | required | BlackPill F411 with scanned ADC (skew corrected) |
| Thrusters ×6 | 4 vectored horizontal + 2 vertical | $35–80 each (APISQUEEN U2-class, 2–3 kgf) → $210–480 | ESC | required | Blue Robotics T200 ($200 each, best documented); DIY 2212 outrunner + printed nozzle ($20 each) |
| ESCs ×6, bidirectional ("3D") | motor drive | $12 each (AM32/BLHeli_S 30 A) → $72 | PWM 1100–1900 µs from the hub | required | Blue Robotics Basic ESC ($40 each) |
| Battery: 4S Li-ion 18650 pack 4S4P (14.4 V, ~12 Ah) with BMS | power ≤ 24 V (16.8 V max) | $70–100 | XT60 | required | 4S LiPo 10 Ah ($120) |
| Power distribution: 5 V/5 A + 12 V/5 A DC-DC buck modules, fuses, XT60/XT90 | electronics rails | $30 | — | required | — |
| Kill switch: high-current magnetic switch or push-pull plunger cutting the thruster bus (+ sense line to the hub) | rule: turns off propulsion, diver-operable, bright colour | $20–60 (+ $15 contactor/MOSFET board) | power + GPIO | required | waterproof toggle with a large bright paddle |
| Leak sensors: 2 probes + transistor stage | leak → ESTOP | $5 | GPIO to the hub | required | Blue Robotics SOS sensor ($30) |
| Claw: 2 × waterproofed servos (lift + fingers) + 3D-printed cage + microswitch | ball drop / pick-up | $40 | PWM from the hub (SERVO frame) | required for acquisition/reacquisition | one servo + gravity-release cup (drop only, no 60-point pick-up) |
| Flare-order link (top-side) | communicate R-B-Y after Navigation | $30–60 (ESP32 + driver + transducer) | acoustic, received by the hydrophone board | required for the +60 order bonus | commercial acoustic modem ($700–2000) |
| Hull, frame, penetrators, O-rings | — | $150–300 | — | required | PVC + aluminium frame |
| **Total, low_cost suite** | | **≈ $1,250–1,800** (with Orin Nano; ≈ $1,000–1,550 reusing a Jetson Nano) | | | |

Optional upgrades (the software supports them; none is required by the rules):

| Component | What it improves | Cost | Note |
|---|---|---|---|
| Blue Robotics Ping2 altimeter | floor plane / VO scale without a pool survey, drum heights | ~$350 | publish `/sensors/bottom_points` (rays at known angles) |
| Scanning obstacle sonar (Ping360 class) | walls, thin flares and unknown obstacles (divers) at any visibility | ~$2,750 | **not recommended by default** — research-grade price; the low-cost suite avoids obstacles from cameras + priors (`require_obstacle_sonar: false`) |
| Commercial acoustic modem pair | flare-order link range/robustness | $700–2,000 | the DIY 35 kHz OOK link is sufficient in one pool |

## Mass and size budget (bonus targets)

Hull 60 × 40 × 30 cm (inside the 70 × 50 × 50 cm bonus box, +10) and < 42 kg
(+10): electronics ~2 kg, battery ~1 kg, 6 small thrusters ~1.5 kg, frame/hull
~6–10 kg, ballast to neutral buoyancy. Keep the centre of buoyancy ≥ 2 cm above
the centre of gravity: roll is passive with two centre-line vertical thrusters.

## Wiring

Rendered: [img/hardware_wiring.svg](img/hardware_wiring.svg).

```mermaid
flowchart LR
  BAT[4S battery 14.4 V<br/>BMS + main fuse 40 A] --> KS[kill switch<br/>+ contactor]
  KS -->|thruster bus| ESC[6 × bidirectional ESC] --> THR[6 × thrusters<br/>4 vectored + 2 vertical]
  BAT --> DC12[DC-DC 12 V 5 A] --> JET[Jetson Orin Nano]
  BAT --> DC5[DC-DC 5 V 5 A] --> SERVO[claw servos]
  JET -->|USB| CAM[front / down / up cameras]
  JET -->|USB-CDC| HUB[STM32F411 hub]
  JET -->|USB-CDC 2 Mbaud| HYB[STM32G474 hydrophone board]
  JET -->|I2C or UART| IMU[BNO085 AHRS]
  HUB -->|6 × PWM 1100-1900 µs| ESC
  HUB -->|2 × PWM| SERVO
  HUB -->|I2C| PRS[MS5837 pressure]
  KS -->|sense line| HUB
  LEAK[leak probes] --> HUB
  BAT -->|divider 100k/10k| HUB
  H4[4 × piezo hydrophones] --> AFE[4 × preamp + 45 kHz band-pass] --> HYB
  SW[claw presence switch] --> HUB
```

* The kill switch opens the **thruster power** in hardware (rulebook: it turns off
  propulsion) and its sense line tells the hub, which latches ESTOP and reports it
  (`/hardware/status`, `/mission/estop`) so the software stops and holds the claw.
* ESC signal grounds are tied to the hub ground at one point; the thruster bus has
  its own return to the battery (star point at the fuse block).
* The hub's watchdog and link timeout make a crashed computer or a pulled USB cable
  return every ESC to neutral within 250 ms.
