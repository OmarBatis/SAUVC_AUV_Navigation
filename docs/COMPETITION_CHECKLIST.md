# Competition-readiness checklist (SAUVC 2027, rulebook 2027.4.1)

Tick only what was done ON THE REAL VEHICLE (simulation results are listed in
VALIDATION.md and do not tick any box here). Current status of this repository:
software and simulation items are implemented; **no hardware item has been
verified** by the author.

## XYZ Octagon (v4.0) — measure and enter before the first pool test

- [ ] Thruster directions (8) checked one by one; thrust curve of the real thruster/ESC/battery
- [ ] Mass, buoyancy trim (slightly positive), centre of buoyancy above the centre of mass
- [ ] Camera intrinsics (front, down) and mounts measured; front tilt set (`front_tilt`)
- [ ] Down camera fitted (wide lens, ≥ 100° HFOV): whole drum rim visible 0.44 m above it
- [ ] Hydrophone positions and channel delay measured (`config/acoustics.yaml`)
- [ ] Pinger heard and the correct drum chosen in a pool test (`/acoustics/association`)
- [ ] Winch steps/mm and payout verified; hall sensor reads "held" with the ball, "free" without
- [ ] Magnet releases the ball within 0.5 s of power-off (spacer on the face); picks it up from 1 cm
- [ ] Ball: ferromagnetic, 3.5–4.5 cm, ≤ 200 g in air
- [ ] Green lamp decoded at the planned listening ranges (16 m, 9 m) in the venue water
- [ ] Lamp placement and operation allowed by the judges (rulebook §10.4 / §11)
- [ ] Headless runs pass on the team PC: `python3 scripts/headless_mission.py --seeds 1-20`
- [ ] Gazebo runs complete the attempt: `bash scripts/run_autonomy.sh seed:=<n>` for ≥ 10 seeds

## Rules and paperwork

- [ ] Video 40–45 s submitted before 23:59 20 Dec 2026 AoE: ≥ 20 s untethered, dive,
      straight, 180° clockwise turn, swim back; kill switch operated underwater and
      every thruster stopping at once
- [ ] Kill switch identical to the video one; bright colour; diver-operable; cuts
      thruster power in hardware
- [ ] Size ≤ 140 × 100 × 100 cm (target < 70 × 50 × 50 cm, +10) with everything that
      hangs over the vehicle; mass ≤ 52 kg (target < 42 kg, +10)
- [ ] Battery ≤ 24 V, no tether, shrouded propellers, no leaks, gas ≤ 6 bar, lasers ≤ class 2
- [ ] Top-side order transmitter fits the starting zone, ≤ 42 kg, single tether

## Vehicle

- [ ] Leak test (vacuum or 2 m for 30 min) of every housing; leak probes trip ESTOP
- [ ] Hub failsafe: USB unplugged → neutral < 0.3 s; kill switch → ESTOP + power cut
- [ ] Thruster directions and allocation verified (THRUSTERS.md step 2)
- [ ] Neutral buoyancy, slightly positive (surfaces when unpowered); level trim; CB above CG
- [ ] Battery endurance ≥ 2 × 15 min with margin; low-battery flag tested
- [ ] Claw drops and re-grasps the team ball (3.5–4.5 cm, ≤ 200 g) in a 60 × 30 cm drum

## Sensors and calibration

- [ ] Underwater camera calibration (front, down, up) loaded; mounts match cameras.yaml
- [ ] IMU heading drift measured (≤ 0.5°/min) and floor-line correction converging in the pool
- [ ] Depth zero and density; pool floor survey in robot.yaml (low-cost suite)
- [ ] Hydrophone geometry + phase calibration; bearing error at 10 m measured
- [ ] Colour model refitted on pool footage of all four flare colours and both drum colours
      (+ empty pool), checked on a second session with `scripts/check_colour_model.py`: 0 wrong
      (docs/CALIBRATION.md §4); `colour_model:=` set in the robot launch
- [ ] Colour check on pool footage: gate posts, blue square markers, green mat, payload ball

## Software on the vehicle

- [ ] `make -C firmware test`, `python3 -m unittest discover -s tests_autonomy` pass on the vehicle computer
- [ ] `robot.launch.py mode:=sensors`: every topic at its rate (INTERFACES.md)
- [ ] Detector retrained/checked on real pool images (gate ≥ 8 m, flares ≥ 3 m)
- [ ] CPU/GPU load and latencies on the Jetson recorded (`/perception/heartbeat`, `/planner/status`)
- [ ] Arena priors (autonomy.yaml) updated from the venue: square side/position, mat
      region, pool bounds, start position relative to the walls
- [ ] Qualification passed ≥ 5 times in a row in the practice pool
- [ ] Full attempt rehearsal: arm, start, order transmission after Navigation, abort,
      retry within 15 minutes

## Competition day

- [ ] Batteries charged, spare battery, spare props, O-ring grease, tools
- [ ] Two team members with life jackets at the poolside for set-up
- [ ] Laptop: `ros2 topic echo /mission/status`, abort service ready
- [ ] Order transmitter tested in the starting zone before the game
- [ ] Before each attempt, look at the arena from the deck: the gate's sideways offset from the
      starting zone (metres, + toward the qualification end) -> `arena_gate_hint_y` in
      `config/autonomy.yaml` (the vehicle then dashes straight at it); the side to sweep first if
      unsure -> `arena_gate_search_first_side`; the orange flare's distance from the starting-zone
      wall must stay inside `arena_orange_zone_x` (+1 m clearance to the search line)
