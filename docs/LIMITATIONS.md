# Known limitations

v4.0 (XYZ Octagon, SAUVC 2027 pool)
* The v4.0 Gazebo build and launch were not executed in the development environment (no
  ROS / Gazebo there); the C++ change in `auv_gz_plugins/src/CagingGripper.cc` (magnetic
  mode without finger joints) is uncompiled. Host tests, structural checks and the
  headless mission runs are what was executed (docs/VALIDATION.md).
* `scripts/headless_mission.py` synthesizes perception from the scenario truth (no images,
  no detector, no VO): it validates the task LOGIC and the acoustics / lamp chains, not
  vision or vehicle dynamics. Its rope is rigid (no pendulum) and its referee is simplified.
* Octagon mass, inertia, buoyancy trim, thrust curve, camera intrinsics and every sensor
  mount are placeholders; the down camera and the hydrophone positions are proposals (the
  CAD has neither). The rack-and-pinion servo jaws of the CAD are not used.
* The magnet's capture envelope (1.5 cm gap, 3 cm lateral) and release behaviour are
  assumptions: measure them with the real electromagnet and ball (residual magnetism!).
* The lamp's reception range comes from the simulated optics (decoded at ≤ 20 m); the real
  range depends on the LED, the housing, the water and the camera exposure: measure it.
* The venue's lateral positions are read from a not-to-scale drawing (Figure 5): survey
  the starting zone, gate line, mat and square on site and regenerate the priors.


Simulation and validation
* All results come from Gazebo Harmonic in this development environment: a
  RoboStack (conda) build of ROS 2 Humble, gz-sim 8.10, software rendering
  (llvmpipe) at about 0.3× real time, the CI camera profile (400 × 300, reduced
  rates) and the pure-Python Gazebo bridge. `ros_gz_bridge` could not be built
  here, so the default `bridge:=ros_gz` path, the 800 × 600 camera profile and
  real-time execution were not exercised (docs/VALIDATION.md).
* Water is a post-processing model on Gazebo renders (v3.1, docs/SIMULATOR.md):
  per-channel attenuation and veiling light from a ray-cast range image, down-welling
  light, caustics, shadows, forward scatter, particles, bubbles, exposure, white
  balance, noise, motion blur. It is not a radiative-transfer simulation: no
  surface waves or glint, no real reflections from the surface, approximate
  geometry of meshes (thin halos at object edges), the pool's albedo comes from the
  original textures. Its parameter ranges are judgement calls for a clean outdoor
  pool, not measurements of the SAUVC pool.
* The Gazebo vehicle is moved kinematically by a velocity plugin (with the
  controller's acceleration limits); thruster dynamics, saturation and drag are
  only in `auv_hardware`, which runs in loopback against a firmware model.
* Divers (present in the real pool during games) are not simulated.
* The pool is the ORIGINAL 25 × 16 m model, 1.0–1.6 m deep, not the 50 × 25 m
  competition pool; distances that matter for the tasks follow the rulebook but
  the arena is compressed.
* Sensor models are analytical: obstacle sonar (beam-width ray model, no
  reverberation or floor clutter), bottom ranges (rays), hydrophone PCM
  (direct path + image-source floor/surface reflections, white noise,
  interferers). Real transducers and electronics are not modelled.
* Ball, gripper and drum physics come from the DART contact solver with a
  grasp constraint added after physical caging; real-world friction, wet
  surfaces and compliant fingers will behave differently.
* The simulated claw stage needs end stops outside its commanded travel: in DART a
  joint driven at its speed limit coasts into the end stop and stays locked there
  (mission run int24; fixed in the model, docs/CHANGES.md). A real linear actuator has
  its own failure modes (stall current, end-switch faults) that are not simulated.
* A jammed claw (stage not retracting) is lifted over the drum rim and backed off the
  drum, but the later states do not adapt their depths to the extended claw: with the
  stage stuck near 0.40 m the claw hangs 0.63 m below the hull and can reach the pool
  floor at cruise depth (floor-contact penalty possible). If the rim cannot be cleared
  without surfacing, the vehicle holds over the drum. Tested in unit tests only (with
  the fixed model no stall happened in simulation).

Perception
* The detector is the converted 3-shape model from `best_4.pt`; its accuracy on real images
  was never measured (no labelled real dataset). On labelled simulator views it rarely boxes
  blue objects in water (blue drum ~1 %, blue flare 17 % of visible views in pool water; 80 %
  in the bare render) and finds thin flares mostly within 4 m (docs/VALIDATION.md §4.4). The
  real fix is a detector fine-tuned on underwater footage and water-degraded renders.
* Colour after YOLO (`water_contrast`, v3.1.2): on 8776 held-out simulator boxes 0.08 % got a
  wrong colour (7: four in turbid water at 2.4–4 m, three orange ↔ red/yellow mix-ups at
  3–5 m) and 15.8 % "unknown" (mostly beyond 6 m or in turbid water). It is NOT zero, and the
  shipped model is fitted on SIMULATOR paint and water: refit and check it on real pool footage
  (docs/CALIBRATION.md §4) before trusting it. A box on something that is not a task object can
  still get its paint colour (6 of 228, e.g. a gate post seen up close). Mitigations downstream:
  2-frame colour confirmation, the flare size gate (orange ↔ task flares), 3-hit map tracks,
  task flares only beyond the gate, the golf-ball + rod-colour check.
* Monocular ranges are reliable only where the floor-plane model holds; strongly
  sloped or cluttered floors increase errors.
* Without a scanning sonar, a gate or orange flare not seen for 30 s is no longer an obstacle. On
  the way back to the Surfacing Square the vehicle touched a gate post in mission run int21 (odometry
  drift 0.9 m since the gate was mapped; −2 points). Keeping such props as growing obstacles caused
  worse failures (vehicle trapped, gate closed) and is disabled (docs/CHANGES.md).
* The white golf ball is not always separable from a bright background: in mission run
  int21 no golf ball was detected on the blue flare from 0.95 m for 25 s (approach from
  the pool-centre side; the same ball was detected from the other side in int20). Without
  a sighting the flare is skipped without contact (the vehicle never bumps a flare blind).
* Golf balls span a few pixels: their size-based range is biased (≈ +17 % at
  1.3 m in a rendered approach), so they are associated by bearing only; whether
  a golf ball has fallen is decided from its absence in frames where it should be
  visible. A ball that was never detected on its flare top leaves the result
  `unverified` (not claimed), even if the stroke knocked it off.
* Surfacing-Square markers are separated from the pool paint by saturation in
  the simulator; in a real pool the marker colour must be calibrated against the
  walls and lane lines (docs/CALIBRATION.md). In the shallow end the up camera
  sees no marker from below the square centre; the alignment depends on a
  marker fix under a mid-side marker followed by ≤ 1.6 m of odometry.

Localization
* Local VO with landmark re-anchoring, no loop closure: absolute error grows with
  distance travelled (≈ 0.2–0.5 m RMSE over a 10-minute simulated attempt), and
  faster over the uniform green mat. A DVL or an external acoustic positioning
  system would remove most of this.
* The VO covariance is a distance-proportional bound (1.5 % scale, 0.010 rad/m
  heading): in clean simulated conditions it is several times larger than the
  actual error (mean NEES ≪ 2), which makes the vehicle slow and wall priors wide
  late in a run; on strongly periodic tiles the estimator can alias and the bound
  is then too small (docs/VALIDATION.md, VO bench). The covariance does not
  adapt to the scene.
* Over the uniform green mat the only image texture can be moving light (the
  simulated caustics drift at 0.04–0.1 m/s; real caustics also move) and the drum
  walls/rims, which are much closer to the camera than the floor plane the VO
  projects onto. In mission run int20 (seed 1) the VO error grew from 0.58 m to
  1.45 m in 16 s while the vehicle manoeuvred over the mat next to a drum (a
  persistent ≈ 0.07 m/s bias, present even while the vehicle was nearly still),
  and the reported σ (0.75 m) was then about half the actual error. Not fixed in
  v3.1. Candidate fixes: drums as local landmarks (they are ranged to ~1 cm from
  above), masking drum discs in the VO, a texture-dependent covariance, a DVL.
* OpenVINS integration was not built or run.

Mission
* The flare search covers a 2 × 4 viewpoint grid of the configured flare band;
  flares outside the band are only found if seen during other legs, and flares
  short of the gate plane are never taken as task flares
  (`arena_task_flares_beyond_gate`).
* The arena prior (gate line, flare band, target zone, square region) must be
  measured on site; wrong priors slow searches (objects are always confirmed by
  perception before use).
* Time management uses a constant transit speed estimate; strong currents or
  long holds can make the reserve insufficient.

Hardware
* v3.1 adds the thruster chain (allocation, velocity control, STM32 bridge and
  firmware logic), the claw servo driver, the hydrophone board driver/firmware and a
  low-cost order link. They are tested on the host only (unit tests, firmware host
  tests, ROS loopback against the firmware model). No microcontroller, ESC,
  thruster, servo, hydrophone or transducer was run; the board files are not
  compiled here; the BOM prices are estimates.
* Camera and AHRS drivers are third-party (`v4l2_camera`, the team's BNO085
  driver); the scanning sonar / altimeter options have no driver here.
* The calibration in docs/CALIBRATION.md has not been done for any real vehicle.

Low-cost suite
* Without a scanning sonar, unmapped obstacles (no detector class, e.g. a diver's
  legs or a stray object) are only avoided if a camera classifies them; walls come
  from priors inflated by the localization uncertainty.
* The floor model from depth + survey does not see drums or the mat thickness
  under the vehicle; its error enters the VO scale.
* The floor-line heading correction assumes pool-aligned lane stripes or tile
  joints; it is disabled automatically over the mat and must be disabled for a
  pool without such lines (the AHRS drift then accumulates).

Detector under water (v3.1 finding)
* With the simulated pool water the supplied detector finds the gate only up to
  ~7 m (12 m in clear renders) and sometimes not at all at the 1.6 m standoff; in
  the turbid profile it does not find it even at 3 m (docs/VALIDATION.md §4.3); with the
  v3.1 hue votes the orange flare's colour read red (v3.1.2: 0.2 % of its boxes, §4.4).
  Mitigations are geometric (size gate, gate
  normal from the pool axis, crossing on a well-mapped gate) — the real fix is to
  retrain the detector on underwater footage and water-augmented renders.
