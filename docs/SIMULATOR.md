# Simulator: arena, randomization and realism model (v3.1)

**v4.0:** the simulator builds the XYZ Octagon (`urdf/auv_octagon.urdf.xacro`) in the SAUVC
2027 competition pool (`worlds/sauvc_2027.world` + generated `models/sauvc_pool_2027`),
renders the team's green lamp into the camera images (`sim_topside_light` + `water_effects`)
and simulates two hydrophones. A ROS-free logic check of the whole attempt:
`python3 scripts/headless_mission.py --seeds 1-20`. Details: docs/XYZ_OCTAGON_V4.md §2, §8.


`ros2 launch auv_bringup simulation.launch.py` (wrapper around
`auv_autonomy/launch/simulation.launch.py`). Gazebo Harmonic renders the user's
ORIGINAL pool model; the props, the start pose, the water, the light, the camera
and the IMU are generated per run from one integer `seed`.

## Arena (rulebook 2027.3.2 + Figure 5)

| Object | Placement per seed | Notes |
|---|---|---|
| Start | spawn at the surface in the 1.4 m starting zone, heading ±3° (`start_yaw_error_deg`) | hand placement error; the vehicle must submerge before leaving the zone |
| Gate 1.5 × 1.5 m | 11.75–12.95 m from the start wall, lateral ±5.5 m, yaw ±0.12 rad | line parallel to the pool side |
| Orange flare 1.5 m × Ø0.15 m | 4–8 m from the start wall, lateral ±6.5 m, ≥ 1.5 m from the gate | contact aborts |
| Task flares (R, Y, B) 0.8 m × Ø1.6 cm + golf ball | band between gate and mat, anywhere across the pool, ≥ 1.6 m apart, ≥ 2.2 m from the gate | golf balls are physical bodies |
| Mat 8 × 2 m + 4 drums Ø0.6 × 0.3 m | mat ~22 m from the start wall, lateral ±1.5 m, yaw ±0.06 rad; drums in shuffled slots (±0.25 m), 1 blue, pinger in a random red drum | pinger frequency 45 kHz ± 0.9 kHz per seed |
| Surfacing Square 2 × 2 m + 8 blue markers 0.3 m deep | 5.5–8.5 m from the start wall, 4.6–6.2 m to the side, ≥ 2.4 m from the orange flare | Figure 5: next to the qualification strip, beside the orange band |
| Flare order | cycles through all 6 permutations in batch runs | released to the vehicle only after the referee confirms Navigation |
| Stress: unknown obstacle | grey column (no detector class) on the gate → mat route | `extra_obstacle:=true` |

The original pool is 24.7 × 15.7 m and 1.4–1.6 m deep (real: 50 × 25 m, 2 m deep);
see RULES_COMPLIANCE.md interpretation 5.

## Water, light and camera (`water` argument; `underwater_optics.py`, `water_effects_node.py`)

Gazebo renders clear "air" images. A simulation-only node per camera turns each
render into what a camera in pool water would deliver, using the true camera pose
and a ray-cast range image (pool + props + live ball positions):

| Effect | Model | `pool` (nominal) per-seed range | `turbid` / `dim` |
|---|---|---|---|
| Absorption + scattering | I = J·E·e^(−K·depth)·e^(−β·d) + B·(1 − e^(−β·d)), per RGB channel | β red 0.15–0.32, green 0.04–0.09, blue 0.025–0.06 /m | turbid: β 0.20–0.60 /m all channels |
| Veiling light B | backscatter colour/level | 0.5–2 % (R), 4–9 % (G), 6–12 % (B) of a white surface | turbid: 12–20 % |
| Down-welling light | e^(−K·depth of the surface point), K = (0.7–1.0)·β | — | — |
| Light level / shadows / caustics | global level 0.75–1.25, 40 % of seeds a soft shadow band (25–50 %), floor caustics 0–10 % | | dim: level 0.30–0.45 |
| Surface | sky inside Snell's window (48.6°), total-internal-reflection veil outside | | |
| Forward scatter | range-weighted blur | 0.5–2 %/m | turbid 6–12 %/m |
| Particles, bubbles | marine snow 20–120 per frame; bubble bursts 0.01–0.06 /s (partial occlusion) | | turbid 200–450 particles |
| Auto-exposure | exposure time first (motion blur), then analog gain (noise) | target 14–22 % linear | |
| Motion blur | true camera rotation/translation over the exposure | | |
| White balance | 60 % of seeds camera AWB (limited gains, 75 %), 40 % fixed (cyan pool) | | |
| Sensor | shot + read noise, vignetting 8–28 %, defocus 0–0.6 px, 8-bit sRGB | | |

`water:=clear` restores the v3.0 behaviour (Gazebo render unchanged). The model
costs ~15–20 ms of CPU per 400 × 300 frame (one process per camera).

## IMU (`imu_model`; `ahrs_model.py`, `imu_error_model.py`)

`ahrs` (nominal): consumer AHRS without a usable magnetometer — heading drift
uniformly within ±0.35°/min per seed + random walk 0.02°/√s, tilt bias σ 0.4°,
noise. `poor`: ±1.5°/min. `perfect`: Gazebo's exact attitude (v3.0). The vehicle
removes the drift with the floor-line heading filter (LOCALIZATION.md).

## Sensor suites (`suite`)

`reference` (default): bottom-looking sonar ranges + scanning obstacle sonar (as
in v3.0). `low_cost`: neither — the floor plane comes from depth + the surveyed
pool profile and obstacles from cameras + priors (HARDWARE.md).

## Faults (stress tests; `scripts/run_missions.py --scenarios`)

camera frame drops / delay / outage, front-camera drops, acoustic interference
(in/out of band), missed pings, missed sonar scans, gripper fault (no re-grasp),
dim light, untextured floor, unknown obstacle, turbid water, poor IMU, low-cost
suite. Nodes that crash are restarted (respawn) except the planner (internal
fail-safe), the odometry and the referee.

## Reproducibility

The private scenario file `run_dir/scenario.json` stores the layout and the
`environment` entry (water, IMU, spawn yaw); `seed` reproduces both.
