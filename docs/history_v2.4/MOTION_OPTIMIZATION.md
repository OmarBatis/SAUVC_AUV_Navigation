# Motion update 2.1.0

The current cumulative update also includes
[localization recovery 2.2.0](LOCALIZATION_RECOVERY.md). This page describes
the earlier motion changes; current test totals are in AUTONOMY_VALIDATION.md.

This update addresses repeated pauses at the gate/drum and sideways travel
after gate crossing. It changes the advanced `auv_autonomy` package.

## Install into the working advanced project

Stop the previous launch. Extract `SAUVC_Motion_Optimization.zip` into the
folder containing `src` and `scripts`, replacing its files. This ZIP has no
extra enclosing folder. Existing detector weights and simulator assets are
required. Use the full project ZIP for a fresh extraction.

```bash
cd /home/oasb/SAUVC_AUV_Navigation/SAUVC_AUV_Navigation
bash scripts/build_autonomy.sh
bash scripts/run_autonomy.sh seed:=23
```

No new dependencies are needed for an already working advanced installation.
A fixed seed helps compare runs; omit it for random layouts. Do not start the
old mission/controller alongside this launch. For lower display load on WSL:

```bash
bash scripts/run_autonomy.sh seed:=23 rviz:=false show_window:=false
```

## Changes and reasons

| Cause | Change |
|---|---|
| Near-camera gate box loses PnP points and becomes a solid obstacle | Preserve the validated gate plane/opening through the crossing, with relative covariance and incremental drift; retain independent sonar checks |
| Exact alignment waypoint causes a stop before crossing | Commit directly to the exit within the validated entry corridor |
| Acoustic search deliberately slides sideways after gate | Clear the corridor first, then follow a fixed forward diagonal leg for bearing diversity |
| Path update selects an old point behind the vehicle | Project onto the remaining polyline, advance monotonically and check lookahead chords against inflated occupancy |
| Translation continues through a large heading change | Brake before turning; use surge/yaw for cruise and bounded sway for precision |
| Stored body velocity rotates with the turning hull | Rotate the ramp state into the current body frame to preserve residual world velocity |
| Drum center is occupied while the vehicle is still too deep | Approach an outside staging point while adjusting height, then fly above the rim at precision speed |
| Arrival claimed while moving through the drum center | Require fresh observations, low speed and 0.35 seconds of settled alignment |
| Fresh timestamps occasionally compare as slightly in the future | Allow 2 ms of clock/rounding tolerance; retain actual stale-data limits |
| One rejected KLT frame causes stop/start | Coast for at most 0.20 seconds using the last measured visual velocity, inflate covariance and reduce permitted speed |
| Excess callback work | Batch collision rollouts, throttle map integration and prioritize the active camera |
| Supplied red-drum mesh has a grey body and narrow red rim | Set explicit red/blue drum materials in the advanced generated world |

The detector still outputs Flare, Gate and Drum; OpenCV supplies colour.
No new detector training was performed. All three red drums have identical
colour, including the acoustic target. No hidden pinger identity enters
estimation/planning. `drum_materials:=false` restores the original mesh
appearance. The original pool/mesh files and original controller/FSM source
are preserved byte-for-byte.

## Motion defaults

Edit `src/auv_autonomy/config/autonomy.yaml`, then rebuild/relaunch.

| Setting | Default |
|---|---:|
| Planner request rate | 10 Hz |
| Cruise maximum | 0.35 m/s |
| Drum alignment / reverse maximum | 0.12 m/s |
| Forward acceleration | 0.20 m/s² |
| Braking acceleration | 0.25 m/s² |
| Path lookahead | 0.65 m |
| Cruise lateral candidate bound | 0.055 m/s |
| Drum precision sway bound | 0.065 m/s |
| Gate alignment sway bound | 0.09 m/s |
| Raw active camera timeout | 0.8 s |
| Active inference timeout | 1.8 s |
| Sonar timeout | 0.35 s |
| Localization/depth timeout | 0.4 s |

The minimum reactive flare avoidance distance remains 1.5 m from vehicle
center to flare axis. The live threshold increases with speed, latency and
object uncertainty. Global planning can reroute earlier. Stops for missing
measurements or no collision-free braking trajectory remain expected.

## Diagnose actual runtime pauses

With the simulator running, open another terminal in the same project:

```bash
bash scripts/diagnose_autonomy.sh --seconds 60
```

It prints state, guidance mode, reason, speed, camera age and callback compute
time, and saves a JSON capture under `runs/`. `/planner/status` includes
`reason`, `mission_note`, `pause_counts`, `camera_age_s`, `inference_age_s`,
`localization_mode`, `visible_red_drum_tracks`, `acoustic_position_valid` and
`planner_compute_ms`. `/control/status` reports desired/ramped commands and
depth error. `/planner/path` includes direct gate routes in RViz. The bag
recorder includes perception heartbeat and controller status.

An acoustic estimate without an unambiguous visual red drum is reported as
waiting for association; proximity alone does not claim acquisition.

## Validation scope

At release 2.1, 80 automated checks passed: 56 autonomy/core/callback checks and 24 detector
checks. Added regressions cover lost gate keypoints, stale routes, heading
hysteresis, bounded sway, vector braking, clock rounding, stale sonar, stalled
inference, down-camera requirements and bounded visual coasting.

`validation/motion_benchmarks.json` records nine synthetic closed-loop runs:
gate approach/crossing, drum approach/alignment, and post-gate acoustic baseline,
each with seeds 3, 7 and 11. They call the actual Python planner/controller
callbacks with generated sensor messages and a simple velocity-driven plant.
Near-camera gate PnP normals are deliberately removed within 1.1 m. All nine
completed with no sensor/route safety-pause samples under these inputs. This
does not mean zero pauses in Gazebo or the real pool.

The same report compares the local collision planner against the previous
source on 100 synthetic obstacle returns: median host compute time about
5.74 ms versus 14.11 ms in the latest run. This is a component microbenchmark, not a measured
Gazebo/robot FPS gain. Individual callback maxima and scheduling outliers are
recorded in the JSON; target-computer runtime diagnostics must
establish actual latency.

```bash
bash scripts/test_autonomy.sh
python scripts/benchmark_motion.py
python scripts/benchmark_autonomy.py
```

Native ROS/DDS, Gazebo rendering/physics, C++ OpenVINS and real-water tests were
not available here. Synthetic trials supply pose/target measurements; they do
not measure detector recall, acoustic association success, VO drift or full
randomized mission completion. No real-pool accuracy or competition readiness
is claimed.
