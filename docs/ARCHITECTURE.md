# Architecture (v3.1)

Two independent modes share the original pool model:

* **Original simulator** (`ros2 launch auv_planar_sim simulation.launch.py` + the
  original `auv_manager` FSM in a second terminal) — untouched.
* **Advanced stack** (`ros2 launch auv_bringup simulation.launch.py`, or
  `robot.launch.py` on the vehicle) — exactly ONE mission coordinator
  (`autonomy_planner`, which owns the mission FSM) and ONE motion controller
  (`autonomy_controller`); on the vehicle the motion command continues through
  `auv_hardware` (allocation → STM32 hub → ESCs).

## Pipeline (prompt §3 order)

| Stage | Nodes / modules | Output |
|---|---|---|
| Sensors | cameras ×4, AHRS, pressure, hydrophones, claw feedback, (optional) sonars; in simulation Gazebo → `water_effects`, `imu_error_model`, `simulated_sensors` | images, `/imu/data`, `/depth_sensor`, `/acoustics/pcm`, ... |
| Preprocessing | linear-RGB decoding for the water-relative colour step (detector, task perception), grey-world colour constancy (gate-post keypoints, `hue_ranges`), deskew of hydrophone channels, IMU slerp to image time, claw masks | — |
| Perception | `three_camera_detector` (3 shapes + colour + temporal colour tracks), `task_perception` (balls, overhead drums, mat, square markers), `acoustic_estimator` | `/perception/detections/*`, `/perception/balls`, `/acoustics/bearing` |
| VO / localization | `visual_estimator` (plane-assisted VO, keyframe recovery, floor-line heading, landmark anchors), `floor_plane_prior` (low-cost suite) | `/localization/odom` (+ covariance, status) |
| Object position estimation | `metric_localizer` (floor contact / known width / known height / gate PnP, flare size gate) | `/perception/relative_targets` |
| Mapping | `metric_localizer` tracks (merge, covariance intersection, tentative/confirmed), planner occupancy grid | `/perception/tracked_targets`, `/mapping/occupancy`, RViz markers |
| Mission FSM | `mission_fsm.py` inside `autonomy_planner` | intents (goal, yaw, depth, permissions, camera) |
| Path planning | A* on the occupancy grid + lookahead (`planner_node.py`, `planning.py`) | waypoints |
| Obstacle avoidance | braking-trajectory collision check over latency, semantic permissions | `/cmd_vel`, `/cmd_depth` |
| Motion controller | `autonomy_controller` (ramps, depth loop, e-stop, descent limits) | `/cmd_vel_ramped` |
| Thruster control | `thruster_manager` → `stm32_bridge` → STM32 hub → ESCs (vehicle); Gazebo VelocityControl (simulation) | pulses |

## Processing pipeline

Rendered copy: [img/pipeline.svg](img/pipeline.svg).

```mermaid
flowchart LR
  subgraph Sensors["Sensors (Gazebo or vehicle drivers)"]
    CAMF[front camera]:::s
    CAMD[down camera]:::s
    CAMB[back camera]:::s
    CAMU[up camera]:::s
    IMU[IMU]:::s
    DEP[depth / pressure]:::s
    BOT[bottom ranges]:::s
    SON[obstacle sonar]:::s
    HYD[4 hydrophones]:::s
    JNT[claw joints + palm switch]:::s
    MOD[acoustic modem]:::s
  end
  DET[three_camera_detector<br/>3 shapes + OpenCV colour]
  LOC[metric_localizer<br/>ranging, gate geometry, tracks]
  VO[visual_estimator<br/>plane-assisted VO]
  TP[task_perception<br/>balls, overhead drums, mat, square]
  AC[acoustic_estimator<br/>bearing + drum association]
  CR[comms_receiver]
  MAN[manipulator_supervisor]
  PL[autonomy_planner<br/>mission FSM + omni planner]
  CT[autonomy_controller]
  CAMF & CAMB & CAMD --> DET --> LOC
  CAMD & IMU & BOT & DEP --> VO -->|odom| LOC & PL & AC & CT
  SON --> LOC & PL
  CAMD & CAMF & CAMU & BOT & IMU --> TP --> LOC & PL & MAN
  HYD --> AC --> PL
  MOD --> CR --> PL
  JNT --> MAN --> PL
  LOC -->|tracks| PL & AC
  PL -->|/cmd_vel, /cmd_depth| CT -->|/cmd_vel_ramped| THR[thrusters / VelocityControl]
  PL -->|/manipulator/goal| MAN -->|/claw/*_cmd| CLAW[claw actuators]
  classDef s fill:#eef,stroke:#88a
```

Simulation-only processes (never launched on hardware): `simulated_sensors`
(depth, bottom ranges, obstacle sonar, hydrophone PCM from truth), `water_effects`
(one per camera: water optics, exposure, white balance, noise, blur, bubbles),
`imu_error_model` (AHRS heading drift, tilt bias), `sim_topside_modem` (the team's
top-side modem), `evaluate_autonomy` (referee/evaluator) and the optional
`sensor_fault_injector`.

## ROS 2 nodes and main topics

Rendered: [img/node_graph.svg](img/node_graph.svg).

```mermaid
flowchart LR
  subgraph SIM["simulation only"]
    GZ[gazebo + gz_py_bridge] -->|image_render| WE[water_effects ×4]
    GZ -->|/imu/data_sim| IE[imu_error_model]
    GZ -->|/ground_truth| SS[simulated_sensors]
    REF[evaluate_autonomy]
    TOP[sim_topside_modem]
  end
  subgraph HW["vehicle only (auv_hardware)"]
    HUB[stm32_bridge]
    HYD[hydrophone_driver]
    CLAWD[claw_servo_driver]
    TM[thruster_manager]
  end
  WE -->|/X_camera/image_raw| DET[three_camera_detector]
  WE --> TP[task_perception]
  WE --> VO[visual_estimator]
  WE --> LOC[metric_localizer]
  IE -->|/imu/data| VO
  SS -->|/depth_sensor, /sensors/*| VO
  SS -->|/acoustics/pcm| AC[acoustic_estimator]
  HUB -->|/depth_sensor, /claw/presence, /mission/estop| VO
  HYD -->|/acoustics/pcm| AC
  HYD -->|/comms/modem_rx| CR[comms_receiver]
  TOP -->|/comms/modem_rx| CR
  DET -->|/perception/detections/*| LOC
  VO -->|/localization/odom| LOC & PL & AC & CT
  LOC -->|/perception/tracked_targets| PL[autonomy_planner + mission FSM]
  TP -->|/perception/balls, /perception/mat, /perception/surfacing_square| PL
  AC -->|/acoustics/association| PL
  CR -->|/mission/flare_order| PL
  PL -->|/manipulator/goal| MAN[manipulator_supervisor] -->|/claw/*_cmd| CLAWD
  PL -->|/cmd_vel, /cmd_depth| CT[autonomy_controller]
  CT -->|/cmd_vel_ramped| TM -->|/thrusters/pulses| HUB
  CT -->|/cmd_vel_ramped| GZ
```

Services: `/mission/start|stop|abort|reset` (planner), `/localization/reset` (VO),
`/hardware/arm` (bridge). Full list: INTERFACES.md. Truth (`/ground_truth`, `/sim/*`, the scenario
file) reaches only these; `scripts/check_autonomy.py` and the contract tests
enforce it.

Gazebo systems (`src/auv_gz_plugins`): `sauvc::HydrodynamicBody` (buoyancy +
drag for balls), `sauvc::CagingGripper` (grasp constraint only after physical
caging), `sauvc::WorldMonitor` (contacts/object poses for the referee, rate-limited
`/clock`), `sauvc::JointStateRate` (50 Hz joint states).

## Mission state machine

Rendered copy: [img/mission_fsm.svg](img/mission_fsm.svg).

Every state has entry conditions, completion evidence, a timeout, a bounded
retry count and an explicit failure transition (`auv_autonomy/mission_fsm.py`,
`SPECS` and `MAX_RETRIES`). Reaching a waypoint never counts as a deployment,
grasp or flare result.

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> PREPARE: start
  PREPARE --> DIVE: VO tracking, depth, claw holds ball
  DIVE --> SEARCH_GATE: depth reached 1 s (submerged in start zone)
  SEARCH_GATE --> ALIGN_GATE: gate geometry validated (PnP / sonar posts; normal within 15 deg of the pool axis)
  ALIGN_GATE --> CROSS_GATE: on axis, depth, fresh gate fix (or 6 s at the standoff on a gate mapped >= 6 times)
  CROSS_GATE --> SELECT_DRUM: rear of hull 0.25 m past plane
  CROSS_GATE --> ALIGN_GATE: timeout (retry 2)
  SELECT_DRUM --> APPROACH_DRUM: association p>=0.8, margin>=0.35, unambiguous
  SELECT_DRUM --> APPROACH_DRUM: timeout fallback (blue, else nearest red)
  APPROACH_DRUM --> ALIGN_DROP: tool over drum estimate
  ALIGN_DROP --> DEPLOY_BALL: overhead rim fit, error<4.5 cm, settled 1 s
  ALIGN_DROP --> APPROACH_DRUM: timeout (retry 2)
  DEPLOY_BALL --> CONFIRM_DROP: fingers open AND palm switch empty
  DEPLOY_BALL --> RECOVER_CLAW: stalled (stow, then retry) / ball stuck after 3 cycles
  CONFIRM_DROP --> RETRACT_AFTER_DROP: ball seen inside drum (3x) or 12 s
  RETRACT_AFTER_DROP --> LEAVE_ZONE: deposit confirmed
  RETRACT_AFTER_DROP --> FLARES: not confirmed
  LEAVE_ZONE --> RETURN_TO_DRUM: inflated footprint outside mat + no green, 5 ticks
  LEAVE_ZONE --> FLARES: exit not confirmed after 1 restart
  RETURN_TO_DRUM --> ALIGN_GRASP: drum re-acquired by down camera
  ALIGN_GRASP --> GRASP: tool over ball <2 cm, settled
  ALIGN_GRASP --> FLARES: ball against wall (uncageable)
  GRASP --> VERIFY_POSSESSION: sink, lower, close, then fingers closed AND ball present
  GRASP --> ALIGN_GRASP: partial / empty cage (retry 3)
  VERIFY_POSSESSION --> FLARES: presence held (+ visual)
  RECOVER_CLAW --> ALIGN_DROP: stowed after an obstructed drop, ball held (retry 3)
  RECOVER_CLAW --> FLARES: stowed / jammed claw risen over the rim and backed off the drum
  FLARES --> FLARE_SEARCH: next flare in communicated order
  FLARE_SEARCH --> FLARE_APPROACH: flare located beyond the gate plane (track, or the mapped rod under its golf ball)
  FLARE_SEARCH --> FLARES: not found in 240 s (skipped)
  FLARE_APPROACH --> FLARE_BUMP: at standoff, aligned, golf ball seen on top (2 frames)
  FLARE_APPROACH --> FLARES: golf ball never seen in 8 s (skipped, no contact)
  FLARE_BUMP --> FLARE_CONFIRM: axis + 2 sigma passed / stall on rod / ball gone in view with the hull at the rod / 25 s
  FLARE_CONFIRM --> FLARE_RETREAT: unseen on the flare bearing 2 s while viewable (completed only if seen before AND the hull reached the rod)
  FLARE_CONFIRM --> FLARE_APPROACH: ball still on top or on the flare bearing: re-locate, bump again (retry 2)
  FLARE_RETREAT --> FLARES
  FLARES --> GOTO_SQUARE: all flares done
  GOTO_SQUARE --> ALIGN_SQUARE: front-camera template fit near the prior
  ALIGN_SQUARE --> ASCEND_SQUARE: up-camera marker fix, then centre within 1.6 m odometry
  ASCEND_SQUARE --> FINISHED: surfaced
  GOTO_SQUARE --> SURFACE: timeout / time management
  ALIGN_SQUARE --> SURFACE: timeout
  SURFACE --> FINISHED: surfaced at a point clear of the frame (in place if not reached in 30 s, side-steps if blocked)
  note right of FLARES: any state -> GOTO_SQUARE / SURFACE by time management
  note right of VERIFY_POSSESSION: carrying -> RECOVER_LOST_BALL if the palm switch loses the ball
```

Qualification profile: `PREPARE → DIVE → Q_SEARCH_GATE → Q_ALIGN → Q_CROSS_1 →
Q_UTURN → Q_REALIGN → Q_CROSS_2 → Q_DONE` (holds submerged; never surfaces).
Navigation-demo profile: the same routing with `DEMO_DRUM_STANDOFF` and no
physical task actions or claims.

Global events: `/mission/estop` → `ESTOP` (thrust and claw commands held);
`/mission/abort` → `ABORT` (surface) or `ABORT_HOLD` (qualification);
`/mission/stop` → `IDLE`; `/mission/reset` → fresh attempt.

## Motion planning and control

* Omnidirectional: surge, sway, heave and yaw are commanded together; the
  vehicle translates sideways instead of stop-turn-surge.
* Footprint: hull rectangle 0.60 × 0.40 m + 0.12 m margin; vertical extent
  includes the claw (extension, open fingers) and a carried ball.
* Every velocity candidate is rolled out over latency (≥ 0.45 s, more when the
  primary camera's inference is late) + acceleration ramp + full braking; the
  candidate closest to the desired command with positive clearance wins.
* Obstacles: semantic tracks (gate → posts/bars only; props only if they overlap
  the vehicle's vertical extent; flare contact and drum overflight are explicit
  permissions), coloured golf balls, sonar returns, and pool-wall priors inflated
  by 2σ of the absolute localization. A wall that the obstacle sonar currently
  sees where the prior expects it (median over beams within 30° of the wall
  normal, within 3σ + 0.3 m of the prior distance) needs no prior: its echoes
  are obstacles at their measured, relative positions. (Late in a run the
  absolute σ reaches ~1 m; a 2 m wall inflation then blocked a flare 1.9 m from
  the side wall.) A vehicle already inside an inflated footprint escapes along
  increasing clearance at 0.08 m/s.
* Every hold publishes its reason and, for collision holds, the limiting obstacle
  and constraint (`/planner/events`, `/mission/status.collision_check`).
* Manipulation alignment is a relative visual servo on the down-camera rim/ball
  fix (base frame); it does not need odometry (VO is weak over the uniform mat).
  While the claw is lowered the vehicle never chases an odometry goal and never
  performs footprint-escape motions (relative hold).
* Global route: A* on the sonar occupancy map; echoes of drums lying below the
  vehicle are attributed to them, a blocked goal ends at the nearest free cell,
  a vehicle inside the inflated map may route out of a 1 m disc.
* `autonomy_controller`: Euclidean acceleration limit matching the planner model,
  depth loop, descent blocked by the lowest vehicle point (claw included) and by
  a detected obstruction (commanded down, depth not increasing for 1.5 s → rise
  8 cm and stay above for 30 s), latched e-stop.

## Recovery behaviour (prompt §3)

| Situation | Detection | Recovery |
|---|---|---|
| Gate detection lost | no fresh gate fix | ALIGN_GATE waits, crosses on a well-mapped gate after 6 s, else times out (70 s) back to SEARCH_GATE (3 retries) |
| VO fails | `tracking_state` coasting/lost, stale image | bounded coasting (0.5 s), then hold; keyframe and landmark relocalization; planner refuses motion on stale odometry |
| Localization uncertainty high | σ > 0.6 m | slow to 0.20 m/s, inflate wall priors; landmark corrections (gate) shrink σ |
| Object disappears | track age / no fresh observation | tracks persist (60 s confirmed); searches resume (flare candidates, drum survey, square probes) |
| Obstacle blocks the path | braking-trajectory check fails | choose another safe velocity candidate, A* re-route, footprint escape, hold with the limiting obstacle reported |
| Overshoot | target behind the vehicle / stroke past 2σ | flare stroke ends at axis + 2σ and confirms; alignment states re-approach |
| Stuck | no displacement while commanded (stall) | flare stroke stall → confirm; controller descent obstruction → rise 8 cm; claw stage stalled → stow and retry the drop; claw not retracting for 3 s → rise until it clears the drum rim, back off the drum, continue |
| Task fails | timeout / bounded retries | failure transition to the next task (`SPECS`, `MAX_RETRIES`) |
| Sensor stops publishing | freshness timeouts (camera 0.8 s, depth, odometry 0.4 s, sonar if required) | hold / surface; perception, mapping, acoustics, manipulator, controller and simulated sensors are restarted automatically if they crash (launch respawn); the planner catches mission-logic exceptions (hold, surface if persistent) |
| Ball lost from the claw | palm switch / visual | RECOVER_LOST_BALL bounded re-grasp |
| Thrusters / link | hub link timeout 250 ms, e-stop, kill switch, leak | neutral, ESTOP latch (firmware + bridge + thruster manager) |
