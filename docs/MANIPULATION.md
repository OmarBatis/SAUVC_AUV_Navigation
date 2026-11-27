# Manipulation: claw, physical ball handling, feedback

**v4.0 — XYZ Octagon: magnet + rope + stepper winch.** No fingers: an Ø60 mm electromagnet
with a hall sensor hangs on a rope (NEMA-17, 30T/50T gears, spool, 0.80 m payout at 0.12 m/s)
driven by the STM32 hub (`WINCH` frame). The vehicle drops and picks up the ball from the
rim-viewing height and lets the rope do the vertical work (docs/XYZ_OCTAGON_V4.md §5).
`claw_servo_driver` is for the v3 servo claw only. The cage / finger sections below apply
to `gripper_fingers: true` configurations.


## V3 magnetic winch in simulation

The simulated gripper starts with a 40 mm, 100 g team ball on a powered magnetic
face. A winch pays out a taut cable to the tool. The prismatic joint models guided
cable travel up to 0.40 m. Gazebo draws the deployed length from the winch exit
to the moving tool. This model represents vertical payout and retraction.

The mission lowers the loaded tool into the selected drum, opens the fingers,
then switches off the magnet. The ball falls freely under the existing physics.
After visual deposit confirmation, the AUV retracts the cable and clears the
target zone with its full footprint. It returns to the same drum and uses the
down camera to align over the ball. The magnetic face projects below the
folded fingertips. For a ball close to the drum wall the mission folds the
fingers above the rim and offsets the tool inward enough to clear the wall.
The winch then lowers to a nominal 10 mm gap above the ball. The holder switch
confirms pickup, and the robot lifts the secured ball clear of the rim before
moving sideways. The magnet remains powered during transit.

The simulated magnet captures only the team's payload ball within 24 mm laterally
and a gap of up to 22 mm below the face. A fixed joint preserves the capture pose.
The ROS command is `/claw/magnet_cmd` and the existing `/claw/presence` topic
reports the simulated holder switch. The hardware launch uses the original cage
controller until a physical magnet driver is integrated.

The 2027 rulebook specifies a team-provided ball 35–45 mm in diameter and up to
200 g in air. Reacquisition requires full target-zone exit and holding the
recovered ball through the attempt. [SAUVC 2027 rulebook, sections 9.2 and 9.3](https://sauvc.org/rulebook/)

## Shared joints and caging mode

* Prismatic stage below the hull at base (−0.12, 0, −0.15) m, 0–0.40 m travel,
  position-controlled (`/claw/extend_cmd`, metres) at ≤ 0.15 m/s. In the simulated
  model the joint's end stops (−0.02 / 0.42 m) and speed limit (0.25 m/s) lie outside
  the commanded range: in DART a stage that reaches an end stop at speed stays locked
  (mission run int24, docs/CHANGES.md).
* Four fingers on revolute joints (0 rad = closed cage, 0.75 rad = open),
  position-controlled together (`/claw/finger_cmd`). Closed, the finger tips form
  a cage around a Ø 4 cm ball; tool point (cage centre) 5.5 cm below the stage.
* Palm presence switch (`/claw/presence`): true when a ball sits in the cage
  (simulated as ball centre within 3.2 cm of the cage centre; on the vehicle a
  microswitch or IR proximity sensor).
* Measured joint feedback on `/joint_states` (50 Hz).
* The claw stays inside the hull outline in plan view; its vertical extent
  (extension, open fingers, carried ball) is part of every clearance check.

## Physics (`src/auv_gz_plugins`)

* Payload ball (Ø 4.0 cm, 100 g) and golf balls (Ø 4.27 cm, 45.9 g) are ordinary
  dynamic bodies with buoyancy and quadratic + linear drag
  (`sauvc::HydrodynamicBody`); no pose or velocity is ever written.
* Drums have a floor and 24 wall staves: a released ball falls in, rolls and can
  rest against the wall; the claw can collide with the rim and walls.
* In caging mode, `sauvc::CagingGripper` adds a fixed joint between the stage and the ball
  **only after physical engagement**: all four finger joints within 0.06 rad of
  closed (not blocked open by the ball), ball centre within 2.0 cm of the cage
  centre, both held for 0.15 s. The joint is created at the current relative pose
  (nothing is teleported) and removed as soon as any finger opens past 0.20 rad.
  Proximity alone never grasps. The constraint state is published only for the
  referee (`/sim/gripper_state`), never to the autonomy.
* Stress option `fault_gripper:=true`: after the first release the cage can no
  longer secure the ball (exercises the retry and failure paths).

## Supervisor (`manipulator_supervisor`)

Goals in (`/manipulator/goal` JSON `{"extension", "finger", "id"}`), commands out,
measured state back (`/manipulator/state`): extension, finger positions,
`fingers_closed`, `fingers_open`, `ball_present`, `visual_possession`
(down camera sees the ball at the projected tool point), `stalled` (commanded
motion not progressing for 1.2 s), state IDLE / MOVING / HOLDING_BALL / EMPTY /
FAULT. The e-stop holds all actuators.

## Mission use (feedback, not waypoints)

| Step | Required evidence | Bounded failure path |
|---|---|---|
| Preflight | `ball_present` before diving | holds in PREPARE with the reason |
| Align over drum | overhead rim fit; tool error < 4.5 cm, error rate < 4 cm/s, depth and yaw settled for 1 s; staged (view whole rim higher up, then descend) | 12 s without the rim → square search; timeout → APPROACH_DRUM (2 retries) |
| Deploy | stage at the computed drop extension (ball centre 15 cm below the rim), fingers open AND switch empty | 3 open/close cycles if the ball sticks → RECOVER_CLAW; stalled stage → RECOVER_CLAW (stow without lateral motion) → ALIGN_DROP and try again (3 retries; not if the ball has left the claw) |
| Claw does not retract | RECOVER_CLAW: stage extended and not moving for 3 s = jammed | rise straight up until the claw's lowest point is above the drum rim (not above 0.25 m depth), back off the drum along the approach direction at that depth, continue with the flares (acquisition / reacquisition reported failed); if the rim cannot be cleared, hold instead of dragging the claw sideways (45 s timeout) |
| Confirm deposit | ball seen inside the rim in the same down-camera frame, 3 times | after 12 s: "released, not visually confirmed" (reacquisition skipped) |
| Leave zone | whole footprint + margin (0.20 m + 2σ_rel) outside the mat model, and no green under the footprint | exit point chosen along the forward mat edge clear of mapped props (radius + 2σ + hull half diagonal + 0.35 m) and ≥ 0.5 m from the pool prior; moved out in 0.4 m steps; 60 s timeout, one restart, then reacquisition is skipped |
| Align for grasp | Down-camera ball fix, settled depth and heading. Near the wall, the V3 uses folded fingers and an inward aim. | The hardware cage reports a wall obstruction if it cannot close around the ball. |
| Grasp | V3 lowers the magnetic head toward the ball and waits for the holder switch. The cage lowers to a 7.5 cm palm height and closes around the ball. The floor estimate uses bottom sonar or the rim height minus 0.29 m. | Obstructed or empty → realign (up to 3 retries) → stow the claw. |
| Verify | Lift to 10 cm extension and confirm the holder switch and down-camera view. V3 then retracts and rises until the carried ball clears the rim. | Ball lost while lifting → retry. |
| Retention | switch monitored until the end of the run | lost → RECOVER_LOST_BALL (look below once, bounded re-grasp) |

While the stage is lowered the planner never chases the odometry goal (an
estimate correction would drag the claw sideways): it holds still or makes
small corrections from a fresh relative fix of the rim or ball, and it does not
perform footprint-escape motions.

## On the real vehicle

The software interface is the same; the actuator and sensor drivers depend on
the team's electronics and are not part of this archive — see
docs/HARDWARE_INTERFACE.md and docs/CALIBRATION.md (camera-to-tool transform,
joint zero/limits, switch threshold).

## v3.1: real-vehicle claw path

`claw_servo_driver` (auv_hardware) maps `/claw/extend_cmd` (m) and
`/claw/finger_cmd` (rad) to two servo pulses (calibrated end points
`extend_us`, `finger_us`) sent through the STM32 hub (`/claw/servo_us` → SERVO
frame), and publishes `/joint_states` from a speed-limited servo model (hobby
servos have no position output; use feedback servos to publish measured positions).
The palm presence microswitch is read by the hub (status flag bit 4) and published
by `stm32_bridge` on `/claw/presence`. The manipulator supervisor and the FSM are
unchanged. Calibration: command 0 and maximum extension / open and closed fingers,
read the pulse at each end, and time a full stroke for the speed parameters.
