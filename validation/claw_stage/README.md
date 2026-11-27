# Claw stage lock-up (mission run int24): isolated reproduction and fix check

Gazebo Harmonic gz-sim 8.10 (DART), headless server, no ROS: the scripts publish the
stage command on the gz topic and read the joint state. Values are joint position [m] and
velocity [m/s] at the printed simulated time. Lines below are copied from the console
output of these runs (8 Nov 2026).

## 1. Mission world and robot of int24 (`claw_probe.py`)

`world.sdf` of int24 without the Sensors system, robot placed at the int24 drop pose over
red_drum_1 (9.879, -0.250, -0.579, yaw -26.9 deg) with the payload ball in the cage.
Command sequence 0.317 -> 0.0 -> 0.4 -> 0.0, 5 s each.

Original model (joint speed limit 0.15 m/s = controller cmd_max, limits 0 / 0.40 m):

    t=  14.87 cmd=0.317 ext=0.2998 vel=0.15
    t=  15.38 cmd=0.317 ext=0.3748 vel=0.15      <- passes the 0.317 target at full speed
    t=  15.86 cmd=0.317 ext=0.4 vel=0.0          <- end stop
    t=  17.86 cmd=0.000 ext=0.4 vel=0.0          <- retract command ignored
    t=  32.38 cmd=0.000 ext=0.4 vel=0.0          <- still locked 15 s later

Same with targets 0.2 / 0.1 / 0.3: the stage runs to 0.40 m and never moves again.

Fixed model (`urdf/auv_autonomy.urdf.xacro`: speed limit 0.25 m/s, end stops -0.02 / 0.42 m),
`world_drum_fixed.sdf`, sequence 0.317 -> 0.0 -> 0.4 -> 0.0 -> 0.317:

    t=  15.21 cmd=0.317 ext=0.317 vel=0.0        <- stops at the target
    t=  20.00 cmd=0.000 ext=0.0 vel=0.0          <- retracted
    t=  25.73 cmd=0.400 ext=0.4 vel=0.0          <- full travel, end stop not touched
    t=  30.53 cmd=0.000 ext=0.0 vel=0.0          <- retracts from 0.40 m

## 2. One-joint models (`min.sdf` + `probe_min.py`, `min2.sdf` + `probe_min2.py`)

Fixed base, prismatic joint, same JointPositionController settings; targets 0.2, 0.1, 0.4, 0.0.

`min.sdf`: velocity mode with axis -z (A, D) and +z (B) all ran past 0.2 to the end stop and
stayed there for every later target; force (PID) mode (C) stopped near the target.

`min2.sdf` (velocity mode, axis -z):

| model | joint speed limit | cmd_max | target 0.2 | target 0.1 | target 0.4 then 0.0 |
|---|---|---|---|---|---|
| A_v015_c015 | 0.15 | 0.15 | runs to 0.4, locked | locked at 0.4 | locked at 0.4 |
| B_v030_c015 | 0.30 | 0.15 | 0.2 | 0.1 | reaches 0.4 (= end stop), then locked |
| C_v015_c014 | 0.15 | 0.14 | 0.2 | 0.1 | reaches 0.4 (= end stop), then locked |
| D_v100_c015 | 1.00 | 0.15 | 0.2 | 0.1 | reaches 0.4 (= end stop), then locked |

Hence both conditions in the robot model: joint speed limit above the controller's cmd_max,
and end stops outside the commanded travel (the supervisor clips goals to CLAW_TRAVEL = 0.40 m).
Regression test: `tests_autonomy/test_navigation_core.py::test_simulated_claw_stage_never_runs_into_its_end_stops`.
