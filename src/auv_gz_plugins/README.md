# auv_gz_plugins — Gazebo Harmonic (gz-sim 8) systems for the SAUVC task simulation

| System (library) | Attach to | Purpose |
|---|---|---|
| `sauvc::HydrodynamicBody` (`libSauvcHydrodynamicBody.so`) | ball models | buoyancy of the submerged volume fraction + linear/quadratic drag and angular damping relative to still water; no pose/velocity is ever written |
| `sauvc::CagingGripper` (`libSauvcCagingGripper.so`) | the robot | adds a fixed joint stage↔ball ONLY after physical engagement (all fingers closed, ball centre within `capture_radius` of the cage centre, both held `settle_time`); removed when a finger opens past `release_threshold`; publishes the emulated palm presence switch and an evaluator-only state |
| `sauvc::WorldMonitor` (`libSauvcWorldMonitor.so`) | the world | robot contacts and tracked object poses for the referee (JSON on `/sauvc/world_state`), plus a rate-limited simulation clock (`/sauvc/clock`, 100 Hz) |
| `sauvc::JointStateRate` (`libSauvcJointStateRate.so`) | the robot | joint states at a fixed rate (50 Hz) — gz-sim 8's JointStatePublisher publishes every 1 ms physics step |

## Build

Requires the Gazebo Harmonic development packages (OSRF apt repository):

```bash
sudo apt install libgz-sim8-dev libgz-plugin2-dev libgz-transport13-dev libgz-msgs10-dev
cd ~/SAUVC_AUV_Navigation/SAUVC_AUV_Navigation
source /opt/ros/humble/setup.bash
colcon build --packages-select auv_gz_plugins      # or: bash scripts/build_autonomy.sh
source install/setup.bash                          # adds lib/auv_gz_plugins to GZ_SIM_SYSTEM_PLUGIN_PATH
```

`ros2 launch auv_autonomy simulation.launch.py` also sets
`GZ_SIM_SYSTEM_PLUGIN_PATH` for the Gazebo process it starts. To use a system in
another world, add the install directory to that variable and reference the
library by its file name, e.g. `<plugin filename="SauvcHydrodynamicBody" name="sauvc::HydrodynamicBody">`.

## Parameters

`HydrodynamicBody`: `link_name`, `radius` (required), `fluid_density` (1000),
`surface_z` (0), `drag_coefficient` (0.47), `linear_drag` (0), `angular_drag` (2e-5).

`CagingGripper`: `palm_link`, `cage_center` (stage frame), `finger_joint` (repeat),
`closed_position` (0), `closed_tolerance` (0.06 rad), `release_threshold`
(0.20 rad), `capture_radius` (the advanced robot uses 0.020 m: a ball resting on the closed finger tips is 1.9 cm below the cage centre), `presence_radius`
(0.032 m), `settle_time` (0.15 s), `object` (repeat), `presence_topic`,
`state_topic`, `fault_no_reengage` (stress tests: no engagement after the first
release).

`WorldMonitor`: `robot_model`, `tracked_model` (repeat), `topic`, `rate` (20 Hz),
`clock_topic`, `clock_rate` (100 Hz).

`JointStateRate`: `topic`, `update_rate` (50 Hz), `joint_name` (repeat; default all).

The simulator evaluator is the only consumer of `WorldMonitor` output and of the
gripper's state topic; vehicle software sees the presence switch, joint states
and cameras only (`scripts/check_autonomy.py` checks this).
