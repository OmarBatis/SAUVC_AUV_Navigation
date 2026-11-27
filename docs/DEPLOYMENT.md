# Real-robot deployment procedure

What to do, in order, to move this software from simulation to the vehicle. Steps
marked ✱ have NOT been carried out by the author of this repository (no hardware
was available); they are the procedure, not a record.

## 0. Vehicle computer ✱

* Jetson Orin Nano (JetPack 6, Ubuntu 22.04): install ROS 2 Humble (apt), then the
  same dependencies as the simulation machine minus Gazebo:
  `sudo apt install ros-humble-cv-bridge ros-humble-vision-msgs ros-humble-v4l2-camera python3-serial`
  and the Python requirements of `requirements_autonomy.txt` / `requirements_detector.txt`
  (PyTorch for Jetson from NVIDIA's wheels; export the detector to TensorRT for speed).
* Original Jetson Nano: run the stack in a Humble container (`dustynv/ros:humble-*-l4t-r32.7.1`),
  pass `/dev/video*` and `/dev/ttyACM*` into it; use the reduced camera rates.
* Build only the vehicle packages:
  `colcon build --symlink-install --packages-select auv_nav_msgs object_detection auv_autonomy auv_hardware auv_bringup`

## 1. Electronics bench (dry) ✱

1. Flash `firmware/thruster_hub` (STM32CubeIDE project around `hub.c`,
   `sauvc_protocol.c`, `main_blackpill.c`); `make -C firmware test` must pass first.
2. Loopback check on the PC: `ros2 launch auv_bringup robot.launch.py mode:=thrusters hub_port:=loopback hydrophones:=false`
   + `python3 scripts/check_thruster_chain.py` → 14/14 PASS.
3. Same with the real hub (`hub_port:=/dev/ttyACM0`), ESCs powered, **propellers off**:
   check every channel's pulse with a scope or servo tester, arming refusal with
   the kill switch open, neutral within 250 ms after unplugging USB, ESTOP on a wet
   leak probe.
4. Sensors: `ros2 launch auv_bringup robot.launch.py mode:=sensors imu_launch:=<your AHRS launch>`;
   `ros2 topic hz` on every topic in docs/INTERFACES.md (cameras ≥ 15 Hz down,
   IMU ≥ 100 Hz, depth 20 Hz); `ros2 run tf2_ros tf2_echo base_link down_camera_link_optical`.

## 2. Calibration (CALIBRATION.md) ✱

Cameras underwater (intrinsics + mounts), IMU mount, depth zero and density,
pool floor survey (`floor_profile_*` in `auv_bringup/config/robot.yaml`),
hydrophone geometry and channel phase, thrust curve, claw servo end points,
colour model refit and check on pool footage (docs/CALIBRATION.md §4).

## 3. Pool, tethered for safety, thrusters disarmed ✱

`robot.launch.py mode:=dry_run`: move the vehicle by hand / on a rope; watch RViz
(`ros2 run rviz2 rviz2 -d $(ros2 pkg prefix auv_autonomy)/share/auv_autonomy/rviz/autonomy.rviz`):
`/localization/status` tracking, `heading_correction_deg` converging (floor lines),
`/perception/tracked_targets` for gate/flares/drums, `/acoustics/bearing` with the
pinger in the water.

## 4. Thrusters in water ✱

Direction check and drag identification (THRUSTERS.md), then closed-loop speed
steps with `mode:=thrusters` and a teleop publisher on `/cmd_vel`
(the controller still applies depth hold and e-stop).

## 5. Autonomy, step by step ✱

1. `profile:=qualification` until it passes repeatedly.
2. `profile:=navigation_demo` (gate + searches, no contact).
3. `profile:=full_tasks` with the props.
Start of each attempt: vehicle at the surface in the starting zone, kill switch
closed, then

```
ros2 service call /hardware/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /mission/start std_srvs/srv/Trigger
```

Abort: `ros2 service call /mission/abort std_srvs/srv/Trigger` (surfaces) or the
kill switch (power cut). Retry: `/mission/reset` then arm + start again.
After Navigation the operator transmits the order from the starting zone (ESP32
link: type `R-B-Y`), or for a wired test `ros2 run auv_autonomy send_flare_order R-B-Y`.

## 6. Record everything

`ros2 bag record -a -x "/(.*)/image_raw"` plus compressed images of the front and
down cameras; the same analysis tools (scripts/analyze_runs.py needs the recorder
format: `python3 scripts/mission_recorder.py rec.jsonl`) work on vehicle data except
the truth comparisons.
