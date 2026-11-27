# Hardware interface: what the vehicle must provide

`ros2 launch auv_autonomy hardware.launch.py profile:=full_tasks autostart:=false`
starts the same processing nodes as the simulation (detector, localizer,
estimator, task perception, acoustics, comms receiver, manipulator supervisor,
mission planner, controller) and **no** simulator process. The drivers below are
NOT in this archive. Each depends on the team's electronics, and items marked
**needs electronics spec** cannot be written without the actual part numbers,
wiring and protocols.

| Driver | Must publish / consume | Notes |
|---|---|---|
| Cameras ×4 (front, back, down, up) | `/<cam>/image_raw` (rgb8/bgr8, exposure-time stamps), `/<cam>/camera_info` | e.g. `usb_cam` / `v4l2_camera` / vendor SDK; underwater calibration (docs/CALIBRATION.md). **needs electronics spec** (camera model, interface) |
| IMU / AHRS | `/imu/data` with orientation (≥ 100 Hz) | gravity-aligned; frame = `base_link` or rotated in the driver. **needs electronics spec** |
| Pressure sensor | `/depth_sensor` Float64, metres positive down | convert pressure with water density and an at-surface zero. **needs electronics spec** |
| Bottom ranges | `/sensors/bottom_points` (≥ 5 points in `down_camera_optical_link`), `/sensors/altitude` | single-beam altimeters at known angles, a DVL's beams or a small multibeam; the VO needs a local floor plane under the camera. **needs electronics spec** |
| Obstacle sonar | `/sensors/obstacle_scan` LaserScan in `base_link` | e.g. a mechanically scanned sonar (Ping360-class); floor echoes must be removed by range-vs-altitude gating. **needs electronics spec** |
| Hydrophones | `/acoustics/pcm` HydrophoneFrame: 4 synchronized channels, ≥ 192 kHz, channel-major float | simultaneous-sampling ADC; geometry and phase offsets in `config/acoustics.yaml`. **needs electronics spec** |
| Claw | consume `/claw/extend_cmd` (m), `/claw/finger_cmd` (rad); publish `/joint_states` (`claw_extend`, `claw_finger_0..3`) | position servos / stepper with encoder; map units in the driver. **needs electronics spec** |
| Palm presence switch | `/claw/presence` Bool | microswitch or IR proximity in the cage. **needs electronics spec** |
| Thrusters | consume `/cmd_vel_ramped` Twist (surge x, sway y, heave z, yaw rate) | thrust-allocation (mixer) + ESC protocol; closed-loop depth is already in `autonomy_controller` (it publishes heave). **needs electronics spec** |
| Underwater modem (vehicle) | publish received frames on `/comms/modem_rx` String | any half-duplex acoustic modem; the payload is the ASCII frame in docs/TASKS.md. **needs electronics spec** |
| Top-side modem | consume `/comms/topside_tx` String (order `R-B-Y`) and transmit `encode_order()` frames | runs on the top-side computer in the starting zone. **needs electronics spec** |
| Kill switch | physical, cuts thruster power (§10.3) | hardware only; optionally also publish `/mission/estop` true so the software latches zero output and holds the claw |
| Mission start | call `/mission/start` (e.g. a magnetic switch → small node) | the vehicle must already be submerged-ready at the surface in the start zone |

## Timing and frames

* All stamps from one clock (ROS time on the vehicle computer, or PTP-synced
  sensors). The estimator needs IMU samples bracketing every down-camera frame
  (≤ 50 ms gaps) and bottom ranges within 0.12 s of the frame.
* Frame conventions and units: docs/INTERFACES.md.

## Bring-up checklist

1. `bash scripts/build_autonomy.sh`, then `python3 scripts/check_autonomy.py`.
2. Each driver alone: `ros2 topic hz` / `ros2 topic echo --once` for every
   topic above; check frames with `ros2 run tf2_ros tf2_echo base_link <frame>`.
3. Bench: claw goals with `ros2 topic pub /manipulator/goal …`, watch
   `/manipulator/state` (closed/open, presence, stall).
4. In water, tethered, thrusters disabled: `hardware.launch.py autostart:=false`;
   move the vehicle by hand and watch `/localization/status` (tracking, σ) and
   `/perception/tracked_targets`.
5. E-stop test: `ros2 topic pub --once /mission/estop std_msgs/msg/Bool "{data: true}"`
   → `/cmd_vel_ramped` must go to zero immediately.
6. Only then `/mission/start` with the qualification profile.
