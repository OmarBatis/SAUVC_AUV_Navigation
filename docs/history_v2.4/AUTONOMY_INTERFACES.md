# Hardware and ROS interfaces

All distances use metres; axes are body X forward, Y left, Z up; optical axes
are X right, Y down, Z forward. The local odom frame starts at launch XY with
initial heading along +X. Body Z is water-relative, using measured pressure.
The origin/pool bounds are an explicit starting prior, not inferred target truth.

| Input | ROS type | Needed by |
|---|---|---|
| /front_camera/image_raw, /back_camera/image_raw, /down_camera/image_raw | sensor_msgs/Image | detection / VO |
| Corresponding /camera_info topics | sensor_msgs/CameraInfo | calibrated rays |
| /imu/data | sensor_msgs/Imu | valid attitude, time-aligned to images; OpenVINS also uses raw acceleration/gyro |
| /depth_sensor | std_msgs/Float64 | depth positive downward, reference water surface |
| /sensors/bottom_points | sensor_msgs/PointCloud | metric points in down_camera_link_optical; default VO local-plane fit |
| /sensors/altitude | sensor_msgs/Range | bottom clearance, camera origin 0.15 m below base |
| /sensors/obstacle_scan | sensor_msgs/LaserScan | calibrated sonar/range beams in base_link, 360 degree simulation profile |
| /acoustics/pcm | auv_nav_msgs/HydrophoneFrame | four synchronized, channel-major float channels |
| /mission/confirmed_target | std_msgs/UInt32 | actual task success, only physical task mode |

| Output | Meaning |
|---|---|
| /localization/odom | nav_msgs/Odometry, odom -> base_link, body-frame twist |
| /localization/valid | quality/freshness gate; false stops horizontal motion |
| /localization/status | estimator method, feature count, surface fit, uncertainty/reason |
| /localization/revision | std_msgs/UInt32; verified position correction requires rebuilding semantic, sonar and acoustic maps |
| /perception/relative_targets | timestamped base-frame target centers and range covariance |
| /perception/landmark_measurements | body-frame measurements of unique static objects; independent of global target-map coordinates |
| /perception/gate_sonar_status | JSON reason and accepted gate-post-pair count; requires prior structural camera acquisition |
| /perception/tracked_targets | persistent local semantic map |
| /mapping/occupancy | sonar occupancy grid for A* |
| /planner/path | chosen global route |
| /planner/status, /planner/events | distance threshold, clearance, reason, state and control |
| /perception/heartbeat | raw frame stamps, separate processed stamps and latest inference duration |
| /control/status | desired/ramped command, command age, depth error/rate |
| /acoustics/bearing | valid flag, detected frequency, body direction, assumed angular uncertainty |
| /acoustics/estimate | triangulated local XY, covariance, baseline; Z is unobserved |
| /cmd_vel, /cmd_depth | planner intent sent to the single ramp controller |
| /cmd_vel_ramped | geometry_msgs/Twist for the Gazebo velocity plugin or an external mixer |
| /actuators/drop_ball, /actuators/retrieve_ball | requests; no manipulator driver included |

Do not manufacture altitude by subtracting pressure depth from an unknown
floor depth. If only a single bottom range is available, use a separate valid
local surface-normal source or a calibrated VIO/external metric estimator.
The default plane fit needs at least five consistent spatial returns.

Camera/IMU timestamps and transforms must be calibrated underwater with the
actual housings. Edit config/cameras.yaml and the hardware URDF consistently.
The simulation rear camera optical transform is a 180-degree yaw from front.
No front/back or front/down stereo assumption is made.

For acoustics, record actual synchronized channels with an ADC/front end that
covers the ultrasound band; ordinary low-rate audio is insufficient. Calibrate
channel phase/polarity and positions, then enter the values in acoustics.yaml.
The default array's reference-to-channel baselines must remain shorter than
half a wavelength across the operating band. Extended arrays need a different
unwrapping/TDOA backend. Measure/choose an appropriate local sound speed.
Hardware.launch.py accepts config, cameras and acoustics paths as arguments.

For OpenVINS hardware mode, pass a real calibrated vio_config, not the included
ideal simulation profile. No simulator nodes or ground truth are launched by
hardware.launch.py. No physical thruster serial/CAN/PWM protocol is assumed.
