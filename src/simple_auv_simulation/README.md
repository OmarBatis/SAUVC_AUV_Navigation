# Simple AUV Simulation - Gazebo Harmonic

## What's Different from `main`
- Migrated from **Gazebo Classic** to **Gazebo Harmonic** (gz-sim 8)
- Replaced `EntityWrench` force control with `VelocityControl` plugin — no controller node needed
- Fixed camera feed with correct Gazebo bridge topic
- Added pool floor texture

## Requirements
- ROS2 Humble
- Gazebo Harmonic (gz-sim 8)


## Setup
```bash
git clone https://github.com/utm-deeptech/simple_auv_simulation.git
cd simple_auv_simulation
git checkout harmonic-sim
cd ~/auv_simulation_ws
colcon build --packages-select auv_planar_sim
source install/setup.bash
```

## Run
```bash
# Terminal 1
ros2 launch auv_planar_sim simulation.launch.py

# Terminal 2
ros2 run auv_planar_sim auv_teleop.py
```

## Camera Feed
```bash
ros2 run rqt_image_view rqt_image_view
```
Select `/front_camera/image_raw`.

---
Built for UTM Deeptech  Team.