# Original working AUV project: three shapes + OpenCV colour

This revision starts from your original auv_simulation_ws1(1).zip. It updates
only the detector and its model references. It does not add the replacement
navigation/localization stack from the earlier archive.

The pool world, colours/materials, lighting, meshes, prop placement rules,
robot URDF/cameras, physics, original controller and all auv_manager FSM/task
nodes are byte-for-byte the files from your supplied source archive.
Both simulation launch files have only one line removed: the detector's old
model_path override. All other launch content is preserved.

## Start with your original working environment

For this complete corrected ZIP, extract into a NEW folder. Do not extract it
over the earlier modified navigation workspace: stale packages and old launch
scripts could remain there. No compiled build/install/log directories are
included, because they contain machine-specific paths and stale node code.

Open Ubuntu 22.04/WSL and enter the directory containing this README and src.
Use the ROS 2 Humble/Gazebo Harmonic setup that already ran your original
project. No ROS/Gazebo reinstall is needed for this detector update.

```bash
bash scripts/build_original.sh
bash scripts/run_original_sim.sh
```

The second command launches the ORIGINAL auv_planar_sim simulation.launch.py,
including its original task servers. Start the ORIGINAL manager/FSM in a
SECOND terminal, from the same workspace folder:

```bash
bash scripts/run_original_mission.sh
```

The original simulation launch does not launch main_auv_process itself; the
second terminal starts that coordinator. Keep the simulator terminal running.
If you normally use qualifying mode, use the original qualifying launch and
main_auv_process_qualifying instead.

If detector Python dependencies are missing, install only these dependencies,
then build again:

```bash
bash scripts/setup_detector.sh
bash scripts/build_original.sh
```

This optional script prepares a local Python environment with the verified
CPU PyTorch 2.6.0/Torchvision 0.21.0 and Ultralytics 8.4.53. It does not change
ROS, Gazebo or the pool. Use an appropriate compatible runtime for a GPU.

## Three model classes, separate pixel colour

| Model ID | Shape |
|---|---|
| 0 | Flare |
| 1 | Gate |
| 2 | Drum |

Model files:
- src/object_detection_auv/object_detection/models3/shape3_from_best4.torchscript
- src/object_detection_auv/object_detection/models3/shape3_from_best4.onnx

The converted model outputs three shape scores by grouping your best_4.pt
checkpoint's existing scores before NMS. Its internal learned seven-class
layers are retained. It has not been retrained as a native three-class head,
and no new accuracy result is claimed. See MODEL_CARD.json for the source,
checksums and numerical export checks. All six original checkpoints remain.

OpenCV assigns colour using pixels in each detected object, with background
suppression, HSV thresholds and per-object temporal confirmation. It does not
read colour out of YOLO's old class names. Uncertain colour remains unknown.
Calibrate the thresholds with actual underwater camera images for pool use.

## Compatibility with the existing robot/FSM

- /detections: ORIGINAL Detection2DArray interface with string class IDs such
  as gate, blue_drum, red_drum, orange_flare, yellow_flare, red_flare and blue_flare.
  These are composed from shape + OpenCV colour. Unknown targets remain the
  generic flare/drum rather than acquiring a guessed task identity.
- /camera_switch: ORIGINAL front/down selection. Only the selected camera
  publishes task observations, just as in the supplied detector.
- Original front/down header labels, box size/center handling and the original
  downward-drum Hough-circle center refinement/latch behavior are retained.
- /detections/shapes: separate numeric class IDs 0/1/2 for the actual shapes.
- /detections/colours: JSON with camera, boxes and OpenCV colour evidence.

The compatibility labels on /detections do not add model classes; they keep
the original task nodes working with the three-shape model.

Inspect these in a ROS-sourced second terminal after starting the mission:

```bash
ros2 topic echo /detections
ros2 topic echo /detections/colours
```

Each echo runs until Ctrl+C. Do not start a second detector or controller
alongside the original simulation launch.

## Test a recorded video without ROS

In the detector Python environment:

```bash
python scripts/detect_shapes.py --source pool_video.mp4 --show --output annotated.mp4 --jsonl detections.jsonl
python scripts/calibrate_colour.py --image pool_frame.jpg --label red --roi 220,100,12,90 --output pool_colour.json
```

Tests:

```bash
python -m unittest discover -s detector_update_tests -v
```

Validation includes the real exported model's three score channels, pixel
colour cases and actual detector callback/message compatibility using ROS
message stand-ins. It is not an executed ROS/Gazebo integration test and does
not measure real-pool detection accuracy. DETECTOR_UPDATE_MANIFEST.json records
the unchanged source hashes and exact scope of original-file changes.

## Applying only the detector update to an existing ORIGINAL workspace

The separate SAUVC_Detector_Only_Update.zip is a path-preserving overlay.
Stop the simulator, back up your workspace, then extract its contents into the
original workspace directory (the directory containing src). It contains no
pool worlds, robot files, controller code or FSM source.

```bash
cd /path/to/your/original_working_workspace
unzip -o /path/to/SAUVC_Detector_Only_Update.zip -d .
bash scripts/build_original.sh
bash scripts/run_original_sim.sh
```

Start scripts/run_original_mission.sh in the second terminal as above. The
small overlay is intended for the original workspace, not for repairing the
previous archive's changed simulation/navigation packages.

## Controller executable error after ZIP extraction

If launch reports auv_6dof_controller.py not found in libexec although the
build succeeded, the source scripts may lack execute permission. This occurs
with ament symlink installation because the installed links use source modes.
The updated build_original.sh repairs both source modes, forces CMake to
reconfigure, and checks the installed executable paths before reporting success.

Existing extracted copies can be repaired without downloading the project:

```bash
chmod +x src/simple_auv_simulation/auv_planar_sim/auv_6dof_controller.py
chmod +x src/simple_auv_simulation/auv_planar_sim/auv_teleop.py
bash scripts/build_original.sh
bash scripts/run_original_sim.sh
```

Keep the simulator running, then run scripts/run_original_mission.sh in a
second terminal from the same directory. Waiting for main_gate_task means
the gate task server is unavailable, as happens when simulation launch failed.
A KeyboardInterrupt traceback immediately after pressing Ctrl+C is the
original node's shutdown handling, not a separate task failure.

Logs mentioning plane_vo or auv_navigation belong to the earlier replacement
navigation launch. Use run_original_sim.sh for this detector-only revision.
The controller and teleop Python contents remain identical to your original.
