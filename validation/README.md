# Validation artifacts (v3.1.1)

Produced in the development environment described in docs/VALIDATION.md §1;
docs/VALIDATION.md summarises them. Every mission number is a simulated score
(Gazebo, this repository's referee), not a measurement on the real vehicle.

| File / folder | Content |
|---|---|
| `environment.txt` | OS, CPU count, ROS distro, gz-sim, compiler and Python library versions used |
| `unit_tests_autonomy.txt` | `python3 -m unittest discover -s tests_autonomy -v` (autonomy, simulator realism, hardware layer, ROS contracts) |
| `unit_tests_detector.txt` | `python3 -m unittest discover -s detector_update_tests -v` |
| `unit_tests_py310.txt` | non-ROS test modules under Python 3.10 / numpy 1.26.4 / OpenCV 4.10 / SciPy 1.15 |
| `firmware_host_tests.txt` | `make -C firmware test` (STM32 hub, protocol, Goertzel, capture, order-link decoder) |
| `structural_and_runtime_checks.txt` | `scripts/check_autonomy.py`, `scripts/check_ros_runtime.py` |
| `hardware_chain_check.txt` | `scripts/check_thruster_chain.py` against `robot.launch.py mode:=thrusters hub_port:=loopback` |
| `launch_smoke/` | `auv_bringup` entry points (perception, localization, thrusters modes; `robot.launch.py mode:=dry_run` without hardware): node/topic lists, topic rates, error counts |
| `dev_missions/int20` … `int25` | development missions of §4.1: referee record (`results.json`), layout (`scenario.json`), FSM transitions, recorded topics (`rec.jsonl.gz`; int22/int23 transitions and layout only) |
| `claw_stage/` | the int24 claw lock-up reproduced without ROS (mission world + robot, one-joint models), and the same run with the corrected stage limits |
| `water_model/` | (if present) clear vs pool/turbid/dim frames, gate detection range, flare colour with/without grey world |
| `batch_attempt/` | the three attempts of the randomized batch that exposed the gate-persistence regression (docs/VALIDATION.md §4.2): `results.json`, `summary.json`, `command.txt`, layout, FSM transitions; the batch itself was not completed |
| `flare_colour_probe/`, `original_mode/` | v3.0 records (thin-flare colour fix; original world + robot loaded in Gazebo) |
