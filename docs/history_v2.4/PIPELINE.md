# Autonomy architecture

```mermaid
flowchart TD
    C["Front, down, rear cameras"] --> D["Three shapes and OpenCV colour"]
    I["IMU, pressure, bottom range"] --> V["Metric visual odometry"]
    D --> M["Semantic and occupancy maps"]
    V --> M
    S["Obstacle range beams"] --> M
    A["Four hydrophone channels"] --> B["Pinger bearing and triangulation"]
    V --> B
    M --> P["Mission FSM, A*, braking planner"]
    B --> P
    P --> R["One ramped controller"]
    R --> U["Robot motion"]
    U --> C
    U --> I
```

Each estimator/map/planner input is a sensor measurement or an estimated pose.
Simulation target truth stays inside the measurement generator. A separate
read-only evaluator compares estimated motion to simulation truth. The acoustic
source ID and randomized layout do not enter mission selection.

The RGB cameras do not form a stereo rig. Known-size object ranges, local
surface-assisted VO, sonar occupancy, and passive acoustic bearings provide
different information and retain their individual uncertainty/freshness checks.
