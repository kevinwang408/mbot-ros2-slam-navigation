# ROS2 Mobile Robot Navigation and SLAM

This repository contains a full ROS2 autonomy stack for an MBot mobile robot, built for ROB 550 BotLab. The system covers wheel-level control, gyrodometry, waypoint tracking, particle-filter localization, occupancy-grid SLAM, A* path planning, and frontier-based autonomous exploration.

The implementation was developed and evaluated on a real robot with LiDAR, wheel encoders, and IMU data. The accompanying report documented quantitative experiments for controller tracking, odometry drift, localization runtime, mapping quality, and navigation behavior.

## What This Project Does

- Calibrates wheel PWM-to-speed models for each motor and direction.
- Uses feedforward plus PID wheel control for more accurate velocity tracking.
- Improves odometry with gyrodometry by switching between encoder heading and IMU heading-rate information.
- Tracks waypoint sequences with a rotate-translate-rotate controller.
- Builds occupancy-grid maps from LiDAR scans using Bresenham ray tracing and log-odds updates.
- Localizes with a particle filter using an odometry action model, scan-based sensor model, and low-variance resampling.
- Runs particle-filter SLAM with scan deskewing to reduce motion distortion.
- Plans collision-aware paths with A* plus obstacle-distance costs and waypoint pruning.
- Explores unknown maps with frontier detection, clustering, and goal selection.

## Technical Highlights

### Low-Level Control

- Wheel calibration fits a linear `PWM = m * speed + b` model separately for each wheel and rotation direction.
- The wheel controller uses feedforward plus PID rather than pure open-loop control.
- Reported gains from the final controller configuration:
  - Wheel velocity PID: `Kp = 1.0`, `Ki = 0`, `Kd = 0.0001`
  - Waypoint RTR controller: `Kp = 2.0`, `Ki = 0.001`, `Kd = 0.0015`

### Gyrodometry

- Encoder-only odometry is vulnerable to heading drift during slip.
- This project adds gyrodometry, using IMU yaw-rate updates when encoder and gyro heading increments diverge beyond a threshold.
- The resulting estimate is published for downstream navigation use.

### Mapping and SLAM

- Occupancy-grid mapping uses log-odds updates for free and occupied cells.
- LiDAR rays are inserted with Bresenham ray tracing.
- The SLAM pipeline uses:
  - A particle-filter action model based on rotate-translate-rotate odometry decomposition
  - A scan-likelihood sensor model using occupied endpoint checks and adjacent-cell fallback scoring
  - Low-variance resampling
  - Moving-scan deskewing before map insertion

### Navigation and Exploration

- A* planning is performed on an obstacle-distance grid rather than raw occupancy alone.
- The planner adds:
  - Obstacle inflation for robot clearance
  - Near-obstacle penalty for safer paths
  - Path pruning with line-of-sight checks for smoother waypoint sequences
- Exploration uses frontier detection over free cells adjacent to unknown space, clusters candidate frontiers, and selects safe goals for autonomous coverage.

## Results

These results are taken from the project report and are useful context if you are reviewing the code as a portfolio project rather than a class submission.

- Feedforward-only wheel control settled near `0.55 m/s` for a `0.50 m/s` command, showing about `10%` steady-state error.
- Feedforward plus PID removed that steady-state offset and tracked the commanded plateau much more closely.
- Gyrodometry and encoder odometry were nearly identical on the concrete test surface, with final pose differences below the encoder quantization floor; the gyrodometry implementation was retained because it is more robust under slip.
- The RTR controller completed repeated `1 m` square trajectories with modest lap-to-lap drift.
- Localization was evaluated on `maze1.mcap` with `100`, `500`, and `1000` particles:
  - `100 particles`: `62 s` total runtime, `69.0 ms` average update
  - `500 particles`: `62 s` total runtime, `69.0 ms` average update
  - `1000 particles`: `64 s` total runtime, `71.3 ms` average update
- All tested localization configurations remained below the `100 ms` per-update budget for `10 Hz` operation.
- A* produced geometrically reasonable paths, though real-world execution could still suffer from controller corner-cutting, localization drift, and map-to-reality mismatch.
- Frontier exploration successfully covered the full maze in tested runs, with the main failure mode occurring near the end when remaining frontier candidates were filtered out as unsafe.

## Repository Layout

```text
src/
- mbot_nav/       Navigation, control, planning, and exploration
- mbot_slam/      Mapping, localization, and SLAM
- mbot_rosbags/   Example rosbag data and saved maps
```

Key implementation files:

- `src/mbot_nav/src/planners/astar_planner.cpp`
- `src/mbot_nav/src/frontier_explorer.cpp`
- `src/mbot_nav/src/controllers/rtr_controller.cpp`
- `src/mbot_slam/src/common/action_model.cpp`
- `src/mbot_slam/src/common/sensor_model.cpp`
- `src/mbot_slam/src/common/particle_filter.cpp`
- `src/mbot_slam/src/common/mapping.cpp`
- `src/mbot_slam/src/slam_node.cpp`

## Build

This is a ROS2 workspace. Build from the repository root:

```bash
colcon build
source install/setup.bash
```

## Run

### Mapping

```bash
ros2 launch mbot_slam mapping.launch.py
```

### Localization

```bash
ros2 run mbot_slam localization_node --ros-args -p publish_tf:=false
```

### SLAM

```bash
ros2 run mbot_slam slam_node
```

### Offline Path Planning

```bash
ros2 launch mbot_nav path_planning.launch.py map_name:=maze1
```

### Full Navigation

```bash
ros2 launch mbot_nav navigation.launch.py map_name:=your_map
```

### Autonomous Exploration

```bash
ros2 launch mbot_nav exploration.launch.py
```

## Notes for GitHub Presentation

If you are publishing this as a portfolio repository, the strongest additions are:

- a short demo GIF of mapping, localization, and exploration in RViz
- one real-robot photo or short clip
- a short section describing your individual contribution if this was a team project
- a cleanup pass that excludes `build/`, `install/`, and `log/` from version control

## Acknowledgment

This project was developed for the University of Michigan ROB 550 BotLab by Team 6. The report authors listed in the original submission are Shuai Xu, Nicholas Shiland, and Weiwen Wang.
