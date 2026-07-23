# SLAM System Description

## How It Works

This is a **Particle Filter SLAM** system in ROS 2 (C++) that uses 2D LiDAR and wheel odometry to simultaneously build an occupancy grid map and localize the robot.

**Particle Filter (1000 particles):** Each cycle, particles are propagated using a noisy odometry motion model (rot1-trans-rot2 decomposition), then weighted by how well the laser scan matches the current map (scan-to-map likelihood with log-odds endpoint checking). Low-variance systematic resampling selects particles proportional to their weights. The pose estimate is the weighted average of all particles.

**Occupancy Grid:** A 10m × 10m grid at 0.02m resolution. Bresenham ray tracing marks cells along each laser ray as free and endpoint cells as occupied, using log-odds updates (hit: +0.85, miss: -0.4, clamped to [-2.0, 3.5]). Laser scans are deskewed by interpolating the robot pose across the sweep to reduce motion blur.

## Key Observations

1. **Laser deskewing** is critical — without it, walls appear smeared at higher speeds.
2. **Log-odds clamping** prevents overconfidence, allowing the map to adapt when revisiting areas.
3. Tuning noise coefficients and log-odds parameters significantly affects map quality and localization stability.
