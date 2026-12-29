# Wheel angles and online maps

Three headless Gazebo Classic drives in the nine-pillar world. Replay the wheel traces in [Odom Drift Lab](https://github.com/MTMT0111/odom-drift-lab) and the two evaluation grids in [SLAM Map Diff](https://github.com/MTMT0111/slam-map-diff).

| Route | Aligned samples | Simulation span | Run | Recorder |
| --- | ---: | ---: | --- | --- |
| Calibration | 2,530 | 50.58 s | [52573198372](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52573198372) | [5c00d19](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/experiments/field_logs) |
| Evaluation circuit | 4,987 | 99.72 s | [52573198372](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52573198372) | [5c00d19](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/experiments/field_logs) |
| Validation zigzag | 4,792 | 95.82 s | [52574900118](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52574900118) | [a85da64](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/a85da645f973a0260252c90f1fa13d4f355378a1/experiments/field_logs) |

## Rebuild the recorded data

The [archived joint angles, world poses and commands](archive/) remain available after the run artifacts expire. From the repository root, use Python 3.10+ and a new output directory.

```sh
python -m experiments.field_logs.rebuild replay
```

This reconstructs all three synchronized CSVs without ROS. [CI](../../.github/workflows/ros.yml) compares each file byte for byte with the Odom Drift Lab examples. The two original map snapshots are [here](https://github.com/MTMT0111/slam-map-diff/tree/108f38b547dc51c1db90a0b7d24851eadcba9958/examples/online).

## Wheel and gyro replay

A [new capture](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52580789175) at [d37fc5a](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/d37fc5a3b59b7a147f62935e63839708d4092139/experiments/field_logs) collected 12,325 wheel and world pose pairs and 49,491 raw IMU rows. Of these, 49,288 gyro measurements fall inside the 12,322 wheel intervals. [Robot Sensor Fusion](https://github.com/MTMT0111/robot-sensor-fusion) keeps the CSVs and compares wheel turns, gyro integration and an extended Kalman filter. Use the new wheel samples with their own IMU stream. The earlier runs have different clocks.

## Repeat the drives

New runs also save the raw simulated IMU z-axis angular velocity in `imu.csv` alongside the wheel logs. The two columns are ROS time in nanoseconds and angular velocity in rad/s. The recorder reports gaps, keeps the original stamps and leaves integration to the replay tool. The original three archived drives above predate gyro capture.

Run [Wheel angles and online maps](../../.github/workflows/field.yml) manually in GitHub Actions. Choose `all` (default) or `validation`. The `field-logs` artifact is retained for 14 days.

Or run this in Bash from the repository root with Docker. Use a fresh output directory for each run.

```bash
out=$(mktemp -d)
echo "$out/trials"
docker run --rm -v "$PWD:/src:ro" -v "$out:/results" -w /src \
  ros:humble-ros-base-jammy bash -ec '
    export DEBIAN_FRONTEND=noninteractive
    apt-get update
    apt-get install -y --no-install-recommends \
      ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo \
      ros-humble-rmw-cyclonedds-cpp ros-humble-robot-state-publisher \
      ros-humble-slam-toolbox
    source /opt/ros/humble/setup.bash
    bash experiments/field_logs/run.sh /results/trials all
  '
```

To repeat the original split, use the linked revisions separately. Omit `all` at `5c00d19` for the first two routes. Replace it with `validation` at `a85da64` for the third. Check `packages.tsv` and each route's `summary.json`. Package versions and message timing can vary across runs.

## What the files measure

[Each drive](capture.py) starts a fresh Burger simulation with seed 42. A [waypoint controller](record.py) steers from Gazebo world odometry and records `commands.csv`. Both the wheel joints and world pose update at 50 Hz. `aligned.csv` pairs unwrapped angles from `joints.csv` with poses from `world.csv` at wheel timestamps in the shared interval. Only the world pose may be interpolated, using the shorter yaw arc. All three recordings had exact timestamp matches.

Only evaluation runs SLAM Toolbox with Gazebo world odometry. The recorder adapts the [Humble parameters](https://github.com/SteveMacenski/slam_toolbox/blob/humble/config/mapper_params_online_async.yaml) in `evaluation/slam.yaml` and uses the [asynchronous launch file](https://github.com/SteveMacenski/slam_toolbox/blob/humble/launch/online_async_launch.py). It saves the latest grid available at waypoint two (`early.yaml` and PGM) and the next update after a one-second stop (`late.yaml` and PGM).

The grid timestamps were 20.601 s and 102.602 s. Known cells grew from 5,762 to 8,662 at 5 cm per cell, including newly covered map extent. This measures a whole section of a simulated drive. It cannot isolate a single scan's contribution or predict physical wheel drift.
