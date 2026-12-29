# When a successful goal ends outside the tolerance

All 18 navigation actions reported success at a 3 cm XY tolerance. We also measured the distance to the target using the latest world-referenced odometry at action return.

| Map alignment | Reference distance > 3 cm | First batch | Second batch |
| --- | ---: | --- | --- |
| Fixed transform | 0 of 6 | [Data](fixed/1/) · [Run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52550214823) | [Data](fixed/2/) · [Run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52551698333) |
| AMCL, nominal initial mean | 3 of 6 | [Data](amcl/1/) · [Run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52550167390) | [Data](amcl/2/) · [Run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52551705744) |
| AMCL, offset initial mean | 5 of 6 | [Data](amcl-offset/1/) · [Run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52550208158) | [Data](amcl-offset/2/) · [Run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52551712457) |

![Distances for every drive](../../../docs/endpoint-errors.svg)

Each row within a budget is one drive. The ring is the estimated distance to the goal and the dot is the world-referenced distance to the goal. The line between them compares two distances. It does **not** measure the separation between the poses.

## Reproduce locally

From the repository root, use Python 3.10+ with the standard library. Choose fresh output paths.

```bash
python3 -m experiments.gazebo.comparison experiments/gazebo/captures overview.svg
python3 -m experiments.gazebo.localization experiments/gazebo/captures/amcl-offset/1 --svg offset.svg
```

The second command prints metrics per drive, including the RMS distance between positions, wrapped yaw errors and separate distances to the goal. The [checks](../../../test/test_captures.py) also require PyYAML. They validate capture checksums, the initial distributions, goal identities, endpoint stamps and every world position against the recorded action stream.

![AMCL error versus time, first offset batch](../../../docs/amcl-offset.svg)

## Measurements

- Each drive uses the same [world and map](../README.md), a fresh Burger and one of three grid-selected goals. A budget is a goal label. Nav2 plans the route. Both batches used identical world files, navigation parameter files and installed ROS package lists.
- In the fixed condition the map-from-odom translation is (+2.0, +0.5) m. Applying it to world odometry defines the reference. The control uses that same translation by construction.
- In the two AMCL conditions only AMCL publishes the map-from-odom transform. The client submits a pose distribution through `/initialpose` with standard deviations of 8 cm on each planar axis and 0.06 rad in yaw. The nominal mean is the planned starting pose. The offset adds (+0.10 m, −0.05 m, +0.05 rad) to that mean without moving the simulated vehicle. [Initialization code](../frames.py) · [Humble implementation](https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_amcl/src/amcl_node.cpp#L551-L560)
- In each budget directory, `trial.json` holds the goal and result. In `localization.csv`, `t_ns` is the simulation clock at client observation and `odom_ns` is the odometry header stamp. The [client](../trial.py) composes the map-from-odom TF at that odometry stamp with the very same odometry pose. Columns starting with `t` after the timestamps are the reference and those starting with `e` are the estimate. Units are metres and radians. Pairs are sampled at dispatch, at roughly 10 Hz and again at the result. Repeated clock ticks are retained. RMS weights each pair equally.
- These are observations at action return. Controller evaluation may precede the final sample. For instance, the [second offset batch, middle goal](amcl-offset/2/2.30/) has an estimated final distance of 3.22 cm despite a successful action. The [first fixed batch](fixed/1/2.30/) took 63.6 s at this goal, including four controller progress failures before eventual success. All drives are included.

## Rerun in Gazebo

Choose `0.03` and one of `fixed`, `amcl`, `amcl-offset` in the [workflow](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/gazebo.yml). Each invocation runs three targets. In a [configured simulation-only container](../README.md#run-in-a-dedicated-container), the equivalent single-batch command is `bash experiments/gazebo/run.sh "$PWD/new-batch" "$PWD/bench" 0.03 amcl-offset`.

The [manifest](manifest.json) records the [capture revision](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/2827ff27c87e882bb3a02ecf5170ee2166687efa/experiments/gazebo), package versions, action run IDs, SHA-256 digests and counts of the controller log line “Failed to make progress” in budget order. Each condition has only two drives per target. AMCL and the reference share the simulator's world-based odometry, so this comparison excludes cumulative encoder drift. It does not establish a hardware arrival rate or isolate the causal effect of initial bias.
