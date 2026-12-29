# TurtleBot3 wheel and world logs

These are **Gazebo Classic simulations** of a TurtleBot3 Burger in the nine-pillar world. Each folder contains four unchanged files from the `field-logs` artifact. The [manifest](manifest.json) records their SHA-256 digests and the digest of the original aligned output.

| Route | Wheel rows | World rows | Aligned pairs | GitHub Actions | Recorder |
| --- | ---: | ---: | ---: | --- | --- |
| [Calibration](calibration/) | 2,530 | 2,531 | 2,530 | [52573198372](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52573198372) | [5c00d19](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/experiments/field_logs) |
| [Evaluation](evaluation/) | 4,998 | 4,987 | 4,987 | [52573198372](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52573198372) | [5c00d19](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/experiments/field_logs) |
| [Validation](validation/) | 4,792 | 4,793 | 4,792 | [52574900118](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52574900118) | [a85da64](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/a85da645f973a0260252c90f1fa13d4f355378a1/experiments/field_logs) |

## Rebuild the three example CSVs

From the repository root, use Python 3.10+ with the standard library.

```bash
python3 -m experiments.field_logs.rebuild out/odometry
```

The [rebuild tool](../rebuild.py) checks the archive, runs the [original alignment](../record.py) and verifies byte equality by digest before writing `calibration.csv`, `evaluation.csv` and `validation.csv`. It refuses to overwrite any destination. These are the [Odom Drift Lab inputs](https://github.com/MTMT0111/odom-drift-lab/tree/main/examples).

- `joints.csv` records the left and right wheel angles in radians. `world.csv` records the simulator's world-frame position in metres and yaw in radians. Both use simulated nanosecond timestamps.
- `commands.csv` records requested forward and angular speeds. `summary.json` records waypoints, arrivals, alignment counts and any map metadata. The controller used world poses to steer.
- Alignment unwraps wheel angles and keeps wheel timestamps inside the shared interval. All 12,309 pairs have exact timestamp matches. No world interpolation was needed. The simulated world pose is a reference for assessing wheel integration, independent of map registration.

For running the simulator again, see [capture instructions](../README.md). Rebuilding these stored measurements is deterministic. New drives can differ in timing.
