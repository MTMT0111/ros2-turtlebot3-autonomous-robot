# Twelve drives to three viewpoints

This experiment uses fixed map alignment. For the independent 18-drive localization comparison, see [AMCL captures](captures/).

Does a successful Nav2 action put the robot in the cell that made the goal attractive?

| XY tolerance | Workflow | Capture | Map | Cell scores |
| --- | --- | --- | --- | --- |
| 10 cm | [52521223461](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52521223461) · [source](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/0a5572a09d95d8152b59adcd522de5891469e930/experiments/gazebo) | [476 events](https://github.com/MTMT0111/nav2-run-bench/blob/95cb0b69c2662e9db2c25b73773d4f593f357ad5/examples/gazebo.jsonl) | [Map](../../docs/gazebo.svg) | [JSON](../../docs/gazebo-views.json) |
| 3 cm | [52522224902](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52522224902) · [source](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/da27b7b4635c5c5a02657534a44f8466f6d5d945/experiments/gazebo) | [541 events](https://github.com/MTMT0111/nav2-run-bench/blob/95cb0b69c2662e9db2c25b73773d4f593f357ad5/examples/gazebo-3cm.jsonl) | [Map](../../docs/gazebo-3cm.svg) | [JSON](../../docs/gazebo-3cm-views.json) |

![Three measured paths with 3 cm XY tolerance](../../docs/gazebo-3cm.svg)

## What changed at the endpoint in the first batch?

Both settings returned success for each of the three goals. Each row below is one drive. The grid budget names a target selected before dispatch. The sampled distance includes the observed start and the latest odometry measurement at action completion.

| Budget | XY tolerance | Sampled distance | Sim time | XY error | Result cell | Visible there | Also in plan |
| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: |
| 1.25 m | 10 cm | 1.005 m | 9.9 s | 7.73 cm | (32, 33) | 7 | 7 of 9 |
| 1.25 m | 3 cm | 1.064 m | 11.8 s | 1.72 cm | (32, 32) | 9 | 9 of 9 |
| 2.30 m | 10 cm | 2.041 m | 15.8 s | 7.78 cm | (32, 87) | 9 | 8 of 14 |
| 2.30 m | 3 cm | 2.109 m | 18.1 s | 2.58 cm | (32, 88) | 10 | 9 of 14 |
| 4.30 m | 10 cm | 3.416 m | 21.0 s | 9.19 cm | (77, 19) | 12 | 12 of 17 |
| 4.30 m | 3 cm | 3.497 m | 23.3 s | 2.27 cm | (79, 18) | 17 | 17 of 17 |

The middle target illustrates a limitation of the metric. Its tighter run ended at y = 1.91917 m, **less than 1 mm** short of the row boundary at 1.920 m. A tiny difference can change the cell used for scoring. Treat the counts as a sensitivity check on the discrete plan.

[Visibility](visibility.py) projects the last measured result position into the saved grid, then scores the **cell center** with the original 0.60 m omnidirectional sight test. “Also in plan” counts common frontier IDs. Missing results with no measured pose and endpoints outside the planner's reachable cells have no visibility score. The simulation did not measure new map coverage or validate scan returns.

## Repeat on main

The [10 cm run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52543171527) and [3 cm run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52543179328) used [the same client revision](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/4d843fc6e55762bd5389893189ff72fb30a4bf87/experiments/gazebo) and the same per-condition world and parameter files as before. All six actions succeeded again. Each observed endpoint mapped to the same cell as its counterpart in the table. The additional time at 3 cm was 2.0, 2.6 and 2.1 s respectively.

[Repeat events at 10 cm](https://github.com/MTMT0111/nav2-run-bench/blob/cb2ce42820401ae79c969fe5ed19c36e86623e1d/examples/repeat-10cm.jsonl) · [Repeat events at 3 cm](https://github.com/MTMT0111/nav2-run-bench/blob/cb2ce42820401ae79c969fe5ed19c36e86623e1d/examples/repeat-3cm.jsonl) · [All four captures and package versions](https://github.com/MTMT0111/nav2-run-bench/blob/cb2ce42820401ae79c969fe5ed19c36e86623e1d/examples/gazebo-runs.json)

## Replay without ROS

Run these commands from the root of this repository. Python 3.10+ is sufficient. Clone the evaluator into a fresh directory and use the same revision as [CI](../../.github/workflows/ros.yml).

```bash
git clone https://github.com/MTMT0111/nav2-run-bench.git bench
git -C bench checkout --detach cb2ce42820401ae79c969fe5ed19c36e86623e1d
for capture in gazebo gazebo-3cm repeat-10cm repeat-3cm; do
  python3 bench/nav_bench.py "bench/examples/$capture.jsonl" --compare-goals \
    --svg "$capture-routes.svg" > "$capture.json"
  python3 -m experiments.gazebo.overlay "$capture.json" "$capture-map.svg"
  python3 -m experiments.gazebo.visibility "$capture.json"
done
```

Use fresh SVG names on each replay. [Capture metadata](https://github.com/MTMT0111/nav2-run-bench/blob/95cb0b69c2662e9db2c25b73773d4f593f357ad5/examples/gazebo-runs.json) includes SHA-256 checksums, selected package versions, source commits, terminal odometry stamps, sensor counts and the action UUIDs. The files above contain the original combined JSONL streams from the two jobs. The first two captures used [this version of the action adapter](https://github.com/MTMT0111/nav2-run-bench/blob/d38695f3d4abd4009047b7ff834bc1b6c9847440/nav2_events.py).

## Run a new simulation

Use [Gazebo navigation trials](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/gazebo.yml) on `main` and select either XY tolerance with `fixed` localization. The [workflow](../../.github/workflows/gazebo.yml) installs dependencies on a fresh ROS 2 Humble Jammy container. To reproduce there manually, install the same packages as the workflow, clone the evaluator as above, and run the following in an isolated simulation environment without a physical robot.

```bash
source /opt/ros/humble/setup.bash
mkdir -p trials
bash experiments/gazebo/run.sh "$PWD/trials/standard" "$PWD/bench" 0.10
bash experiments/gazebo/run.sh "$PWD/trials/tighter" "$PWD/bench" 0.03
```

Each invocation needs a new output directory. The job retains the `gazebo-trials` artifact for 14 days. It includes per-goal logs and parameters, events, a report, both plots and visibility scores. New runs can vary with scheduling and installed package versions.

### Controls and measurements

- [Scene generation](scene.py) uses the installed [Burger](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/humble/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf) and [nine-pillar world](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/humble/turtlebot3_gazebo/models/turtlebot3_world/model.sdf), a local floor and Gazebo Classic seed 42. Each goal gets a fresh server, ROS domain and Nav2 stack. Start and target yaw are zero.
- The [drive plugin](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_diff_drive.cpp#L563-L585) supplies world-referenced odometry. A fixed translation of (+2.0, +0.5) m places the starting point at (0.005, −0.005) m on [the trinary map](../../maps/my_map_trinary.yaml). The client checks fresh scan and odometry messages, initial position and TF agreement before sending the goal. AMCL and online SLAM are disabled. The transform is specific to this map and scene.
- The two recorded [Nav2 parameter sets](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml) differed only in the XY tolerances of the general goal checker and DWB controller. Both used a 0.15 m disk radius, 0.20 m/s maximum forward speed and 0.20 rad yaw tolerance. The global planner disallowed unknown space.
- The [client](trial.py) records dispatch, acceptance and terminal status using simulation time. Paths join positions sampled every 0.10 s from the latest available odometry. Nav2 feedback is counted separately. The last odometry header was 34–92 ms ahead of the latest client clock tick in the six drives of the first batch. Neither the path length nor the final XY error measures localization accuracy. The 3 cm job also saved the per-sample header stamps.
- A 90 s simulation deadline records a client timeout and requests cancellation. Wall-time startup and infrastructure failures fail the job. Two earlier setup runs stopped before dispatch during [controller activation](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52519204009) and [DDS participant allocation](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52520566793). Both produced zero navigation attempts. All twelve dispatched goals are included across the four captures.

Two drives per setting and goal cannot establish a general success rate. Larger trials, pose estimation errors and hardware evaluation remain open.
