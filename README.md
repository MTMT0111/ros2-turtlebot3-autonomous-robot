# TurtleBot3 · Mapping and navigation in Gazebo

[![Laser and map](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/ros.yml/badge.svg)](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/ros.yml)  [中文实验笔记](PORTFOLIO.md) · [Build and run](#run-in-gazebo) · [ROS test runs](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/ros.yml)

**Can the robot map more in 60 seconds by looking for the edge of the unknown?** In a Gazebo world with staggered corridors, frontier selection added more known area than random reachable goals in **two of three pairs**. On seed **2026** it added more area per metre but finished **1.1925 m² behind** on the clock.

**[Download the 60 s replay](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/raw/main/docs/timed-player.zip)** · [Six drives in CSV](docs/timed.csv) · [Maps, logs and method](experiments/field_logs/corridors/) · [Gazebo run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/53016742675)

![World trajectories over 60 seconds in three pairs. The frontier policy gained 2.36 and 2.81 square metres over random goals on seeds 42 and 314. It fell 1.19 square metres short on seed 2026.](docs/timed.svg)

Open `timed.html` from the ZIP, choose **2026** and jump to **60.00 s**. The frontier drive reached only 18 of the 28 waypoints on its first plan. It spent **46.60 s** commanding turns in place, compared with **34.92 s** for random selection. Dashed lines in the player show the current plan. The maps update at decisions and at the cutoff.

After the same two approach waypoints, each run had 60 simulated seconds, including planning stops and turns. Both policies chose from reachable cells on their own live maps, with 20 cm planning clearance and 1–2.5 m grid paths. All six runs ended mid-plan. Net area counts changes in known SLAM cells, including map revisions. Each seed has just one pair.

Rebuild all three files offline with Python 3.10+ and fresh filenames.

```bash
python -m experiments.field_logs.replay_timed --csv timed.csv --svg timed.svg --zip timed.zip
```

## What changes when we match planned distance?

In the nine-pillar world, picking a viewpoint by how many unknown boundary cells it could see added more known area per metre than choosing by heading in all three pairs. The median difference was **+0.67 m²/m**. The viewpoint strategy took longer in two pairs.

**[Download the offline player](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/raw/main/docs/live-player.zip)** · [Six drives in CSV](docs/live-pairs.csv) · [Maps and raw trajectories](experiments/field_logs/pairs/) · [Gazebo run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52935168686)

![World trajectories in three paired Gazebo trials. Net known area per metre was 1.17 vs 0.79, 1.60 vs 0.66 and 1.68 vs 1.01.](docs/live-pairs.svg)

Extract the ZIP and open `live.html`. For **seed 42**, jump to the heading control’s **Finish** at 82.96 s. The other drive is still moving. At 99.98 s it finishes with 5.305 m² added, against 3.640 m² for the control.

Each pair started at the same spawn and followed two fixed waypoints. After that, the control matched the two planned grid distances on its own live maps. Actual travel differed by up to 12.2 cm. Initial map coverage also varied. All three controls approached the same wall, limiting what this comparison says about other layouts and policies.

Rebuild the results with Python 3.10+ and its standard library. Use new output filenames.

```bash
python -m experiments.field_logs.replay_pairs --csv results.csv --svg routes.svg
python -m experiments.field_logs.player live.html
```

## How close is a successful Nav2 arrival?

**Nav2 reported success on all 18 drives.** In 8 of the 12 drives using AMCL, the world-referenced position at action return was more than 3 cm from the target. The six fixed-alignment controls all finished within 3 cm.

![World distance and estimated distance at action return, with two runs per goal. Zero, three and five runs beyond 3 cm across three localization conditions.](docs/endpoint-errors.svg)

The same TurtleBot3 Burger visited three targets twice per condition at a 3 cm XY tolerance. At the farthest goal in one run, the AMCL-based estimate was **2.83 cm** from the goal. The Gazebo reference was **6.49 cm** away. The two positions were **8.99 cm** apart. The initial estimate, endpoint distance and action status answer different questions.

[All 18 drives and replay commands](experiments/gazebo/captures/) · [Error over time](docs/amcl-offset.svg) · [AMCL client](experiments/gazebo/trial.py)

## Does arriving preserve the view?

In a separate fixed-alignment experiment, Nav2 reported success for all 12 trips. At the farthest target in the first batch, the TurtleBot3 Burger was 9.19 cm away when the action finished in Gazebo. Its endpoint cell had a line of sight to just **12 of the 17** planned frontier cells. Tightening the XY tolerance from 10 to 3 cm brought it into the intended cell, adding 2.3 s of simulation time.

![Gazebo odometry on the nine-pillar map at 10 cm XY tolerance. Rings locate the three goals and dots mark the observed endpoints.](docs/gazebo.svg)

| Grid budget | Planned view | 10 cm · endpoint view / time | 3 cm · endpoint view / time |
| --- | ---: | ---: | ---: |
| 1.25 m | 9 | 7 cells / 9.9 s | 9 cells / 11.8 s |
| 2.30 m | 14 | 9 cells / 15.8 s | 10 cells / 18.1 s |
| 4.30 m | 17 | 12 cells / 21.0 s | 17 cells / 23.3 s |

The table shows the first batch. In a [second batch](https://github.com/MTMT0111/nav2-run-bench#repeat-on-the-published-workflow), all six endpoints fell in their corresponding cells again. At the farthest goal, the tighter run took 2.1 s longer. Two drives per combination give limited evidence about variability.

The budget selects a goal. Nav2 plans the actual drive. Each run starts in a fresh simulator with a fixed map alignment and world-referenced odometry. The view counts use the **center of the cell** containing the latest measured pose. They estimate visibility on a saved grid. No new map data was collected.

[3 cm map](docs/gazebo-3cm.svg) · [Run protocol and raw logs](experiments/gazebo/) · [10 cm run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52521223461) · [3 cm run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52522224902)

## Can the robot pick its next viewpoint from a live map?

After two fixed waypoints in Gazebo, the robot chose where to go twice using the latest SLAM Toolbox grid at each stop. The next snapshots classified **13 of 13** and then **19 of 19** targeted unknown cells as free. Known area grew by **6.20 m²** across the two legs, including updates along the route and expansion of the grid.

![Three map snapshots, two proposed grid paths and the frontier labels at the next stops](docs/exploration.svg)

[Reproduce the experiment](experiments/field_logs/#explore-from-live-maps) · [Maps, waypoints and world poses](experiments/field_logs/online/) · [Gazebo run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52589247112)

## How much did the live map grow?

On a separate Gazebo circuit, SLAM Toolbox marked **2,900 more cells** as known between two snapshots, a net gain of 7.25 m² including map expansion. The circuit used world odometry for steering and mapping. Three routes also recorded wheel angles alongside the world poses for offline drift checks.

[Reproduce the drives](experiments/field_logs/) · [Inspect the changed cells](https://github.com/MTMT0111/slam-map-diff) · [Replay wheel odometry](https://github.com/MTMT0111/odom-drift-lab)

## Two ways to reuse the logs and map

- [Robot Sensor Fusion](https://github.com/MTMT0111/robot-sensor-fusion) uses a [separate capture](experiments/field_logs/#wheel-and-gyro-replay). On that circuit, losing gyro data for ten seconds in replay increased the filter's XY RMSE from 8.04 cm to 1.46 m.
- [Multi-robot task allocation](https://github.com/MTMT0111/multi-robot-task-allocation) turns the original trinary map into a service grid and replays three simulated robots moving through it. Compare completion times and the closest pass under different coordination rules.

## How were the targets chosen?

On this saved TurtleBot3 Burger map, 129 of 130 frontier cells touch obstacles. An [offline search](my_robot/viewpoints.py) finds a free cell with a clear line of sight to **17** of them.

![A 4.30 m four-connected path around the pillars. Orange rays reach 17 frontier cells from one viewpoint.](docs/viewpoint.svg)

### Try it without ROS

From the repository root, use Python 3.10+ with the standard library. Give each plot a new filename.

```bash
python3 -m my_robot.view_report --start 25 50 --radius 0.15 --range 0.60 --svg route.svg
python3 -m my_robot.view_report --range 0.20
```

The start is a chosen grid cell, indexed from the bottom left. The disk radius and omnidirectional viewing range are experiment settings. Both runs use the [same map](maps/my_map_trinary.yaml). At 5 cm per cell the best long-range view lies **86 steps** away at (79, 18).

| View range | Reachable centers with a view | Frontier cells visible across all views | Best single view |
| --- | ---: | ---: | ---: |
| 0.60 m | 4,880 | 130 | 17 |
| 0.20 m | 78 | 77 | 1 |

The disk must fit entirely inside known free space. A four-neighbor breadth-first search finds reachable centers. Each sight line may touch unknown space only at its destination. Both cells beside a corner crossing must be free. Ties favor the shortest grid path, then the lowest row-major index.

The [JSON report](my_robot/view_report.py) distinguishes blocked views from views in disconnected areas. An empty result has `best: null`. The [ROS test](test/ros_map_smoke.py) compares the offline result against the same search on Nav2's published grid. This checks map loading and geometry. The tool sends no motion commands and makes no prediction about actual scan returns.

## What if travel is limited?

With a **2.30 m** limit, the best view still covers **14 cells**. Getting the last three takes another 2.00 m of grid travel. The search computes the following choices in one pass at 60 cm viewing range.

| Travel limit | Shortest path to best view | Cell | Frontiers in view |
| ---: | ---: | --- | ---: |
| 0 m | 0 m | (25, 50) | 1 |
| 2.00 m | 1.25 m | (32, 32) | 9 |
| 2.30 m | 2.30 m | (32, 89) | 14 |
| 4.30 m | 4.30 m | (79, 18) | 17 |

```bash
python3 -m my_robot.view_report --max-path 2.00 --goals candidates.jsonl --svg limited.svg
# Optional, with nav2-run-bench cloned next to this repository
python3 ../nav2-run-bench/nav_bench.py candidates.jsonl
```

`tradeoffs` lists every increase in best coverage over all distances. The limit applies to the selected path and exported goals. A relative tolerance of 1e-7 accounts for ROS map resolution rounding. Counts for all reachable cells remain unchanged.

The export converts cell centers to metres using the YAML origin and yaw. It contains nine **unexecuted** goal templates at 2 m, including the starting cell. [Nav2 Run Bench](https://github.com/MTMT0111/nav2-run-bench) should mark all nine incomplete. Keep these template rows separate from measured trials. Capture new goal IDs, timestamps, acceptance and results from an actual client for evaluation.

## Why did the original map show zero frontiers?

I used a TurtleBot3 Burger in a nine-pillar Gazebo world to study how laser readings become a map and what changes when Nav2 reloads it.

![The saved nine-pillar map. Orange marks unknown cells sharing an edge with free space. Of 90 connected groups, 73 contain a single cell.](docs/frontiers.svg)

Both configurations load the same [128 × 123 PGM](maps/my_map.pgm) at 5 cm per cell. I changed only the free-space threshold and compared the offline decoder with the [Humble map server](test/ros_map_smoke.py) cell by cell.

| Map configuration | Free | Occupied | Unknown | Frontier |
| --- | ---: | ---: | ---: | ---: |
| [Original · 0.25](maps/my_map.yaml) | 14,863 | 881 | 0 | 0 |
| [Navigation default · 0.196](maps/my_map_trinary.yaml) | 7,890 | 881 | 6,973 | 130 |

For gray level 205, the [Nav2 trinary reader](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp#L225-L241) computes `1 − 205/255 ≈ 0.19608`. That falls below 0.25, so gray gets labeled free. The lower cutoff keeps it unknown.

The [detector](my_robot/frontiers.py) counts each unknown cell that shares an edge with free space. The [live ROS observer](my_robot/exploration_node.py) reports that count. Viewpoint selection runs offline.

### Reproduce the comparison without ROS

```bash
python3 -m my_robot.map_report maps/my_map.yaml
python3 -m my_robot.map_report --svg frontiers.svg
for suite in frontiers viewpoints scan_policy; do
  python3 -m unittest discover -s test -p "test_$suite.py" -v
done
```

## What the robot sees

| [Gazebo · scan rays](screenshots/gazebo.png) | [RViz · map and costs](screenshots/slam_map.png) | [Nav2 · goal feedback](screenshots/navigation.png) |
| --- | --- | --- |
| ![Laser rays interrupted by pillars](screenshots/gazebo.png) | ![Map and local costmap in RViz](screenshots/slam_map.png) | ![Active navigation and localization, feedback reached](screenshots/navigation.png) |

The archived RViz views show `reached` and two panel load errors. The repeated drives above ran in simulation. Physical robot performance remains untested.

**A second coordinate check.** The [Burger model](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/humble/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf#L145-L151) starts its scan at zero. Taking the middle reading for “forward” would point behind the robot. The [steering policy](my_robot/scan_policy.py) now computes each beam's angle and wraps it around zero. [Tests](test/test_scan_policy.py) put the same obstacle into scans starting at 0° and −180° and check for the same turn.

## Run in Gazebo

Target environment: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic and TurtleBot3 Burger. [Install dependencies and build the package](docs/environment.md). Source your workspace in each terminal.

| Phase | Command |
| --- | --- |
| Start the world | `ros2 launch my_robot sim.launch.py` |
| Map with Cartographer | `ros2 launch my_robot slam.launch.py` and drive with `ros2 run turtlebot3_teleop teleop_keyboard` |
| Navigate on the saved map | Stop mapping and teleop, keep Gazebo open, then run `ros2 launch my_robot nav.launch.py` |
| Inspect the loaded grid | `ros2 run my_robot exploration_node` |

For a **separate** reactive driving trial, run `ros2 run my_robot avoid_obstacle` with Gazebo alone. Use one velocity publisher at a time. The controller assumes a forward-aligned scan frame and makes local decisions without a planner.

TurtleBot3 provides the simulated platform. Cartographer builds the map and Nav2 handles localization and planning. This package supplies the [launch files](launch/), [laser controller](my_robot/avoid_obstacle.py), map analysis and [ROS integration checks](.github/workflows/ros.yml).

[Related project · coordinating two rovers in LCOS-R](https://github.com/MTMT0111/lcosr-lunar-construction-system)
