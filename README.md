# TurtleBot3 · LiDAR, mapping and navigation

[![Laser and map](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/ros.yml/badge.svg)](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/workflows/ros.yml)  [中文实验笔记](PORTFOLIO.md) · [Build and run](#run-in-gazebo) · [ROS test log](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/49080158455)

**Why did a saved map have zero frontiers when the image still showed gray space?** I used a TurtleBot3 Burger in a nine-pillar Gazebo world to study how laser readings become a map, and what changes when Nav2 reloads it.

![The saved nine-pillar map. Orange marks unknown cells sharing an edge with free space. Of 90 connected groups, 73 contain a single cell.](docs/frontiers.svg)

## One image, two interpretations

Both configurations load the same [128 × 123 PGM](maps/my_map.pgm) at 5 cm per cell. I changed only the free-space threshold and compared the offline decoder with the [Humble map server](test/ros_map_smoke.py) cell by cell.

| Map configuration | Free | Occupied | Unknown | Frontier |
| --- | ---: | ---: | ---: | ---: |
| [Original · 0.25](maps/my_map.yaml) | 14,863 | 881 | 0 | 0 |
| [Navigation default · 0.196](maps/my_map_trinary.yaml) | 7,890 | 881 | 6,973 | 130 |

For gray level 205, the [Nav2 trinary reader](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp#L225-L241) computes `1 − 205/255 ≈ 0.19608`. That falls below 0.25, so gray gets labeled free. The lower cutoff keeps it unknown.

The [detector](my_robot/frontiers.py) counts each unknown cell that shares an edge with free space. **129 of 130** also touch an occupied cell. Sending those coordinates straight to Nav2 would put most goals against a wall or a pillar. The [ROS observer](my_robot/exploration_node.py) reports the count. Goal selection and dispatch remain open.

### Reproduce the comparison without ROS

From the repository root, use Python 3.10+ with the standard library.

```bash
python3 -m my_robot.map_report maps/my_map.yaml
python3 -m my_robot.map_report --svg frontiers.svg
python3 -m unittest test.test_frontiers test.test_scan_policy -v
```

## What the robot sees

| [Gazebo · scan rays](screenshots/gazebo.png) | [RViz · map and costs](screenshots/slam_map.png) | [Nav2 · goal feedback](screenshots/navigation.png) |
| --- | --- | --- |
| ![Laser rays interrupted by pillars](screenshots/gazebo.png) | ![Map and local costmap in RViz](screenshots/slam_map.png) | ![Active navigation and localization, feedback reached](screenshots/navigation.png) |

The archived RViz views show `reached` and two panel load errors. They capture a session. Repeated goal success rates and physical robot trials have yet to be measured.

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

**Next experiment** · Compare raw frontier counts with reachable free-space approach points after footprint inflation. Log rejected goals separately from failed navigation attempts.

[Related project · coordinating two rovers in LCOS-R](https://github.com/MTMT0111/lcosr-lunar-construction-system)
