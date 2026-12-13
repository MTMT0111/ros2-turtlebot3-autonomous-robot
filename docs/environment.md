# TurtleBot3 · Build and run / 仿真复现

[Project](../README.md) · [中文实验笔记](../PORTFOLIO.md) · [ROBOTIS simulation guide](https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/)

Target Ubuntu 22.04 with [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), Gazebo Classic 11 and a graphical session. Run these commands in Bash. The offline map comparison in the README needs only Python 3.10+.

## Install and build

```bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions ros-humble-gazebo-ros-pkgs \
  ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-teleop \
  ros-humble-turtlebot3-cartographer ros-humble-turtlebot3-navigation2 \
  ros-humble-cartographer-ros ros-humble-navigation2 ros-humble-nav2-bringup
mkdir -p ~/ros2_ws/src
git clone https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot.git ~/ros2_ws/src/my_robot
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select my_robot --symlink-install
```

Source the workspace **in each terminal**. 每个新终端先加载环境。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
export TURTLEBOT3_MODEL=burger
```

## Check the nodes without the GUI

These tests use private ROS topics. The second starts a real Nav2 map server for each YAML, then subscribes after activation. It checks all cells and exits.

```bash
cd ~/ros2_ws/src/my_robot
python3 test/ros_scan_smoke.py
python3 test/ros_map_smoke.py
```

## 1 · Build a map / 建图

Run each foreground process in its own terminal. Drive around the pillars so Cartographer sees both sides. 首次建图时分别启动仿真、建图和遥控。

```bash
# Terminal 1
ros2 launch my_robot sim.launch.py
# Terminal 2
ros2 launch my_robot slam.launch.py
# Terminal 3
ros2 run turtlebot3_teleop teleop_keyboard
```

Alternatively, `ros2 launch my_robot system.launch.py` starts simulation and SLAM together. Stop that combined launch and restart the simulation alone before navigation.

Use a fresh output directory to keep the supplied map intact. 在第四个终端保存本次地图，记下打印出的路径。

```bash
cd ~/ros2_ws
out=$(mktemp -d "$PWD/map-XXXXXX")
ros2 run nav2_map_server map_saver_cli -f "$out/session"
echo "$out/session.yaml"
```

## 2 · Localize and navigate / 定位与导航

Keep Gazebo running. Stop SLAM and teleop. Select **one** launch below. The default uses [my_map_trinary.yaml](../maps/my_map_trinary.yaml) from the installed package. For your own map, supply the absolute path printed above from the same shell.

```bash
ros2 launch my_robot nav.launch.py
# Alternative in the terminal where you saved the map
# ros2 launch my_robot nav.launch.py map:="$out/session.yaml"
```

In RViz, set the starting pose and heading with **2D Pose Estimate**. Check that the scan aligns with the walls. Pick a free cell away from obstacles with **Nav2 Goal**. Observe the result and any recoveries. 先对齐激光与墙面，再发目标。节点激活只说明导航服务已就绪，仍需检查实际到点结果。

| Check | Expected observation |
| --- | --- |
| `ros2 topic hz /scan` and `ros2 topic hz /odom` | Continuous updates while simulation runs |
| `ros2 lifecycle get /bt_navigator` | `active` after Nav2 starts |
| `ros2 run my_robot exploration_node` | On the supplied default map, `128x123` and `frontier cells=130` |

The observer requests transient-local durability for saved maps. For a volatile live publisher, use `ros2 run my_robot exploration_node --ros-args -p transient_local:=false`. Check the publisher with `ros2 topic info /map -v`.

## 3 · Separate laser trial / 独立避障测试

Run `ros2 run my_robot avoid_obstacle` with Gazebo alone. Check `ros2 topic info /cmd_vel -v` for competing velocity publishers. Do not run teleop, `move_robot` or Nav2 at the same time.

The [controller](../my_robot/scan_policy.py) takes the nearest valid return in ±15° sectors around 0° and ±90°. A front return below 0.70 m triggers a turn, with right turns on ties. Missing front data yields a stop, as do missing side returns when a turn is needed. A timer sends zero velocity if the scan stream goes quiet for 0.5 s while the node is running. This reactive demonstration assumes a forward-aligned laser.

## Scope

[CI](../.github/workflows/ros.yml) checks Python logic, ROS message exchange, installed files and Nav2 map loading. The graphical Gazebo and RViz workflow above is a manual exercise. To compare trips, record start and goal poses, final action status, elapsed time, recoveries and odometry for each run.
