# 单车实验笔记 · 到达目标后，还能看见多少边界？

[English](README.md) · [运行指南](docs/environment.md) · [Humble 验证日志](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/49080158455)

TurtleBot3 在 Gazebo 中跑了三处观测点，每处分别用 10 厘米、3 厘米的平面到点容差各跑一次。六次 Nav2 都返回成功。最远的目标在第一组偏了 9.19 厘米，终点所在格只能看到计划中 17 个边界格里的 12 个。

![10 厘米容差下，菱形标记起点，空心圆是目标，实心圆是动作返回时观测到的终点](docs/gazebo.svg)

| 选点预算 | 计划可见格 | 10 厘米容差 · 终点可见格 / 误差 / 用时 | 3 厘米容差 · 终点可见格 / 误差 / 用时 |
| --- | ---: | ---: | ---: |
| 1.25 米 | 9 | 7 格 / 7.73 厘米 / 9.9 秒 | 9 格 / 1.72 厘米 / 11.8 秒 |
| 2.30 米 | 14 | 9 格 / 7.78 厘米 / 15.8 秒 | 10 格 / 2.58 厘米 / 18.1 秒 |
| 4.30 米 | 17 | 12 格 / 9.19 厘米 / 21.0 秒 | 17 格 / 2.27 厘米 / 23.3 秒 |

**第二个目标最值得复查。** 收紧容差后，终点仍在目标下方一格。按这个格子的中心重算，能看到 10 格，其中 9 格与原计划重合。地图每格宽 5 厘米，靠近格子边界时，几毫米的位置变化就可能改变结果。

上表是首批结果。随后在主分支[复跑了六次](https://github.com/MTMT0111/nav2-run-bench/blob/main/README.zh-CN.md#主分支复跑)，均返回成功，终点都落在与首批对应的格子里。最远目标的误差从 9.37 厘米降到 2.26 厘米，用时增加 2.1 秒。每种组合只有两次观测，仍不足以估计长期稳定性。

每次重新启动仿真，从同一起点出发。预算只用于选点，实际路线由 Nav2 规划。使用仿真世界位姿和固定坐标变换，未引入 AMCL 定位误差。时间为仿真时间，可见格来自保存地图的几何计算，未测量新增建图面积，也未测试实车。

[3 厘米轨迹](docs/gazebo-3cm.svg) · [两组原始记录与复现方法](experiments/gazebo/) · [10 厘米运行](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52521223461) · [3 厘米运行](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52522224902)

## 为什么地图上的未知区域消失了？

在 Gazebo 柱阵场景里，我用 Cartographer 建图，保存地图后交给 Nav2 做定位和导航。复查结果时，地图图像里围墙外侧明明留着大片灰色，按原来的 YAML 读回去，未知格却是 **0**。

![九根柱子、外墙与橙色边界，右侧显示边界连通分组](docs/frontiers.svg)

## 把图像和参数拆开检查

固定 [PGM](maps/my_map.pgm)、原点、分辨率和占用阈值，分别加载两份 YAML。读入后用同一个[四邻域函数](my_robot/frontiers.py)统计与空闲格共边的未知格。对每个格子只计一次，包含地图边缘，斜对角接触不计入。

| 配置 | 空闲格 | 占用格 | 未知格 | 其中的边界格 |
| --- | ---: | ---: | ---: | ---: |
| [原始阈值 0.25](maps/my_map.yaml) | 14,863 | 881 | 0 | 0 |
| [新阈值 0.196](maps/my_map_trinary.yaml) | 7,890 | 881 | 6,973 | 130 |

[Nav2 保存地图](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp#L465-L476)时会用灰度 205 表示未知或介于阈值之间的格子。[读回时](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp#L225-L241)，这里的 `negate` 为 0，灰度 205 对应的占用值约为 0.19608，低于原先的 0.25。调整后保留了这部分未知区域。地图原件没有改动。

[集成测试](test/ros_map_smoke.py)分别启动两次 Nav2 地图服务器，等服务器激活后再订阅地图，核对尺寸、三类格子数量和全部 15,744 格的顺序与取值。离线结果与服务器一致。这项检查只针对保存的地图，在线建图期间的概率值可能不同。

## 130 个格子中，哪些值得去？

边界按共边关系连成 90 组，其中 73 组仅有一格。130 格中又有 129 格贴着障碍物。如果车始终停在空闲区，最多能从同一个位置看见多少个边界格？

![青色路线从左侧起点出发，到橙色观察点后能看到 17 个边界格](docs/viewpoint.svg)

用 Python 3.10 以上版本在仓库根目录运行。坐标从地图左下角的 (0, 0) 开始，起点、圆盘半径和全向观察距离都是本次实验的设定。

```bash
python3 -m my_robot.view_report --start 25 50 --radius 0.15 --range 0.60 --svg route.svg
python3 -m my_robot.view_report --range 0.20
```

[离线搜索](my_robot/viewpoints.py)剔除圆盘会碰到障碍、未知区或地图外缘的位置，按四邻域从起点广度优先搜索，得到 5,744 个可达中心。视线只能在终点进入未知格，经过格角时两侧都要空闲。先按可见边界格数排序，再选路程短的，最后按行优先索引打破平局。

| 观察距离 | 至少能看到一格的可达位置 | 所有位置合计能看到的不同边界格 | 单点最多 |
| --- | ---: | ---: | ---: |
| 0.60 米 | 4,880 | 130 | 17 |
| 0.20 米 | 78 | 77 | 1 |

第一组的最佳位置是 (79, 18)，网格路径长 86 步，共 4.30 米。缩短观察距离之后，有 53 个边界格找不到符合净空要求的观察点。[输出](my_robot/view_report.py)把这类情况与有观察点但路径不通分开记录。[测试](test/test_viewpoints.py)覆盖窄通道、遮挡和无可用观察点等情形。

这条路径来自静态地图计算。当前 ROS 节点只报告计数。Nav2 是否接受目标、机器人能否到达，以及一次扫描实际揭示多少未知格，仍需在仿真中分别验证。

## 多走两米，能多看到多少格？

固定观察距离为 0.60 米。从起点能看见 1 格，走 1.25 米能看到 9 格。走到 (32, 89) 需要 2.30 米，可以看到 14 格。把路程增加到 4.30 米，最多再多看 3 格。每个数字对应一个观察点，沿途看到的格子没有累加。

```bash
python3 -m my_robot.view_report --max-path 2.00 --goals candidates.jsonl --svg limited.svg
```

程序先计算每个位置的最短路程，只保留比所有更短路径看得更多的选项。相同路程和覆盖量只留一个。报告中的 `tradeoffs` 列出完整的 15 个选项，导出文件只保留满足预算的 9 个。

目标坐标按地图原点和偏航角转换到米。把这个文件交给 [Nav2 Run Bench](https://github.com/MTMT0111/nav2-run-bench)，九个候选目标都应标为记录不全，因为没有任何执行事件。真实试验应另行记录每次调度的时间、编号、回执和结果。

## 用同一障碍物检查激光方向

[旧实现](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/blob/6e729fb194ba94b290b07da826d61750c781e6c8/my_robot/avoid_obstacle.py)取扫描数组中点。[Burger 仿真模型](https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/humble/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf#L145-L151)从 0 弧度开始扫描，中点接近正后方。现在按 [LaserScan 定义](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/LaserScan.msg)计算每束光的角度，并把跨过 0° 的前方扇区连起来。

| 合成输入 | 实际检查 |
| --- | --- |
| 正前方 0.4 m，左侧余量更大 | 线速度归零，向左转 0.4 rad/s |
| 前方 2.0 m | 直行 0.12 m/s |
| 停止发布扫描 | 约 0.5 秒后由定时器发出零速度 |
| 将扫描起点从 0° 改为 −180°，同步滚动数据 | 转向保持一致 |

前三项通过 [ROS 话题测试](test/ros_scan_smoke.py)检查，最后一项由[单元测试](test/test_scan_policy.py)检查。仿真控制器假定雷达朝向与底盘一致，单个扇区的最近读数容易受离群点影响。

## 原始仿真记录

| Gazebo 柱阵与激光束 | RViz 地图与代价层 | Nav2 反馈 |
| --- | --- | --- |
| ![柱阵场景](screenshots/gazebo.png) | ![地图与代价层](screenshots/slam_map.png) | ![导航面板](screenshots/navigation.png) |

两张 RViz 图都来自导航视图。左侧能看到导航和定位为 active、反馈为 reached，右侧 Docking 和 Selector 插件加载报错。历史截图无法确定多次到点成功率、轨迹误差或实车表现。
