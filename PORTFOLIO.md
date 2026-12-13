# 单车实验笔记 · 为什么地图上的未知区域消失了？

[English](README.md) · [运行指南](docs/environment.md) · [Humble 验证日志](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/49080158455)

在 Gazebo 柱阵场景里，我用 Cartographer 建图，保存地图后交给 Nav2 做定位和导航。复查结果时，有个细节让我停了下来。地图图像里，围墙外侧明明留着大片灰色，按原来的 YAML 读回去，未知格却是 **0**。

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

边界按共边关系连成 90 组，其中 73 组仅有一格。130 格中又有 129 格贴着障碍物。柱子边缘的零碎未知格就能贡献很多计数，因此我把边界统计留作观察量。下一步可以从每组附近的空闲区选候选点，检查车身膨胀后的净空，再交给规划器验证可达性。当前节点没有自动发目标。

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
