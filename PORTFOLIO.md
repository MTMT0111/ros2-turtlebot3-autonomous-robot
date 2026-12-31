# TurtleBot3 单车实验笔记 · 在线建图与导航

[English](README.md) · [运行指南](docs/environment.md) · [Humble 验证日志](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/49080158455)

**同样给 60 秒，优先探索已知和未知区域的边界，能多探明多少地方？** 在新增的交错走廊地图里，前沿选点在三组 Gazebo 配对仿真中有两组领先。种子 **2026** 这组恰好说明了时间成本。前沿选点每米探明的面积更大，但到时比随机可达点组**少了 1.1925 平方米**。

**[下载 60 秒双语回放](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/raw/main/docs/timed-player.zip)** · [六趟结果](docs/timed.csv) · [地图、轨迹与复现说明](experiments/field_logs/corridors/) · [Gazebo 运行记录](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/53016742675)

![三组等时仿真。蓝色实线为前沿选点，橙色虚线为随机可达点。种子 42、314、2026 下两组净增已知面积之差分别为正 2.36、正 2.81、负 1.1925 平方米。](docs/timed.svg)

解压后打开 `timed.html`，点右上角的“中文”，选 **2026**，再点 **60.00 s**。前沿组首条路线的拐点和终点共 28 个，截止时只到达了其中 18 个。它有 **46.60 秒**发出原地转向指令，随机组为 **34.92 秒**。播放器里的虚线表示当次规划，实线表示实际走过的路径。地图只在选点和计时结束时更新。

两组先走相同的两个固定目标，再给各自 60 秒仿真时间，停车规划和转向都计时。候选点来自各自的实时地图，规划要求沿途 20 厘米半径内均为已知空地，最短网格路径长 1 至 2.5 米。六趟都在途中到时截断。面积按 SLAM 已知格数净变化计算，包含地图修正的影响。每个种子仅一组配对。

在仓库根目录用 Python 3.10 以上版本离线复算，三个输出文件请使用新文件名。

```bash
python -m experiments.field_logs.replay_timed --csv timed.csv --svg timed.svg --zip timed.zip
```

## 如果给定相同的规划距离呢？

在九柱地图的三组 Gazebo 配对仿真中，优先选择能看到更多未知边界格的地点，每米新增的已知面积都高于按当前朝向选点的对照组。三组差值的中位数为 **+0.67 平方米/米**。其中两组边界选点耗时更长。

**[下载离线回放](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/raw/main/docs/live-player.zip)** · [六趟结果](docs/live-pairs.csv) · [地图和原始轨迹](experiments/field_logs/pairs/) · [Gazebo 运行记录](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52935168686)

![三次仿真中蓝色实线代表边界选点，橙色虚线代表朝向对照。每米新增已知面积分别为 1.17 对 0.79、1.60 对 0.66、1.68 对 1.01 平方米。](docs/live-pairs.svg)

解压并打开 `live.html`，点右上角的“中文”。选种子 **42**，点击朝向对照下的“终点”，时间轴会跳到 82.96 秒。此时另一辆车仍在行驶。到 99.98 秒，它一共探明了 5.305 平方米，对照组为 3.640 平方米。

每组两次仿真使用同一起点和前两个固定目标。随后边界策略连续选两站，对照组在自己的实时地图上逐段匹配相同网格步数，选择沿当前朝向投影最大的可达点。实测里程最多相差约 12.2 厘米，起始地图最多相差 160 个已知格。三次对照都走到了同一侧墙边，第二段只能选到车头后方的目标。这组结果仅适用于该仿真场景与对照规则。

在仓库根目录用 Python 3.10 以上版本的标准库复算。请使用新文件名。

```bash
python -m experiments.field_logs.replay_pairs --csv results.csv --svg routes.svg
python -m experiments.field_logs.player live.html
```

## Nav2 报告成功时，车离目标还有多远？

在同一张九柱地图上固定三个目标，每种定位条件各跑两轮。18 次动作均返回成功。将动作结束时的仿真参考位置与目标比较，固定变换组有 0/6 次超过 3 厘米，AMCL 初值中心对准起点组有 3/6 次，初值偏移组有 5/6 次。

![空圈代表估计位置到目标的距离，实心点代表仿真参考位置到目标的距离](docs/endpoint-errors.svg)

第一轮初值中心对准的远目标，估计位置离目标 2.83 厘米，参考位置离目标 6.49 厘米，两者之间的平面距离是 8.99 厘米。三个数分别量了三条不同的线段。

初值偏移组只改变估计中心，向 x 正方向偏 10 厘米、y 负方向偏 5 厘米、航向偏 0.05 弧度。两组 AMCL 都保留粒子分布。采样时在同一里程计时间戳上比较仿真坐标变换与 AMCL 坐标变换。导航使用仿真世界里程计，没有加入轮速累积漂移。每种组合仅两次观测，无法据此估计实车成功率或断言偏移必然导致误差增加。

[原始数据与复现方法](experiments/gazebo/captures/) · [误差随时间变化](docs/amcl-offset.svg)

## 到达目标后，还能看见多少边界？

在另一项固定坐标变换实验中，TurtleBot3 在 Gazebo 中跑了三处观测点，每处分别用 10 厘米、3 厘米的平面到点容差各跑一次。六次 Nav2 都返回成功。最远的目标在第一组偏了 9.19 厘米，终点所在格只能看到计划中 17 个边界格里的 12 个。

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

## 小车能否根据刚生成的地图决定下一站？

在[这次 Gazebo 仿真](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52589247112)中，前两个途经点固定。小车停稳后读取 SLAM Toolbox 地图，寻找网格路径不超过 2.50 米、能看到最多未知边界格的观测点。每次只计划一段，到站后再读取新地图。

![两次在线选点与三张地图](docs/exploration.svg)

两次网格路径分别为 2.20 米和 2.00 米。将目标格原中心坐标投到下一张地图，13 格和 19 格均转为空闲。第二段地图原点偏移约 7.95 毫米，复查使用实际坐标。已知格从 5,721 增至 8,200，净增约 6.20 平方米，包含沿途观测和地图外扩的部分。

这次早期试验使用仿真世界里程计和独立航点控制器。等网格距离对照来自后续的六次独立仿真。[早期地图与行驶记录](experiments/field_logs/online/) · [复现步骤](experiments/field_logs/#explore-from-live-maps)

## 在线建图时，已知区域增加了多少？

在单独的 Gazebo 环线实验中，小车控制器和 SLAM Toolbox 都使用仿真世界里程计。两张地图快照之间，已知格从 5,762 个增至 8,662 个，净增 **7.25 平方米**，其中包括地图向外扩展的部分。这个数覆盖一整段行程，无法单独归因于某个观测点。包括环线在内的三条路线都记录了车轮转角和世界位姿，可离线复算轮式里程计漂移。

[采集脚本与复现步骤](experiments/field_logs/) · [逐格查看变化](https://github.com/MTMT0111/slam-map-diff) · [复算轮式里程计](https://github.com/MTMT0111/odom-drift-lab)

## 如何复用传感器记录和地图？

- [轮速与陀螺仪融合](https://github.com/MTMT0111/robot-sensor-fusion/blob/main/README.zh-CN.md)使用[另一次采集](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52580789175)的 12,325 对轮角与位姿。环线回放人为去掉第 10 至 20 秒的角速度后，滤波的位置均方根误差从 8.04 厘米增至 1.46 米。
- [多车任务分配](https://github.com/MTMT0111/multi-robot-task-allocation/blob/main/README.zh-CN.md)用同一张保存地图安排三台车完成任务，并回放不同协调方式下的仿真轨迹，比较完成时间和车间最小间隙。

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

这条路径来自静态地图计算。上面的 Nav2 实验已验证三个目标的到达情况。独立的在线探索实验使用动态地图重新选点，两组目标不同。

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
