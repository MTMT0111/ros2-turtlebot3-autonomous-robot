# 60 seconds of exploration in staggered corridors

How does a frontier heuristic fare against random reachable goals when turns and pauses count? [Gazebo run 53016742675](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/53016742675) recorded all six drives at [e017184](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/e01718420f8a8e8e269f774ae6e7218b6cb7d6f3/experiments/field_logs). The median paired difference in net known area was **+2.36 m²**. One seed reversed the result.

| Seed | Net area, frontier / random (m²) | Difference (m²) | Actual path, frontier / random (m) | Turn command, frontier / random (s) |
| --- | ---: | ---: | ---: | ---: |
| [42](42/) | 5.4775 / 3.1175 | +2.3600 | 3.247 / 4.896 | 38.94 / 30.56 |
| [314](314/) | 4.3450 / 1.5350 | +2.8100 | 2.021 / 5.038 | 46.86 / 27.96 |
| [2026](2026/) | 4.1200 / 5.3125 | −1.1925 | 2.001 / 3.959 | 46.60 / 34.92 |

[Open the figure](../../../docs/timed.svg) · [Download the bilingual player](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/raw/main/docs/timed-player.zip) · [Read the CSV](../../../docs/timed.csv)

For **2026**, the [first frontier plan](2026/frontier/summary.json) split a 2.50 m grid path into 28 waypoints including the endpoint. Ten remained at the cutoff. The [random drive](2026/random/summary.json) selected new goals at 22.98 and 58.96 s. The frontier drive gained 2.06 m²/m against 1.34 m²/m but travelled only about half as far. This suggests a follow-up test measuring how a turn penalty changes the rankings.

## Pairing and stopping rule

1. Each run starts a fresh Gazebo Classic process with a TurtleBot3 Burger. [The world builder](../timed.py) replaces the nine pillars with a 7.6 × 6.0 m enclosure, two offset partitions and two wall stubs. Both policies use the same simulator seed within a pair, spawn and waypoint controller.
2. Approach (−1.65, −0.505) and (−1.65, 0.65) in world metres. Wait at least a second after arrival and observe a new map update. Start the 60 s clock at this first decision. Each drive has its own odometry clock, grids and map-to-odom transform.
3. On a 5 cm grid, admit centers whose closed 20 cm radius disk fits strictly inside known free space. Search four-connected paths through these centers. Only endpoints at 20–50 steps of shortest-path distance qualify. The two policies apply identical eligibility rules on their respective observations.
4. **Frontier** maximizes visible unknown cells bordering free cells within 60 cm of the candidate. Visibility uses the [grid line test](../../../my_robot/viewpoints.py). Ties favor a shorter path, then the smaller row-major cell index. **Random** draws uniformly from the sorted eligible indices with `Random(seed*10000 + decision)`, counting from zero. Both follow the same shortest-path reconstruction and convert corners and endpoints into world odometry targets.
5. After arrival, include settling and waiting for the next map in the budget. Hold position if no goal is eligible. At the first odometry callback at the deadline, issue zero velocity even if a turn or path is unfinished. All six recordings contain both exact endpoints and 3,001 poses in the timed interval. All ended with unfinished waypoints.

## Measurement boundaries

- **Area** is (final known cells − initial known cells) × 0.0025 m². Known includes free and occupied cells. Maps are the latest received snapshots stamped at or before observation. Final map ages ranged from 39 to 179 ms. SLAM revisions and changes in grid extent affect this count. It does not measure mapping accuracy.
- **Travel** sums XY chords between consecutive Gazebo world poses in the timed interval. **Turn command** sums timestamp intervals with zero commanded forward speed and nonzero commanded yaw rate. The command duration can differ from physical rotation time.
- **Clearance** in the CSV is the least sampled distance from the robot center to the rectangular walls in world coordinates. The minimum across the six timed traces was 0.270 m. This check is independent of the planning margin and does not certify swept-body clearance.
- **Replication** is one pair per seed in this layout. The starting maps differed within each pair by 47–231 known cells. Asynchronous SLAM, control timing and the different trajectories can change observations on a repeat. The [earlier distance-matched experiment](../pairs/) used another layout, control and budget. The two experiments are separate.

## Replay without ROS

From the repository root with Python 3.10+ and new output filenames, run

```bash
python -m unittest discover -s test -p test_timed.py -v
python -m unittest discover -s test -p test_replay_timed.py -v
python -m experiments.field_logs.replay_timed --csv report.csv --svg report.svg --zip report.zip
```

The [replayer](../replay_timed.py) checks the input hashes in the [manifest](manifest.json), reconstructs decisions from archived grids and transforms, verifies the commands against poses and recomputes the metrics. The manifest also lists key package versions. Each seed and policy directory contains a summary, the world and command CSVs including the approach, and a YAML/PGM pair for each decision and the deadline. All six used the same [SLAM configuration](slam.yaml). The player uses time relative to each drive’s first decision. Each map keeps its own SLAM frame and updates only at archived observations.

To capture a fresh batch, dispatch [Timed exploration in a second world](../../../.github/workflows/timed.yml). Download the three artifacts into one directory, keeping the `timed-42`, `timed-314` and `timed-2026` subdirectories. Pass that directory as the positional argument to `python -m experiments.field_logs.replay_timed`. The workflow attempts to upload logs even on failure. Inspect any `failure.json` before comparing results. The replayer rejects an incomplete batch.
