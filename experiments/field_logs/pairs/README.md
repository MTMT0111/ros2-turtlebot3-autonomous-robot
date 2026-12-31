# Live map growth at matched grid distances

[中文实验笔记](../../../PORTFOLIO.md) · [Six-drive CSV](../../../docs/live-pairs.csv) · [Offline player](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/raw/main/docs/live-player.zip) · [Actions run 52935168686](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52935168686)

Each row compares two fresh TurtleBot3 Burger simulations in the same nine-pillar world. Net gain is the change in known area divided by measured XY travel between the first planning stop and the last stop. It includes observations along the route, changed map extent and SLAM revisions. A larger known area does not establish better map accuracy.

| Seed | Steps per leg | Frontier m²/m | Heading m²/m | Difference | Frontier / heading time |
| --- | --- | ---: | ---: | ---: | ---: |
| [42](42/) | 49 + 39 | 1.173 | 0.791 | +0.381 | 99.98 / 82.96 s |
| [314](314/) | 41 + 38 | 1.602 | 0.660 | +0.942 | 50.00 / 77.98 s |
| [2026](2026/) | 39 + 30 | 1.681 | 1.011 | +0.670 | 43.98 / 39.98 s |

The median of the three **within-pair differences** was +0.670 m²/m. Differences use unrounded values. One pair per seed in one world cannot establish a general advantage.

## Inspect a drive

Extract the ZIP and open `live.html` in a browser. The two clocks start at each drive’s own first planning stop. Jump to a stop in either panel to see the other drive at the same elapsed time. The shorter drive freezes at its finish. Each arrow uses the most recent recorded pose. The large background stays fixed on the initial grid. The small maps and area rates update only at stops, labeled with each map's original simulation timestamp.

For [seed 42, frontier view](42/gain/), compare [stop 0](42/gain/stop0.yaml) and [stop 2](42/gain/stop2.yaml). Known cells rose from 5,791 to 7,913. Multiplying 2,122 cells by 0.05² m² gives **5.305 m²**. The [world poses](42/gain/world.csv) between 22.64 and 122.62 s span 4.524 m of XY travel. Their ratio is 1.173 m²/m.

## What was matched

1. Start at world coordinates (−1.995, −0.505) m with zero yaw. Follow the fixed waypoints (−1.60, −0.55) and (−1.60, 1.65) m. Exclude the approach from scoring. Steering and SLAM Toolbox use world-referenced odometry.
2. At each of two stops, [frontier view](../explore.py) picks the reachable viewpoint with the most visible unknown cells bordering free space. Ties favor shorter paths then smaller cell indices. The score uses a 0.60 m viewing radius. Both drives require 0.20 m clearance and use four-neighbor paths of at most 2.50 m per leg.
3. Send only the seed and the two step counts in `budget.json` to a fresh simulation. At each stop the [heading control](../paired.py) considers safe cells at exactly that shortest-path distance on its own grid. It chooses the largest displacement projected onto the robot’s current heading, then the lowest index. It computes frontier visibility only after choosing. An unreachable requested distance fails the pair.
4. Both drives transform path corners from map into odometry coordinates at each stop. A waypoint controller drives the robot and samples a fresh grid after at least one second at rest. The latest map-to-odom transform and grid are received separately. They need not share a timestamp.

The starts of the measured portions were within 1 mm for each pair. Initial coverage differed by 14, 160 and 44 cells respectively. The control approached the same wall each time. On the second leg, every eligible endpoint projected behind the current heading. None of the six control endpoints had a frontier in the 0.60 m scoring radius, although the simulated laser and SLAM could still add coverage. These constraints make this a comparison with one particular motion rule.

## Rebuild from the repository root

Use Python 3.10+ with its standard library and new output paths.

```sh
python -m experiments.field_logs.replay_pairs --csv results.csv --svg routes.svg
python -m experiments.field_logs.player live.html
python -m experiments.field_logs.player live-player.zip
python -m unittest discover -s test -p 'test_*paired*.py' -v
python -m unittest discover -s test -p 'test_replay_pairs.py' -v
```

The [replay](../replay_pairs.py) recomputes all 12 routes, checks the 95 waypoint arrivals, reproduces 25,741 pose/command pairs and recounts known cells in all 18 saved maps. The scored portions contain 19,750 samples at 20 ms intervals. The distance sums successive XY chords, including motion while turning or settling. Net area can be negative.

[Run the manual matrix](../../../.github/workflows/exploration.yml) to repeat all three seeds. To run one pair in the [Humble simulation container](../README.md#repeat-the-drives), use `bash experiments/field_logs/run.sh /results/trials paired 42` in place of the final command. Unpack each workflow artifact into `exploration-42/`, `exploration-314/` or `exploration-2026/` under one directory. Pass that directory to `python -m experiments.field_logs.replay_pairs DIRECTORY` to check the new evidence. Simulation timing can vary.

The [manifest](manifest.json) links hashes to [recorder revision be2019e](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/be2019e46042727f9296c4f08f7b784f2ade214a/experiments/field_logs). The archive keeps each original budget, summary, trajectory, command stream and three trinary map pairs. The [package list](packages.tsv), [SLAM parameters](slam.yaml) and [source revision](source.txt) were byte-identical across their respective copies, so each is stored once. Wheel, IMU and server logs are omitted from this map comparison.
