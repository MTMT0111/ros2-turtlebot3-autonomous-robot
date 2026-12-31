"""Verify plans, map snapshots, steering and measured distance for paired drives."""

import argparse
import csv
from dataclasses import dataclass
from itertools import pairwise
import json
from math import dist, isclose, isfinite
from pathlib import Path

from my_robot.map_report import Grid, load_map
from .explore import measure, pick
from .paired import SEEDS, STRATEGIES, measurements, pick_distance, step_budget
from .record import ROUTES, steer


PAIRS = Path(__file__).with_name('pairs')


@dataclass
class Drive:
    row: dict
    poses: list
    grid: Grid
    transform: list


def _same(a, b):
    """Strict structure, with tolerance for floating-point math across platforms."""
    if isinstance(a, dict):
        return isinstance(b, dict) and a.keys() == b.keys() and all(_same(v, b[k]) for k, v in a.items())
    if isinstance(a, list):
        return (isinstance(b, list) and len(a) == len(b)
                and all(_same(x, y) for x, y in zip(a, b)))
    if isinstance(a, float):
        return type(b) in (int, float) and isclose(a, b, rel_tol=1e-11, abs_tol=1e-11)
    return a == b


def _read(path, fields):
    with path.open(encoding='utf8', newline='') as source:
        reader = csv.reader(source, strict=True)
        header = fields.split(',')
        if next(reader, None) != header:
            raise ValueError(f'Unexpected header in {path}')
        rows = []
        for row in reader:
            if len(row) != len(header) or not row[0].isdigit():
                raise ValueError(f'Invalid row at {path}:{reader.line_num}')
            data = [int(row[0]), *map(float, row[1:])]
            if not all(map(isfinite, data)) or (rows and data[0] <= rows[-1][0]):
                raise ValueError(f'Invalid sample at {path}:{reader.line_num}')
            rows.append(data)
    return rows


def _commands(info, poses, commands):
    """Release new targets only after their planning stops, just as capture.py does."""
    if not poses or len(poses) != len(commands) or dist(poses[0][1:3], (-1.995, -.505)) > .02:
        raise ValueError('Unexpected spawn or missing world/command samples')
    goals = list(map(list, ROUTES['evaluation'][:2]))
    release = [poses[0][0]-1] * 2
    for leg in info['legs']:
        points = leg['proposal']['waypoints']
        goals.extend(points)
        release.extend([leg['start'][0]]*len(points))
    if goals != info['targets']:
        raise ValueError('Fixed goals or exploration waypoints were changed')
    reached = []
    for pose, command in zip(poses, commands):
        t, i = pose[0], len(reached)
        speed = (0., 0.)
        if i < len(goals) and t > release[i]:
            speed = steer(pose[1:], goals[i])
            if speed is None:
                reached.append(pose)
                speed = (0., 0.)
        if command[0] != t or not _same(list(speed), command[1:]):
            raise ValueError(f'Steering disagrees with pose at {t}')
    if reached != info['reached'] or len(reached) != len(goals):
        raise ValueError('Missing or inconsistent waypoint arrival')


def replay_drive(folder, seed, strategy, steps):
    info = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    if (info['status'] != 'complete' or info['route'] != strategy or info['seed'] != seed
            or len(info['legs']) != 2 or (folder/'failure.json').exists()):
        raise ValueError(f'Mismatched or incomplete capture in {folder}')
    poses = _read(folder/'world.csv', 't_ns,x_m,y_m,yaw_rad')
    _commands(info, poses, _read(folder/'commands.csv', 't_ns,v_m_s,w_rad_s'))
    grids, counts, stamps = [], [], []
    for i in range(3):
        g = load_map(folder/f'stop{i}.yaml')
        meta = info['maps'][f'stop{i}']
        known = len(g.data)-g.data.count(-1)
        if (meta['size'] != [g.width, g.height] or meta['origin'] != list(g.origin)
                or meta['resolution_m'] != g.resolution or meta['known'] != known):
            raise ValueError(f'Snapshot {i} disagrees with metadata')
        grids.append(g)
        counts.append(known)
        stamps.append(meta['stamp_ns'])
    if any(a >= b for a, b in pairwise(stamps)):
        raise ValueError('Map snapshots are not in time order')
    for i, leg in enumerate(info['legs']):
        proposal = leg['proposal']
        transform = proposal['map_from_odom']
        if strategy == 'gain':
            plan = pick(grids[i], leg['start'][1:3], transform)
        else:
            plan = pick_distance(grids[i], leg['start'][1:], transform, steps[i])
        if not plan or not _same(plan, proposal) or len(plan['path']) != steps[i]+1:
            raise ValueError(f'Leg {i+1} does not reproduce the matched plan')
        if not _same(measure(grids[i], grids[i+1], plan), leg['changes']):
            raise ValueError(f'Unexpected frontier labels after leg {i+1}')
    result = measurements(info, poses)
    if not _same(result, info['metrics']):
        raise ValueError(f'Trajectory metrics do not match {folder}')
    first, second = info['legs']
    start, mid, end = first['start'][0], first['end'][0], second['end'][0]
    travel = [p for p in poses if start <= p[0] <= end]
    row = dict(seed=seed, strategy=strategy, steps_1=steps[0], steps_2=steps[1],
               planned_m=sum(steps)*.05, measured_m=result['measured_m'],
               known_start=counts[0], known_mid=counts[1], known_end=counts[2],
               net_known_m2=result['net_known_m2'], m2_per_m=result['m2_per_m'],
               start_ns=start, mid_ns=mid, end_ns=end, duration_s=(end-start)/1e9,
               samples=len(travel), max_gap_ns=max(leg['max_gap_ns'] for leg in result['legs']))
    return Drive(row, travel, grids[0], first['proposal']['map_from_odom'])


def replay(root=PAIRS):
    """Require all three pairs, including less favorable outcomes."""
    drives = {}
    for seed in SEEDS:
        folder = root/str(seed)
        if not folder.exists():
            folder = root/f'exploration-{seed}'  # Unpacked Actions artifacts.
        steps = step_budget(json.loads((folder/'budget.json').read_text(encoding='utf8')), seed)
        for strategy in STRATEGIES:
            drives[seed, strategy] = replay_drive(folder/strategy, seed, strategy, steps)
    return drives


def write_rows(rows, stream):
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    for row in rows:
        writer.writerow({k: f'{v:.8f}' if type(v) is float else v for k, v in row.items()})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('root', nargs='?', type=Path, default=PAIRS)
    parser.add_argument('--csv', type=Path, help='Write a new summary table')
    parser.add_argument('--svg', type=Path, help='Write a new comparison figure')
    args = parser.parse_args(argv)
    try:
        for path, suffix in ((args.csv, '.csv'), (args.svg, '.svg')):
            if path and (path.suffix.lower() != suffix or path.exists() or path.is_symlink()):
                raise ValueError(f'Expected a new {suffix} file at {path}')
        drives = replay(args.root)
        rows = [drive.row for drive in drives.values()]
        if args.svg:
            from .plot_pairs import render
            svg = render(drives)
            with args.svg.open('x', encoding='utf8', newline='\n') as output:
                output.write(svg)
        if args.csv:
            with args.csv.open('x', encoding='utf8', newline='') as output:
                write_rows(rows, output)
        print(json.dumps(rows, indent=2, allow_nan=False))
    except (OSError, KeyError, TypeError, ValueError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
