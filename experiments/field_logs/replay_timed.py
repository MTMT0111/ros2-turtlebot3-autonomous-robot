"""Recompute matched-time exploration from archived commands, world poses and SLAM grids."""

import argparse
import csv
from dataclasses import dataclass
from hashlib import sha256
from itertools import pairwise
import json
from math import dist, hypot, isclose
from pathlib import Path

from my_robot.map_report import load_map
from .record import steer
from .replay_pairs import _read, _same, write_rows
from .timed import BUDGET_NS, POLICIES, SEEDS, WALLS, WARMUP, choose, measure


ROOT = Path(__file__).with_name('corridors')


@dataclass
class Drive:
    row: dict
    poses: list
    snapshots: list
    plans: list


def commands_at_deadline(info, poses, logged):
    """Rebuild the 50 Hz commands, preempting the last leg even during a turn."""
    if len(poses) != len(logged) or not poses or dist(poses[0][1:3], (-1.995, -.505)) > .02:
        raise ValueError('Unexpected spawn or missing samples')
    goals = list(map(list, WARMUP))
    release = [poses[0][0]-1]*len(goals)
    end = info['begin_ns'] + BUDGET_NS
    if info['end_ns'] != end or poses[-1][0] != end:
        raise ValueError('Missing or mismatched deadline')
    for decision in info['legs']:
        if decision['proposal']:
            points = decision['proposal']['waypoints']
            goals.extend(points)
            release.extend([decision['stamp_ns']]*len(points))
    if goals != info['targets']:
        raise ValueError('Wrong waypoints')
    reached = []
    for p, cmd in zip(poses, logged):
        speed = (0., 0.)
        i = len(reached)
        if i < len(goals) and release[i] < p[0] < end:
            speed = steer(p[1:], goals[i])
            if speed is None:
                reached.append(p)
                speed = (0., 0.)
        if p[0] != cmd[0] or not _same(list(speed), cmd[1:]):
            raise ValueError(f'Incorrect steering at {p[0]}')
    if (reached != info['reached'] or len(reached) < len(WARMUP) or
            len(goals)-len(reached) != info['unfinished_waypoints']):
        raise ValueError('Inconsistent waypoint count')
    count = len(WARMUP)
    for decision in info['legs']:
        if count > len(reached) or decision['stamp_ns'] < reached[count-1][0]+1_000_000_000:
            raise ValueError('New path before settling')
        if decision['proposal']:
            count += len(decision['proposal']['waypoints'])


def replay_drive(folder, seed, policy):
    info = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    if (info['route'] != policy or info['seed'] != seed or info['status'] != 'complete'
            or (folder/'failure.json').exists() or not info['legs']
            or info['walls'] != [list(w) for w in WALLS]):
        raise ValueError(f'Unexpected drive or world in {folder}')
    poses = _read(folder/'world.csv', 't_ns,x_m,y_m,yaw_rad')
    commands = _read(folder/'commands.csv', 't_ns,v_m_s,w_rad_s')
    commands_at_deadline(info, poses, commands)
    index = {p[0]: p for p in poses}
    begin = info['begin_ns']
    if info['legs'][0]['stamp_ns'] != begin:
        raise ValueError('First decision differs from start time')
    snapshots, plans = [], []
    for i in range(len(info['legs'])+1):
        final = i == len(info['legs'])
        key = 'final' if final else f'stop{i}'
        stamp = info['end_ns'] if final else info['legs'][i]['stamp_ns']
        grid = load_map(folder/(key+'.yaml'))
        meta = info['maps'][key]
        known = len(grid.data)-grid.data.count(-1)
        if (not isclose(grid.resolution, .05, rel_tol=1e-7) or grid.origin[2] != 0 or meta['known'] != known or
                meta['size'] != [grid.width, grid.height] or meta['origin'] != list(grid.origin)
                or not 0 <= stamp-meta['stamp_ns'] <= 3_000_000_000):
            raise ValueError(f'Inconsistent grid at {key}')
        snapshots.append((stamp, meta['stamp_ns'], known, grid))
        if not final:
            proposal = info['legs'][i]['proposal']
            if stamp not in index or (proposal is None and (i+1 < len(info['legs']) or 'hold_transform' not in info)):
                raise ValueError('Missing pose or invalid hold')
            transform = info['hold_transform'] if proposal is None else proposal['transform']
            result = choose(grid, index[stamp][1:], transform, policy, seed, i)
            if not _same(result, proposal):
                raise ValueError(f'Controller disagrees at {key}')
            plans.append([index[stamp][1:3], *proposal['waypoints']] if proposal else [])
    if any(b[0] <= a[0] or b[1] < a[1] for a, b in pairwise(snapshots)):
        raise ValueError('Out-of-order snapshots')
    result = measure(info, poses)
    if not _same(result, info['metrics']):
        raise ValueError('Inconsistent travel or area')
    track = [p for p in poses if p[0] >= begin]
    wall = min(hypot(max(l-x, x-r, 0.), max(b-y, y-t, 0.))
               for _, x, y, _ in track for l, b, r, t in WALLS)
    turn_ns = sum(b[0]-a[0] for a, b in pairwise(commands) if a[0] >= begin and a[1] == 0 and a[2] != 0)
    row = dict(seed=seed, policy=policy, start_ns=begin, end_ns=info['end_ns'],
               duration_s=result['duration_s'], known_start=snapshots[0][2],
               known_end=snapshots[-1][2], net_known_m2=result['net_known_m2'],
               measured_m=result['measured_m'], m2_per_m=result['m2_per_m'],
               samples=result['samples'], decisions=len(info['legs']),
               unfinished_waypoints=info['unfinished_waypoints'], map_age_s=result['map_age_s'],
               min_wall_center_m=wall, turn_command_s=turn_ns/1e9)
    return Drive(row, track, snapshots, plans)


def replay(root=ROOT):
    if root == ROOT:
        provenance = json.loads((root/'manifest.json').read_text(encoding='utf8'))
        for key, digest in provenance['sha256'].items():
            if sha256((root/key).read_bytes()).hexdigest() != digest:
                raise ValueError(f'Archived input changed at {key}')
    drives = {}
    for seed in SEEDS:
        folder = root/str(seed)
        if not folder.exists():
            folder = root/f'timed-{seed}'
        for policy in POLICIES:
            drives[seed, policy] = replay_drive(folder/policy, seed, policy)
    return drives


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('root', nargs='?', type=Path, default=ROOT)
    for key in ('csv', 'svg', 'zip'):
        parser.add_argument('--'+key, type=Path, help=f'New .{key} path')
    args = parser.parse_args(argv)
    try:
        for key in ('csv', 'svg', 'zip'):
            path = getattr(args, key)
            if path and (path.suffix.lower() != '.'+key or path.exists() or path.is_symlink()):
                raise ValueError(f'Expected a new .{key} file at {path}')
        drives = replay(args.root)
        rows = [drive.row for drive in drives.values()]
        if args.svg or args.zip:
            from .timed_views import figure, player
            if args.svg:
                with args.svg.open('x', encoding='utf8', newline='\n') as out:
                    out.write(figure(drives))
            if args.zip:
                player(drives, args.zip)
        if args.csv:
            with args.csv.open('x', encoding='utf8', newline='') as out:
                write_rows(rows, out)
        print(json.dumps(rows, indent=2, allow_nan=False))
    except (OSError, KeyError, TypeError, ValueError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
