"""Two policies on a new course, timed from one common planning stop."""

from collections import deque
from math import cos, dist, fsum, isfinite, sin
from random import Random
import xml.etree.ElementTree as ET

from my_robot.frontiers import neighbors
from my_robot.map_report import load_map
from my_robot.viewpoints import plan_views
from .explore import cell, local_point
from .record import save_grid


POLICIES = ('frontier', 'random')
SEEDS = (42, 314, 2026)
BUDGET_NS = 60_000_000_000
WARMUP = [(-1.65, -.505), (-1.65, .65)]
# Axis-aligned walls in world metres. The left and right ends are staggered.
WALLS = [
    (-3.9, -3.1, 3.9, -3.), (-3.9, 3., 3.9, 3.1),
    (-3.9, -3., -3.8, 3.), (3.8, -3., 3.9, 3.),
    (-.74, -3., -.58, 1.10), (1.05, -1.15, 1.21, 3.),
    (-3.8, -1.60, -2.12, -1.44), (2.30, .55, 3.8, .71),
]


def partitions(world):
    """Replace all included models and static geometry. Keep just floor and robot."""
    for node in list(world):
        if node.tag == 'include' or (node.tag == 'model' and node.find('.//plugin[@name="turtlebot3_diff_drive"]') is None
                                     and node.get('name') != 'floor'):
            world.remove(node)
    for i, (x0, y0, x1, y1) in enumerate(WALLS):
        model = ET.SubElement(world, 'model', name=f'wall_{i}')
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = f'{(x0+x1)/2} {(y0+y1)/2} .40 0 0 0'
        link = ET.SubElement(model, 'link', name='body')
        for tag in ('collision', 'visual'):
            surface = ET.SubElement(link, tag, name=tag)
            box = ET.SubElement(ET.SubElement(surface, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{x1-x0} {y1-y0} .80'


def choose(grid, pose, transform, policy, seed, leg):
    """Both rules score the same endpoint set on the current run's own frozen grid."""
    if policy not in POLICIES or seed not in SEEDS or leg < 0:
        raise ValueError('Invalid policy, seed or decision')
    tx, ty, angle = transform
    x, y = pose[0:2]
    start = cell(grid, tx+x*cos(angle)-y*sin(angle), ty+x*sin(angle)+y*cos(angle))
    if start is None:
        return None
    w = grid.width
    try:
        plan = plan_views(grid, (start % w, start // w), .20, .60)
    except ValueError as exc:
        if 'lacks clearance' in str(exc):
            return None
        raise
    parent = {start: None}
    depth = {start: 0}
    pending = deque([start])
    while pending:
        i = pending.popleft()
        for j in neighbors(i, w, grid.height):
            if j in plan.reachable and j not in parent:
                parent[j] = i
                depth[j] = depth[i]+1
                pending.append(j)
    eligible = sorted(i for i, d in depth.items() if
                      1.-1e-7 <= d*grid.resolution <= 2.5+1e-6)
    if not eligible:
        return None
    if policy == 'frontier':
        goal = min(eligible, key=lambda k: (-len(plan.visible.get(k, ())), depth[k], k))
    else:
        goal = Random(seed*10000+leg).choice(eligible)
    path = [goal]
    while path[-1] != start:
        path.append(parent[path[-1]])
    path.reverse()
    corners = [b for a, b, c in zip(path, path[1:], path[2:]) if b-a != c-b]
    points = [local_point(transform, grid.map_xy(i)) for i in [*corners, goal]]
    return dict(start=list(pose), transform=list(transform), candidates=len(eligible),
                path=path, grid_path_m=depth[goal]*grid.resolution, waypoints=points,
                visible=sorted(plan.visible.get(goal, ())))


def measure(info, poses):
    """Use actual world chords from the first decision to the exact deadline."""
    start, end = info['begin_ns'], info['end_ns']
    if end-start != BUDGET_NS:
        raise ValueError('Mismatched simulation time')
    track = [p for p in poses if start <= p[0] <= end]
    if len(track) < 2 or track[0][0] != start or track[-1][0] != end:
        raise ValueError('Missing timed endpoints')
    if any(not 0 < b[0]-a[0] <= 100_000_000 for a, b in zip(track, track[1:])):
        raise ValueError('Invalid odometry sampling')
    length = fsum(dist(a[1:3], b[1:3]) for a, b in zip(track, track[1:]))
    if not isfinite(length):
        raise ValueError('Nonfinite odometry')
    maps = info['maps']
    area = (maps['final']['known']-maps['stop0']['known'])*.0025
    return dict(duration_s=(end-start)/1e9, measured_m=length, net_known_m2=area,
                m2_per_m=area/length if length else None, samples=len(track),
                map_age_s=(end-maps['final']['stamp_ns'])/1e9)


def timed_drive(folder, info, maps, state, goals, wait, stopped):
    """Observe fresh maps at rest and preempt the current leg at the odometry deadline."""
    def now():
        return state['last'][0]

    def done():
        return 'deadline' in state and now() >= state['deadline']

    def observe(name):
        valid = [m for m in maps if m.header.stamp.sec*10**9+m.header.stamp.nanosec <= now()]
        if not valid:
            raise RuntimeError('Missing map at or before observation')
        meta = save_grid(folder, name, valid[-1])
        info['maps'][name] = meta
        if not 0 <= now()-meta['stamp_ns'] <= 3_000_000_000:
            raise ValueError('Missing recent map')
        return load_map(folder / (name+'.yaml'))

    info.update(legs=[], walls=WALLS)
    while not done():
        prev = maps[-1]
        wait(lambda: done() or (maps[-1] is not prev and 'transform' in state), 20)
        if done():
            break
        if 'deadline' not in state:
            info['begin_ns'] = now()
            state['deadline'] = now()+BUDGET_NS
        i = len(info['legs'])
        current = observe(f'stop{i}')
        choice = choose(current, state['last'][1:], state['transform'], info['route'], info['seed'], i)
        info['legs'].append(dict(stamp_ns=now(), proposal=choice))
        if not choice:
            info['hold_transform'] = state['transform']
            info['reason'] = 'No admissible target. Hold position until deadline.'
            wait(done, 160)
            break
        goals.extend(choice['waypoints'])
        state['stop'] = None
        print('Decision', i, now(), len(choice['visible']), choice['grid_path_m'], flush=True)
        wait(lambda: done() or stopped(), 160)
    info['end_ns'] = now()
    info['unfinished_waypoints'] = len(goals)-state['goal']
    observe('final')
