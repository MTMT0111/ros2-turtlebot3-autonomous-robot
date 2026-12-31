"""Static overview and self-contained, synchronized corridor trial viewer."""

from itertools import accumulate, pairwise
import json
from math import ceil, dist
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from .timed import BUDGET_NS, POLICIES, SEEDS, WALLS


COLORS = {'frontier': '#006db4', 'random': '#c44919'}


def figure(drives):
    ink = '#123447'
    muted = '#516975'
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="654" '
           'viewBox="0 0 1160 654" role="img" aria-labelledby="title desc">',
           '<title id="title">Matched 60-second simulation trials in staggered corridors</title>',
           '<desc id="desc">Three pairs of measured world trajectories, net change in known '
           'SLAM area and actual distance from the first planning stop to the cutoff.</desc>',
           '<rect width="1160" height="654" rx="18" fill="#f3f6f8"/>',
           '<g font-family="Arial, sans-serif">']

    def label(x, y, text, size=17, color=ink, bold=False, anchor='start'):
        svg.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" fill="{color}" '
                   f'font-size="{size}" font-weight="{700 if bold else 400}">{text}</text>')

    def rect(x, y, w, h, color):
        svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" fill="{color}"/>')

    label(32, 45, 'Where did 60 seconds of mapping go?', 30, bold=True)
    label(32, 78, 'Gazebo  /  Staggered corridors    ·    World tracks from the first decision to the time limit', 17, muted)
    for j, name in enumerate(POLICIES):
        x = 854+142*j
        label(x, 46, name.title(), 19, COLORS[name], True)
        svg.append(f'<path d="M{x} 60h82" stroke="{COLORS[name]}" stroke-width="4" '
                   f'stroke-dasharray="{("none", "8 4")[j]}"/>')
    metrics = [('net_known_m2', 'Net known area', 'm²'), ('measured_m', 'Distance driven', 'm')]
    for col, seed in enumerate(SEEDS):
        left = 24+376*col
        cx, cy, k = left+180, 290, 41
        rect(left, 106, 360, 486, '#fff')
        label(left+20, 140, f'Seed {seed}', 21, bold=True)
        delta = drives[seed, 'frontier'].row['net_known_m2'] - drives[seed, 'random'].row['net_known_m2']
        label(left+340, 140, f'Δ {delta:+.2f} m²', 20, ink, True, 'end')
        rect(cx-3.9*k, cy-3.1*k, 7.8*k, 6.2*k, '#f3f6f8')
        for l, b, r, t in WALLS:
            rect(cx+l*k, cy-t*k, (r-l)*k, (t-b)*k, ink)
        for j, name in enumerate(POLICIES):
            poses = drives[seed, name].poses
            path = ' '.join(f'{cx+k*x:.1f},{cy-k*y:.1f}' for _, x, y, _ in [*poses[:-1:5], poses[-1]])
            svg.append(f'<polyline points="{path}" fill="none" stroke="{COLORS[name]}" '
                       f'stroke-width="3.7" stroke-linejoin="round" stroke-dasharray="{("none", "7 4")[j]}"/>')
            _, x, y, _ = poses[-1]
            svg.append(f'<circle cx="{cx+k*x:.2f}" cy="{cy-k*y:.2f}" r="5.5" '
                       f'fill="{COLORS[name]}" stroke="white" stroke-width="1.6"/>')
        _, x, y, _ = drives[seed, 'frontier'].poses[0]
        svg.append(f'<circle cx="{cx+x*k:.2f}" cy="{cy-y*k:.2f}" r="5" fill="white" stroke="{ink}" stroke-width="2"/>')
        for i, (field, text, unit) in enumerate(metrics):
            y = 449+i*74
            label(left+20, y, text, 16, muted, True)
            values = [d.row[field] for d in drives.values()]
            lo, hi = min(0., *values), max(1., ceil(max(values)))
            width = 213/(hi-lo)
            for j, name in enumerate(POLICIES):
                v = drives[seed, name].row[field]
                baseline = y+10+j*22
                rect(left+20, baseline, 213, 11, '#edf2f5')
                rect(left+20+width*(min(v, 0)-lo), baseline, abs(v)*width, 11, COLORS[name])
                value = f'{v:.4f}' if field == 'net_known_m2' else f'{v:.2f}'
                label(left+340, baseline+11, f'{value} {unit}', 17, COLORS[name], True, 'end')
    label(32, 628, 'Open circle = start    ·    Filled circles = deadline    ·    Δ = frontier minus random    ·    One run per policy and seed', 17, muted)
    return '\n'.join([*svg, '</g>', '</svg>', ''])


def _frames(drive):
    start = drive.row['start_ns']
    poses = drive.poses
    distances = accumulate((dist(a[1:3], b[1:3]) for a, b in pairwise(poses)), initial=0.)
    trace = [[(t-start)//1_000_000, round(x, 4), round(y, 4), round(yaw, 4), round(d, 5)]
             for (t, x, y, yaw), d in zip(poses, distances)]
    grids = []
    for t, stamp, count, grid in drive.snapshots:
        grids.append(dict(t=(t-start)//1_000_000, stamp=(stamp-start)//1_000_000,
                          gain=round((count-drive.row['known_start'])*.0025, 4),
                          width=grid.width, height=grid.height,
                          x=round(grid.origin[0], 4), y=round(grid.origin[1], 4),
                          cells=''.join({0: '.', -1: '?', 100: '#'}[v] for v in grid.data)))
    return dict(trace=trace, grids=grids, plans=drive.plans)


def player(drives, path):
    obj = dict(walls=WALLS, budget=BUDGET_NS//1_000_000, seeds=SEEDS,
               runs={seed: {name: _frames(drives[seed, name]) for name in POLICIES} for seed in SEEDS})
    html = Path(__file__).with_name('timed.html').read_text(encoding='utf8')
    html = html.replace('__DATA__', json.dumps(obj, separators=(',', ':'), allow_nan=False))
    with ZipFile(path, 'x') as target:
        entry = ZipInfo('timed.html')
        entry.create_system = 3
        target.writestr(entry, html.encode('utf8'), compress_type=ZIP_DEFLATED, compresslevel=9)
