"""Draw the six measured tracks in the shared Gazebo frame and compare net rates."""

from math import ceil, degrees, floor

from my_robot.frontiers import FREE, OCCUPIED
from my_robot.map_report import grid_paths
from .explore import local_point
from .paired import SEEDS, STRATEGIES


INK, SLATE, RULE = '#123145', '#405d6e', '#c8d9df'
COLORS = {'gain': '#075ab5', 'distance': '#bb450e'}
LABELS = {'gain': 'Frontier view', 'distance': 'Heading control'}


def render(drives):
    """For context, place each pair over its frontier drive's initial map only."""
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1320" height="710" '
        'viewBox="0 0 1320 710" font-family="Arial, sans-serif" role="img">',
        '<title>Known area added per metre of measured travel</title>',
        '<desc>Two simulated drives at each of three seeds. The same two grid '
        'distances were planned in each pair. Paths are Gazebo world odometry. '
        'The net area change comes from each drive’s own maps.</desc>',
        '<rect width="1320" height="710" fill="#f6f9fb"/>',
    ]

    def text(x, y, label, size, color=INK, weight=400, anchor='start'):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
                   f'fill="{color}" text-anchor="{anchor}">{label}</text>')

    def line(x1, y, x2, color, width, dash=''):
        svg.append(f'<path d="M{x1:.2f} {y}H{x2:.2f}" stroke="{color}" '
                   f'stroke-width="{width}" {dash}/>')

    def dot(x, y, radius, color, fill):
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{fill}" '
                   f'stroke="{color}" stroke-width="2.6"/>')

    text(36, 37, 'TURTLEBOT3   /   GAZEBO   /   ONLINE SLAM', 16, '#006854', 700)
    text(35, 89, 'Known area added per metre', 42, INK, 700)
    dashed = 'stroke-dasharray="9 5"'
    for x, method in ((818, 'gain'), (1042, 'distance')):
        line(x, 74, x+48, COLORS[method], 5, dashed if method == 'distance' else '')
        text(x+59, 81, LABELS[method], 21, COLORS[method], 700)
    line(36, 113, 1284, RULE, 1)

    width, height, top = 396, 276, 178
    all_poses = [p for d in drives.values() for p in d.poses]
    xs, ys = zip(*[p[1:3] for p in all_poses])
    cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
    scale = min(width/(max(xs)-min(xs)+.80), height/(max(ys)-min(ys)+.80))
    rates = [d.row['m2_per_m'] for d in drives.values()]
    low, high = min(0., floor(min(rates)*2)/2), max(.5, ceil(max(rates)*2)/2)

    for column, seed in enumerate(SEEDS):
        left = 36+426*column
        gain = drives[seed, 'gain']
        row = gain.row
        text(left, 157, f'Seed {seed}', 26, INK, 700)
        text(left+width, 156, f'{row["steps_1"]} + {row["steps_2"]} grid steps', 18, SLATE, 400, 'end')

        def project(x, y):
            return left + width/2 + (x-cx)*scale, top + height/2 - (y-cy)*scale

        g = gain.grid
        if g.origin[2] != 0:
            raise ValueError('Expected axis-aligned SLAM map')
        # Raster rows grow down. Undo the initial map-from-odom rotation in
        # world space, then flip Y for SVG. The two traces stay in world space.
        corner = (g.origin[0], g.origin[1] + g.height*g.resolution)
        ox, oy = project(*local_point(gain.transform, corner))
        angle = degrees(gain.transform[2])
        svg.append(f'<clipPath id="map{seed}"><rect x="{left}" y="{top}" '
                   f'width="{width}" height="{height}"/></clipPath>')
        svg.append(f'<g clip-path="url(#map{seed})">')
        svg.append(f'<rect x="{left}" y="{top}" width="{width}" height="{height}" fill="#d6e1e7"/>')
        svg.append(f'<g transform="translate({ox:.4f} {oy:.4f}) rotate({angle:.6f}) '
                   f'scale({scale*g.resolution:.7f})" shape-rendering="crispEdges">')
        svg.extend(grid_paths(g, {FREE: '#ffffff', OCCUPIED: '#637987'}, g.data.__getitem__))
        svg.append('</g></g>')

        for method in STRATEGIES:
            drive = drives[seed, method]
            color = COLORS[method]
            points = []
            for t, x, y, _ in drive.poses:
                u, v = project(x, y)
                point = f'{u:.1f},{v:.1f}'
                if not points or point != points[-1]:
                    points.append(point)
                if t == drive.row['mid_ns']:
                    mid = (u, v)
            dash = dashed if method == 'distance' else ''
            svg.append(f'<polyline points="{" ".join(points)}" fill="none" stroke="{color}" '
                       f'stroke-width="4.4" stroke-linejoin="round" {dash}/>')
            dot(*mid, 5.3, color, 'white')
            dot(u, v, 7, 'white', color)
        dot(*project(*gain.poses[0][1:3]), 6, 'white', INK)
        svg.append(f'<rect x="{left}" y="{top}" width="{width}" height="{height}" '
                   f'fill="none" stroke="{RULE}"/>')
        for j, method in enumerate(STRATEGIES):
            r = drives[seed, method].row
            color, y = COLORS[method], 499+78*j
            label = f'{r["net_known_m2"]:.2f} m² / {r["measured_m"]:.2f} m'
            text(left, y, label, 20, color, 700)
            text(left+width, y, f'{r["m2_per_m"]:.2f} m²/m', 23, color, 700, 'end')
            line(left, y+20, left+width, '#dfe9ed', 10)
            zero = left - width*low/(high-low)
            line(zero, y+20, zero+width*r['m2_per_m']/(high-low), color, 10)

    line(36, 630, 1284, RULE, 1)
    dot(42, 659, 6, 'white', INK)
    text(57, 665, 'Start', 17)
    dot(126, 659, 5, INK, 'white')
    text(140, 665, 'Stop 1', 17)
    dot(222, 659, 7, 'white', SLATE)
    text(237, 665, 'Finish', 17)
    line(332, 659, 332+scale, INK, 3)
    text(round(344+scale), 665, '1 m', 17)
    text(1284, 665, 'Each pair shares a planned step count. Tracks show measured travel.',
         18, SLATE, 400, 'end')
    text(36, 695, 'Backgrounds show the first frontier-view map in each pair. '
         'Gray includes unknown space and areas outside that map.', 17, SLATE)
    svg.append('</svg>')
    return '\n'.join(svg) + '\n'
