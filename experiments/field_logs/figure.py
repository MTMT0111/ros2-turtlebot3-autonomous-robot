"""Rebuild the three live SLAM snapshots and two proposed routes as an SVG."""

import argparse
import json
from math import isclose
from pathlib import Path

from my_robot.frontiers import FREE, OCCUPIED, UNKNOWN
from my_robot.map_report import grid_paths, load_map
from .explore import cell, measure


ONLINE = Path(__file__).with_name('online')


def render(folder: Path = ONLINE) -> str:
    """Use metric map coordinates throughout, including when the map grows."""
    folder = Path(folder)
    run = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
    names = ['stop0', 'stop1', 'stop2']
    grids = [load_map(folder / f'{name}.yaml') for name in names]
    proposals = [leg['proposal'] for leg in run['legs']]
    if len(proposals) != 2:
        raise ValueError('Expected two completed exploration legs')
    known = [len(g.data) - g.data.count(UNKNOWN) for g in grids]
    res = grids[0].resolution
    for name, g, n in zip(names, grids, known):
        metadata = run['maps'][name]
        if not g.origin or g.origin[2] != 0 or g.resolution != res:
            raise ValueError('Expected axis-aligned maps of equal resolution')
        if (metadata['size'] != [g.width, g.height] or metadata['known'] != n
                or list(g.origin) != metadata['origin']):
            raise ValueError(f'{name} metadata disagrees with the saved map')
    outcomes = [measure(grids[i], grids[i+1], p) for i, p in enumerate(proposals)]
    for i, observed in enumerate(outcomes):
        if (observed['free'] != run['legs'][i]['changes']['free']
                or known[i+1] - known[i] != run['legs'][i]['net_known']):
            raise ValueError(f'Unexpected classifications for leg {i+1}')

    xmin = min(g.origin[0] for g in grids)
    ymin = min(g.origin[1] for g in grids)
    xmax = max(g.origin[0] + g.width*res for g in grids)
    ymax = max(g.origin[1] + g.height*res for g in grids)
    scale = 388 / (xmax - xmin)  # pixels per metre
    height = (ymax - ymin) * scale
    delta = known[-1] - known[0]
    ink, gray, pale = '#14364a', '#415d70', '#c6d7e1'
    blue, orange, green = '#2759b1', '#d44911', '#007261'
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="790" '
        'viewBox="0 0 1280 790" font-family="Arial, sans-serif" role="img">',
        '<title>TurtleBot3 frontier selection during online mapping in Gazebo</title>',
        f'<desc>Three snapshots contain {known[0]}, {known[1]} and {known[2]} known cells. '
        'Blue paths are plans. Orange targets are checked at the same map coordinates '
        'in the next snapshot. Green marks those now labeled free.</desc>',
        '<defs><pattern id="outside" patternUnits="userSpaceOnUse" width="10" height="10">'
        '<path d="M0 10L10 0" stroke="#bfced7"/></pattern></defs>',
        '<rect width="1280" height="790" fill="#f6f9fa"/>',
        f'<rect width="1280" height="126" fill="{ink}"/>',
    ]

    def text(x, y, label, size=18, color=ink, bold=False, anchor='start'):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" '
                   f'font-weight="{700 if bold else 400}" text-anchor="{anchor}">{label}</text>')

    def circle(x, y, r, fill, border='none', stroke=1):
        svg.append(f'<circle cx="{x:.3f}" cy="{y:.3f}" r="{r}" fill="{fill}" '
                   f'stroke="{border}" stroke-width="{stroke}"/>')

    text(34, 38, 'TURTLEBOT3   /   GAZEBO SIMULATION   /   SLAM TOOLBOX', 16, '#87e4ce', True)
    text(33, 93, 'Two live frontier plans', 42, 'white', True)
    text(741, 38, 'KNOWN CELLS', 16, '#87e4ce', True)
    text(741, 93, f'{delta:+,}', 38, 'white', True)
    text(991, 38, 'NET KNOWN AREA', 16, '#87e4ce', True)
    text(991, 93, f'{delta*res**2:+.4f} m²', 38, 'white', True)

    for i, (name, g) in enumerate(zip(names, grids)):
        left, top = 34 + 412*i, 221
        stamp = run['maps'][name]['stamp_ns'] / 1e9
        text(left, 168, f'Stop {i}', 25, ink, True)
        text(left + 388, 168, f'{stamp:.3f} s', 19, gray, False, 'end')
        text(left, 201, f'{known[i]:,} known cells', 20, gray)
        if i:
            text(left + 388, 201, f'{known[i]-known[i-1]:+,}', 20, green, True, 'end')

        def project(x, y):
            return left + (x - xmin)*scale, top + (ymax - y)*scale

        x0, y0 = project(g.origin[0], g.origin[1] + g.height*res)
        svg.append(f'<rect x="{left}" y="{top}" width="388" height="{height:.3f}" '
                   'fill="url(#outside)" stroke="#a6bac7"/>')
        svg.append(f'<g transform="translate({x0:.6f} {y0:.6f}) scale({res*scale:.8f})" '
                   'shape-rendering="crispEdges">')
        svg.append(f'<rect width="{g.width}" height="{g.height}" fill="{pale}"/>')
        svg.extend(grid_paths(g, {FREE: 'white', OCCUPIED: ink}, g.data.__getitem__))
        svg.append('</g>')

        if i < len(proposals):
            p = proposals[i]
            route = [project(*g.map_xy(index)) for index in p['path']]
            gx, gy = route[-1]
            radius = p['reach_m'] * scale
            svg.append(f'<circle cx="{gx:.3f}" cy="{gy:.3f}" r="{radius:.3f}" '
                       f'fill="none" stroke="{blue}" stroke-width="1.4" stroke-dasharray="4 4"/>')
            points = ' '.join(f'{x:.3f},{y:.3f}' for x, y in route)
            svg.append(f'<polyline points="{points}" fill="none" stroke="{blue}" '
                       'stroke-width="3.5" stroke-linejoin="round"/>')
            circle(*route[0], 4, blue, 'white', 1.5)
            circle(gx, gy, 6, 'white', blue, 3)
            for index in p['visible']:
                x, y = project(*g.map_xy(index))
                svg.append(f'<rect x="{x-2.4:.3f}" y="{y-2.4:.3f}" '
                           f'width="4.8" height="4.8" fill="{orange}"/>')
            text(left, 622, f'Plan {i+1}   ·   {p["grid_path_m"]:.2f} m', 23, blue, True)
            text(left, 657, f'{len(p["visible"])} frontier cells targeted', 20, gray)
        else:
            text(left, 622, 'Final snapshot', 23, ink, True)
            text(left, 657, f'{g.width} × {g.height} cells   ·   {100*res:g} cm per cell', 20, gray)

        if i:
            # Keep the original metric centers even if the next grid origin shifts.
            targets = proposals[i-1]['visible']
            for index in targets:
                xy = grids[i-1].map_xy(index)
                j = cell(g, *xy)
                if j is not None and g.data[j] == FREE:
                    circle(*project(*xy), 2.6, green)
            count = outcomes[i-1]['free']
            text(left, 690, f'Plan {i}   ·   {count}/{len(targets)} now free', 20, green, True)
        else:
            text(left, 690, f'{proposals[0]["budget_m"]:g} m path budget', 20, gray)

    svg.append('<path d="M34 710H1246" stroke="#bdced8"/>')
    for x, color, label in [(34, 'white', 'Free'), (126, ink, 'Occupied'), (251, pale, 'Unknown'),
                            (380, 'url(#outside)', 'Outside'), (498, orange, 'Target')]:
        svg.append(f'<rect x="{x}" y="728" width="14" height="14" fill="{color}" stroke="#8ca4b3"/>')
        text(x+22, 741, label, 16)
    circle(610, 735, 7, green)
    text(625, 741, 'Free at next stop', 16)
    circle(799, 735, 6, 'white', blue, 2.5)
    text(814, 741, 'Planned viewpoint', 16)
    if isclose(proposals[0]['reach_m'], proposals[1]['reach_m']):
        svg.append(f'<path d="M984 735h29" stroke="{blue}" stroke-width="2" stroke-dasharray="4 4"/>')
        text(1021, 741, f'{proposals[0]["reach_m"]:g} m viewing range', 16)
    text(34, 773, 'Original map centers are checked at the next stop. '
         'Net area includes map expansion and updates throughout both drives.', 17, gray)
    svg.append('</svg>')
    return '\n'.join(svg) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New SVG filename')
    args = parser.parse_args()
    try:
        figure = render()
        with args.output.open('x', encoding='utf-8', newline='\n') as output:
            output.write(figure)
    except (OSError, KeyError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
