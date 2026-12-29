"""Overlay three Gazebo trial logs on the saved TurtleBot3 trinary map."""

import argparse
from dataclasses import dataclass
from itertools import groupby
import json
from math import cos, sin
from pathlib import Path
from xml.sax.saxutils import escape

from my_robot.frontiers import FREE, OCCUPIED, UNKNOWN
from my_robot.map_report import grid_paths, load_map

MAP = Path(__file__).resolve().parents[2] / 'maps/my_map_trinary.yaml'
INK, MUTED, PALE = '#15384a', '#476477', '#d6e4eb'
ROUTES = ('#007969', '#6a4bc1', '#ca4f18')


@dataclass
class Trial:
    """A complete action history, with an optional measured terminal pose."""

    run: str
    goal: str
    target: list
    points: list
    status: str
    seconds: float
    error: float | None
    length: float | None


def read_trials(path):
    """Use the attempts already validated and measured by Nav2 Run Bench."""
    rows = json.loads(path.read_text(encoding='utf-8-sig'))['attempts']
    if len(rows) != 3:
        raise ValueError('Expected three Gazebo trials')
    trials = []
    for row in rows:
        if (row['map_id'] != MAP.stem or row['frame'] != 'map'
                or row['issues'] or not row['trace']):
            raise ValueError(f"Expected a complete trial on {MAP.stem} in the map frame")
        trials.append(Trial(row['run_id'], row['goal_id'], row['target'], row['trace'],
                            row['outcome'], row['duration_s'], row['final_error_m'],
                            row['sampled_path_m']))
    return trials


def render(trials):
    """Keep positions in map coordinates. Only the numbered labels are offset."""
    grid = load_map(MAP)
    ox, oy, yaw = grid.origin
    left, top, scale = 28, 25, 4.6
    ppm = scale / grid.resolution
    colors = {UNKNOWN: PALE, FREE: '#ffffff', OCCUPIED: INK}
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="660" '
        'viewBox="0 0 1200 660" font-family="Arial, sans-serif">',
        '<title>Nav2 in Gazebo · TurtleBot3 Burger</title>',
        '<desc>Three isolated runs on the saved nine-pillar map. Lines connect sampled '
        'positions. Rings show requested goals and dots show measured terminal poses.</desc>',
        '<rect width="1200" height="660" fill="#f6f9fb"/>',
        f'<g transform="translate({left} {top}) scale({scale})" shape-rendering="crispEdges">',
        f'<rect width="{grid.width}" height="{grid.height}" fill="{PALE}"/>',
        *grid_paths(grid, colors, grid.data.__getitem__),
        '</g>',
    ]

    def project(point):
        dx, dy = point[0] - ox, point[1] - oy
        u = (dx * cos(yaw) + dy * sin(yaw)) / grid.resolution
        v = (dy * cos(yaw) - dx * sin(yaw)) / grid.resolution
        if not (0 <= u < grid.width and 0 <= v < grid.height):
            raise ValueError(f'Point {point} lies outside {MAP.stem}')
        return left + u * scale, top + (grid.height - v) * scale

    def text(x, y, value, size=19, color=INK, weight=400, anchor='start'):
        svg.append(f'<text x="{x:.2f}" y="{y:.2f}" fill="{color}" font-size="{size}" '
                   f'font-weight="{weight}" text-anchor="{anchor}">{escape(str(value))}</text>')

    def circle(x, y, radius, fill, stroke='white', width=2):
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{fill}" '
                   f'stroke="{stroke}" stroke-width="{width}"/>')

    def number(x, y, i, color):
        circle(x, y, 17, color)
        text(x, y + 7, i, 20, 'white', 700, 'middle')

    def start(x, y):
        svg.append(f'<path d="M{x:.2f} {y-10:.2f}l10 10-10 10-10-10Z" fill="{INK}" '
                   'stroke="white" stroke-width="2"/>')

    for trial, color in zip(trials, ROUTES):
        points = [p for p, _ in groupby(map(project, trial.points))]
        if len(points) > 1:
            coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in points)
            svg.append(f'<polyline points="{coords}" stroke="{color}" fill="none" '
                       'stroke-width="4.5" stroke-linecap="round" stroke-linejoin="round"/>')
    for i, (trial, color) in enumerate(zip(trials, ROUTES), 1):
        x, y = project(trial.target)
        # Label these three budgets outward, away from the shared start.
        side = -1 if x < left + grid.width * scale / 2 else 1
        bx = left + 53 if side < 0 else left + grid.width * scale - 53
        svg.append(f'<path d="M{x+side*14:.2f} {y:.2f}H{bx:.2f}" stroke="{color}" '
                   'stroke-width="2" stroke-dasharray="4 3"/>')
        number(bx, y, i, color)
        circle(x, y, 13, 'none', color, 2.5)
        if trial.error is not None:
            circle(*project(trial.points[-1]), 5.5, color)
    for trial in trials:
        start(*project(trial.points[0]))

    start(42, 624)
    text(62, 631, 'Start')
    circle(157, 624, 12, 'none', INK, 2.5)
    text(178, 631, 'Target')
    circle(291, 624, 6, INK)
    text(308, 631, 'Final pose')
    svg.append(f'<path d="M485 617v10h{ppm:g}v-10" fill="none" stroke="{INK}" stroke-width="3"/>')
    text(485 + ppm/2, 615, '1 m', 17, INK, 700, 'middle')

    passed = sum(trial.status == 'succeeded' for trial in trials)
    text(660, 60, 'TURTLEBOT3 BURGER   /   NAV2 IN GAZEBO', 18, '#007365', 700)
    text(658, 125, f'{passed} of 3 succeeded', 47, INK, 700)
    text(660, 163, 'Sampled odometry in the map frame', 21, MUTED)
    for i, (trial, color) in enumerate(zip(trials, ROUTES), 1):
        y = 196 + (i - 1) * 134
        svg.append(f'<g><title>{escape(trial.run)} / {escape(trial.goal)}</title>'
                   f'<path d="M660 {y}H1162" stroke="#bfd0d9"/>')
        number(678, y + 37, i, color)
        budget = trial.run.removesuffix('m')
        label = (f'{budget} m grid budget'
                 if trial.run.endswith('m') and budget.replace('.', '', 1).isdigit()
                 else trial.run[:15])
        text(711, y + 45, label, 24, INK, 700)
        status = trial.status.replace('_', ' ').capitalize()
        text(1162, y + 44, status, 21, '#007365' if status == 'Succeeded' else '#ad411b',
             700, 'end')
        length = f'{trial.length:.2f} m' if len(trial.points) > 1 else '—'
        error = f'{100 * trial.error:.1f} cm' if trial.error is not None else '—'
        for x, label, value in ((662, 'Sampled path', length),
                                (858, 'Sim time', f'{trial.seconds:.2f} s'),
                                (1029, 'End error', error)):
            text(x, y + 80, label, 17, MUTED)
            text(x, y + 111, value, 24, INK, 700)
        svg.append('</g>')
    for x, kind, label in ((661, OCCUPIED, 'Occupied'), (790, UNKNOWN, 'Unknown'),
                           (922, FREE, 'Free')):
        svg.append(f'<rect x="{x}" y="615" width="18" height="18" '
                   f'fill="{colors[kind]}" stroke="#9aafbb"/>')
        text(x + 26, 631, label, 18)
    text(1162, 631, f'{100 * grid.resolution:g} cm per cell', 18, MUTED, anchor='end')
    return '\n'.join(svg + ['</svg>', ''])


def main():
    """Write a fresh SVG from the report.json produced by run.sh."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('svg', type=Path)
    args = parser.parse_args()
    try:
        figure = render(read_trials(args.report))
        with args.svg.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(figure)
    except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
