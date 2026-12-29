"""Rank frontier viewpoints on a trinary map. Coordinates are zero-based from bottom left."""

import argparse
import json
from pathlib import Path

from my_robot.frontiers import FREE, OCCUPIED, UNKNOWN
from my_robot.map_report import Grid, grid_paths, load_map
from my_robot.viewpoints import Plan, plan_views


def summarize(grid: Grid, plan: Plan) -> dict:
    """Keep reachability, visibility from one viewpoint and travel distance separate."""
    def xy(i):
        return [i % grid.width, i // grid.width]

    seen = set().union(*plan.visible.values())
    result = {
        'frontiers': len(seen) + len(plan.blocked) + len(plan.disconnected),
        'observable': len(seen),
        'no_clear_view': [xy(i) for i in sorted(plan.blocked)],
        'disconnected_only': [xy(i) for i in sorted(plan.disconnected)],
        'reachable_centers': len(plan.reachable),
        'candidate_centers': len(plan.visible),
        'budget_m': plan.budget_m,
        'tradeoffs': [
            {'cell': xy(i), 'path_m': steps * grid.resolution,
             'visible_count': len(plan.visible[i])}
            for steps, i in plan.tradeoffs
        ],
        'best': None,
    }
    if plan.path:
        endpoint = plan.path[-1]
        result['best'] = {
            'cell': xy(endpoint),
            'visible_count': len(plan.visible[endpoint]),
            'visible_cells': [xy(i) for i in sorted(plan.visible[endpoint])],
            'path_m': (len(plan.path) - 1) * grid.resolution,
            'path': [xy(i) for i in plan.path],
        }
    return result


def render_view(grid: Grid, plan: Plan, radius: float, reach: float) -> str:
    """Draw a static route with its observation rays and a separate coverage breakdown."""
    w, h = grid.width, grid.height
    stats = summarize(grid, plan)
    best = stats['best']
    ink, teal, orange = '#15384a', '#04776e', '#d84c13'
    colors = {UNKNOWN: '#d1e0e7', FREE: '#ffe2c3', OCCUPIED: ink,
              'reachable': '#ffffff', 'seen': orange}
    seen = plan.visible[plan.path[-1]] if best else set()

    def kind(i):
        if i in seen:
            return 'seen'
        return 'reachable' if i in plan.reachable else grid.data[i]

    scale = min(544 / w, 524 / h)
    dx, dy = 304 - w * scale / 2, 294 - h * scale / 2
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="620" '
        'viewBox="0 0 1080 620" font-family="Arial, sans-serif">',
        '<title>Reachable cell centers and the highest-coverage observation point</title>',
        '<rect width="1080" height="620" fill="#f6f9fa"/>',
        f'<g transform="translate({dx:g} {dy:g}) scale({scale:.9g})">',
        f'<rect width="{w}" height="{h}" fill="{colors[UNKNOWN]}"/>',
        '<g shape-rendering="crispEdges">',
        *grid_paths(grid, colors, kind),
        '</g>',
    ]

    def center(i):
        return f'{i % w + 0.5},{h - i // w - 0.5}'

    if best:
        route = ' '.join(center(i) for i in plan.path)
        endpoint = center(plan.path[-1])
        rays = ''.join(f'M{endpoint}L{center(i)}' for i in sorted(seen))
        svg.append(f'<path d="{rays}" stroke="{orange}" stroke-opacity="0.65" '
                   'stroke-width="0.41" fill="none"/>')
        svg.append(f'<polyline points="{route}" stroke="{teal}" stroke-width="1.15" '
                   'fill="none" stroke-linejoin="round"/>')
        for i, color in [(plan.path[0], teal), (plan.path[-1], orange)]:
            x, y = center(i).split(',')
            svg.append(f'<circle cx="{x}" cy="{y}" r="1.9" fill="{color}" '
                       'stroke="white" stroke-width="0.45"/>')
    svg.append('</g>')

    def label(x, y, content, size=21, weight=400, color=ink):
        svg.append(f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" '
                   f'font-weight="{weight}">{content}</text>')

    for x, name, color in [(32, 'Reachable', 'white'), (194, 'Excluded free', colors[FREE]),
                           (380, 'Route', teal), (488, 'View', orange)]:
        svg.append(f'<rect x="{x}" y="580" width="16" height="16" '
                   f'fill="{color}" stroke="#8ca3af"/>')
        label(x + 24, 595, name, 19)
    title = ('ONE VIEWPOINT' if plan.budget_m is None else f'PATH LIMIT {plan.budget_m:g} m')
    label(619, 62, f'OFFLINE   /   {title}', 18, 700, teal)
    label(619, 132, f'{len(seen):,} of {stats["frontiers"]:,}', 49, 700)
    missing = 'no view within budget' if plan.tradeoffs else 'no reachable viewpoint'
    label(619, 173, 'frontier cells in view' if best else missing, 24)
    svg.append('<path d="M619 211h420 M619 410h420" stroke="#bfd0d9" stroke-width="2"/>')
    rows = [('Reachable centers', len(plan.reachable)),
            ('Centers with a view', len(plan.visible)),
            ('Frontiers seen across all views', stats['observable'])]
    for i, (name, count) in enumerate(rows):
        label(619, 260 + 53 * i, name, 20)
        label(959, 260 + 53 * i, f'{count:,}', 23, 700, teal)
    if best:
        label(619, 464, f'{best["path_m"]:.2f} m grid path', 29, 700)
        label(619, 506, f'Cell {best["path"][0]}  →  {best["cell"]}', 22)
    label(619, 571, f'Radius {radius:g} m   /   View range {reach:g} m', 21, 700)
    svg.append('</svg>')
    return '\n'.join(svg) + '\n'


def goal_templates(grid: Grid, plan: Plan, map_id: str) -> str:
    """Serialize all non-dominated alternatives as unexecuted input to nav2-run-bench."""
    if not plan.path:
        raise ValueError('No viewpoint qualifies for export')
    lines = []
    for steps, i in plan.tradeoffs:
        if steps >= len(plan.path):
            break
        lines.append(json.dumps({
            'run_id': 'plan-only', 'goal_id': f'view-{i}', 'event': 'goal', 't_ns': 0,
            'frame': 'map', 'map_id': map_id, 'start': grid.map_xy(plan.path[0]),
            'target': grid.map_xy(i),
        }, allow_nan=False))
    return '\n'.join(lines) + '\n'


def main():
    """Print the grid plan in JSON and optionally save an SVG."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path, nargs='?', default=Path('maps/my_map_trinary.yaml'))
    parser.add_argument('--start', nargs=2, type=int, default=(25, 50), metavar=('X', 'Y'))
    parser.add_argument('--radius', type=float, default=0.15, help='Disk radius in meters')
    parser.add_argument('--range', dest='reach', type=float, default=0.60,
                        help='Maximum viewing distance in meters')
    parser.add_argument('--svg', type=Path, help='New SVG path for the selected route')
    parser.add_argument('--max-path', type=float, help='Maximum grid travel in metres')
    parser.add_argument('--goals', type=Path, help='New JSONL file of plan-only goal templates')
    args = parser.parse_args()
    try:
        grid = load_map(args.map)
        plan = plan_views(grid, tuple(args.start), args.radius, args.reach, args.max_path)
        if args.goals and args.svg and args.goals.resolve() == args.svg.resolve():
            raise ValueError('Use different goal and SVG filenames')
        if any(path and path.exists() for path in (args.goals, args.svg)):
            raise ValueError('Output already exists. Choose new filenames')
        if args.goals:
            goals = goal_templates(grid, plan, args.map.stem)
            with args.goals.open('x', encoding='utf-8', newline='\n') as output:
                output.write(goals)
        if args.svg:
            with args.svg.open('x', encoding='utf-8', newline='\n') as output:
                output.write(render_view(grid, plan, args.radius, args.reach))
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    print(json.dumps({'start': args.start, 'radius_m': args.radius, 'range_m': args.reach,
                      'resolution_m': grid.resolution, **summarize(grid, plan)}))


if __name__ == '__main__':
    main()
