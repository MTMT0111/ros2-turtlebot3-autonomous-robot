"""Re-score the cells containing the latest observed Nav2 endpoints on the saved map."""

import argparse
import json
from math import cos, dist, floor, sin
from pathlib import Path

from my_robot.map_report import load_map
from my_robot.viewpoints import plan_views

MAP = Path(__file__).resolve().parents[2] / 'maps/my_map_trinary.yaml'


def cell_at(grid, xy):
    """Invert Grid.map_xy. The right and top edges lie outside the map."""
    ox, oy, yaw = grid.origin
    dx, dy = xy[0] - ox, xy[1] - oy
    x = floor((dx * cos(yaw) + dy * sin(yaw)) / grid.resolution)
    y = floor((-dx * sin(yaw) + dy * cos(yaw)) / grid.resolution)
    if 0 <= x < grid.width and 0 <= y < grid.height:
        return y * grid.width + x
    return None


def score(report):
    grid = load_map(MAP)
    plan = plan_views(grid, (25, 50), 0.15, 0.60)
    choices = {f'{steps * grid.resolution:.2f}m': i for steps, i in plan.tradeoffs}
    start = grid.map_xy(50 * grid.width + 25)
    results = []
    for row in report['attempts']:
        target = choices.get(row['run_id'])
        if (target is None or row['map_id'] != MAP.stem or row['frame'] != 'map'
                or dist(row['target'], grid.map_xy(target)) > 1e-6
                or dist(row['start'], start) > 0.02 or row['issues']):
            raise ValueError(f"Unexpected viewpoint or inconsistent events for {row['run_id']}")
        final = cell_at(grid, row['trace'][-1]) if row['ends_at_result'] else None
        eligible = final in plan.reachable
        observed = plan.visible.get(final, set())
        planned = plan.visible[target]
        results.append({
            'run_id': row['run_id'], 'outcome': row['outcome'],
            'target_cell': [target % grid.width, target // grid.width],
            'result_cell': [final % grid.width, final // grid.width] if final is not None else None,
            'visible_at_target': len(planned),
            'visible_at_result': len(observed) if eligible else None,
            'same_frontiers': len(planned & observed) if eligible else None,
        })
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path, help='JSON output from Nav2 Run Bench')
    args = parser.parse_args()
    print(json.dumps(score(json.loads(args.report.read_text(encoding='utf-8-sig'))), indent=2))
