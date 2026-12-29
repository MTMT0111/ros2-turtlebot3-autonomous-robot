"""Compare world-reference and estimated goal distances at Nav2 action return."""

import argparse
import csv
import json
from math import ceil, dist, isclose, isfinite
from pathlib import Path
from xml.sax.saxutils import escape

from .localization import BUDGETS, analyze, read_samples


MODES = {'fixed': 'Fixed alignment', 'amcl': 'AMCL · nominal initial mean',
         'amcl-offset': 'AMCL · offset initial mean'}
REPEATS = ('1', '2')
INK, MUTED, RULE = '#123449', '#456075', '#cddbe2'
GREEN, ORANGE = '#007567', '#be461a'


def load_groups(root):
    """Require matched targets, distinct attempts and a measured pose at action return."""
    groups, goals, targets = {}, set(), {}
    tolerance = None
    for mode in MODES:
        runs = []
        for repeat in REPEATS:
            folder = root / mode / repeat
            rows = analyze(folder)
            for budget, row in zip(BUDGETS, rows, strict=True):
                trial = folder / budget
                meta = json.loads((trial / 'trial.json').read_text(encoding='utf-8-sig'))
                if row['localization'] != mode:
                    raise ValueError(f'{trial}: unexpected localization condition')
                goal = meta['goal_id']
                if not goal or goal in goals:
                    raise ValueError(f'{trial}: missing or repeated goal ID')
                goals.add(goal)
                if tolerance is None:
                    tolerance = meta['xy_tolerance_m']
                if (not isfinite(tolerance) or tolerance <= 0
                        or meta['xy_tolerance_m'] != tolerance):
                    raise ValueError(f'{trial}: expected a common positive XY tolerance')
                previous = targets.setdefault(budget, row['target'])
                if dist(previous, row['target']) > 1e-9:
                    raise ValueError(f'{trial}: target changed between runs')
                # A timeout or stale odometry can leave only a pre-result sample.
                last = read_samples(trial / 'localization.csv')[-1]
                if (meta.get('result_position') != [last.tx, last.ty]
                        or meta['odom_stamp_ns'] != last.odom_ns
                        or not isclose(row['sample_span_s'], row['duration_s'], abs_tol=1e-9)):
                    raise ValueError(f'{trial}: no paired measurement at action return')
            runs.append(rows)
        # Keep the two repeats of each budget together in display order.
        groups[mode] = [row for pair in zip(*runs, strict=True) for row in pair]
    return groups, tolerance


def render(groups, tolerance):
    """Use a single centimetre scale and count threshold crossings before rounding."""
    all_rows = [row for mode in MODES for row in groups[mode]]
    amcl = groups['amcl'] + groups['amcl-offset']
    success = sum(r['status'] == 'succeeded' for r in all_rows)
    limit = 100 * tolerance
    maximum = max(100 * max(r['truth_goal_error_m'], r['estimated_goal_error_m'])
                  for r in all_rows)
    step = max(1, ceil(max(maximum, limit) / 4))

    def exceeded(rows):
        return sum(row['truth_goal_error_m'] > tolerance for row in rows)

    title = (f'{exceeded(amcl)} of {len(amcl)} AMCL runs ended more than '
             f'{limit:g} cm from the target')
    subtitle = f'Nav2 reported success on {success} of {len(all_rows)} actions'
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1260" height="668" '
        'viewBox="0 0 1260 668" font-family="Arial, Helvetica, sans-serif">',
        f'<title>{title}</title>',
        f'<desc>{subtitle}. Threshold counts use Gazebo world positions. '
        'Both repeats of each grid budget are plotted on a shared scale.</desc>',
        '<rect width="1260" height="668" fill="#f7fafb"/>',
        f'<rect width="1260" height="144" fill="{INK}"/>',
    ]

    def text(x, y, value, size=16, color=INK, weight=400, anchor='start'):
        svg.append(f'<text x="{x:.2f}" y="{y:.2f}" fill="{color}" font-size="{size}" '
                   f'font-weight="{weight}" text-anchor="{anchor}">{escape(str(value))}</text>')

    def line(x1, y1, x2, y2, stroke=RULE, width=1, dash='none'):
        svg.append(f'<path d="M{x1:.2f} {y1:.2f}L{x2:.2f} {y2:.2f}" stroke="{stroke}" '
                   f'stroke-width="{width}" stroke-dasharray="{dash}"/>')

    def dot(x, y, fill, stroke, radius):
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{fill}" '
                   f'stroke="{stroke}" stroke-width="2"/>')

    text(36, 36, 'TURTLEBOT3 BURGER   /   GAZEBO', 16, '#8fe2d0', 700)
    text(1224, 36, subtitle, 18, '#ffffff', 700, 'end')
    text(36, 86, title, 39, '#ffffff', 700)
    text(36, 121, 'Distance to the requested goal at action return, using the Gazebo world '
         'pose mapped into the saved grid.', 20, '#d0e1ed')

    for i, mode in enumerate(MODES):
        rows = groups[mode]
        left = 36 + i * 411
        right = left + 366
        if i:
            line(left - 23, 177, left - 23, 547)
        text(left, 194, MODES[mode], 23, INK, 700)
        count = exceeded(rows)
        color = ORANGE if count else GREEN
        text(left, 241, f'{count} / {len(rows)}', 34, color, 700)
        text(left + 96, 239, f'beyond {limit:g} cm', 19, MUTED)

        def x(cm):
            return left + 86 + 216 * cm / (4 * step)

        text(left, 285, 'Budget', 15, MUTED, 700)
        text(right, 285, 'World', 15, MUTED, 700, 'end')
        for tick in range(5):
            at = x(tick * step)
            text(at, 285, tick * step, 15, MUTED, 400, 'middle')
            line(at, 299, at, 543, '#d9e4e9')
        line(x(limit), 299, x(limit), 543, ORANGE, 1.8, '5 4')

        for j, row in enumerate(rows):
            repeat = j % len(REPEATS)
            y = 323 + 82 * (j // len(REPEATS)) + 30 * repeat
            if not repeat:
                if j:
                    line(left, y - 26, right, y - 26)
                text(left, y + 21, f'{row["budget_m"]:.2f} m', 17, INK, 700)
            world = row['truth_goal_error_m'] * 100
            estimate = row['estimated_goal_error_m'] * 100
            color = ORANGE if row['truth_goal_error_m'] > tolerance else GREEN
            svg.append(f'<g><title>Run {repeat + 1} · {row["budget_m"]:.2f} m budget · '
                       f'world {world:.3f} cm · estimate {estimate:.3f} cm</title>')
            line(x(estimate), y, x(world), y, '#8298a6', 2)
            dot(x(estimate), y, '#ffffff', INK, 8)
            dot(x(world), y, color, '#ffffff', 6)
            text(right, y + 6, f'{world:.2f}', 17, color, 700, 'end')
            svg.append('</g>')

    line(36, 565, 1224, 565)
    dot(44, 599, '#ffffff', INK, 8)
    text(62, 605, 'Estimated distance', 17)
    dot(271, 599, GREEN, '#ffffff', 6)
    text(288, 605, 'World distance within tolerance', 17)
    dot(594, 599, ORANGE, '#ffffff', 6)
    text(611, 605, 'World distance beyond tolerance', 17)
    line(928, 599, 960, 599, ORANGE, 1.8, '5 4')
    text(970, 605, f'{limit:g} cm XY tolerance', 17)
    text(36, 643, 'Distances in centimetres. Each grid budget has two runs, shown top to bottom.',
         16, MUTED)
    text(1224, 643, 'Fixed alignment uses the world pose directly.', 16, MUTED, 400, 'end')
    return '\n'.join(svg + ['</svg>', ''])


def main():
    """Write a fresh comparison figure from six three-goal captures."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials_root', type=Path)
    parser.add_argument('svg', type=Path)
    args = parser.parse_args()
    try:
        figure = render(*load_groups(args.trials_root))
        with args.svg.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(figure)
    except (ValueError, KeyError, TypeError, OSError, OverflowError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
