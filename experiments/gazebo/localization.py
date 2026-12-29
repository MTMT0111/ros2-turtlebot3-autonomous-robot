"""Compare paired AMCL and world-reference poses in the saved map frame.

Each localization.csv row has equal weight. Times are integer nanoseconds, positions
are metres and yaw is in radians. The signed yaw residual is estimate minus truth
wrapped to [-pi, pi). Last-sample distances do not determine action status.
"""

import argparse
import csv
from itertools import pairwise
import json
from math import ceil, dist, floor, fsum, isfinite, log10, pi, sqrt, tau
from pathlib import Path
from typing import NamedTuple
from xml.sax.saxutils import escape


BUDGETS = ('1.25', '2.30', '4.30')
HEADER = ['t_ns', 'odom_ns', 'tx', 'ty', 'tyaw', 'ex', 'ey', 'eyaw']
STATUSES = ('succeeded', 'aborted', 'rejected', 'canceled', 'timed_out', 'incomplete')
LABELS = {'fixed': 'Fixed alignment', 'amcl': 'AMCL · nominal start',
          'amcl-offset': 'AMCL · offset start'}


class Sample(NamedTuple):
    """One paired observation in map coordinates with two original timestamps."""

    t_ns: int
    odom_ns: int
    tx: float
    ty: float
    tyaw: float
    ex: float
    ey: float
    eyaw: float


def _timestamp(value):
    if not value.isascii() or not value.isdecimal() or int(value) >= 2**63:
        raise ValueError('expected nonnegative int64 nanoseconds')
    return int(value)


def read_samples(path):
    """Require all pairs in recorded order, preserving repeated clock ticks."""
    rows = []
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream, strict=True)
        if next(reader, None) != HEADER:
            raise ValueError(f'{path}: expected {",".join(HEADER)}')
        for fields in reader:
            try:
                if len(fields) != len(HEADER):
                    raise ValueError('expected exactly eight fields')
                pair = Sample(*map(_timestamp, fields[:2]), *map(float, fields[2:]))
                if not all(map(isfinite, pair[2:])):
                    raise ValueError('expected finite positions and yaw')
                if rows and (pair.t_ns < rows[-1].t_ns or pair.odom_ns < rows[-1].odom_ns):
                    raise ValueError('timestamps must not go backwards')
                rows.append(pair)
            except ValueError as exc:
                raise ValueError(f'{path}:{reader.line_num}: {exc}') from exc
    if not rows:
        raise ValueError(f'{path}: no paired samples')
    return rows


def _metadata(folder):
    path = folder / 'trial.json'
    meta = json.loads(path.read_text(encoding='utf-8-sig'))
    if not isinstance(meta, dict) or meta.get('status') not in STATUSES:
        raise ValueError(f'{path}: expected a recorded action status')
    if meta.get('budget_m', float(folder.name)) != float(folder.name):
        raise ValueError(f'{path}: budget_m does not match the directory')
    target = meta.get('target')
    if (not isinstance(target, list) or len(target) != 2
            or not all(type(x) in (float, int) and isfinite(x) for x in target)):
        raise ValueError(f'{path}: expected a finite [x, y] target in metres')
    duration = meta.get('duration_s')
    if type(duration) not in (float, int) or not isfinite(duration) or duration < 0:
        raise ValueError(f'{path}: expected a finite nonnegative duration_s')
    return meta


def _rms(values):
    return sqrt(fsum(v * v for v in values) / len(values))


def _trial(folder):
    meta = _metadata(folder)
    mode = meta.get('localization', 'amcl')
    if mode not in LABELS:
        raise ValueError(f'{folder}: unknown localization condition')
    rows = read_samples(folder / 'localization.csv')
    position = [dist((p.tx, p.ty), (p.ex, p.ey)) for p in rows]
    yaw = [(p.eyaw - p.tyaw + pi) % tau - pi for p in rows]
    # Subtract integer timestamps first to preserve sub-microsecond differences.
    times = [(p.t_ns - rows[0].t_ns) / 1e9 for p in rows]
    end = rows[-1]
    target = meta['target']
    metrics = {
        'localization': mode,
        'budget_m': float(folder.name),
        'target': target,
        'status': meta['status'],
        'duration_s': meta['duration_s'],
        'samples': len(rows),
        'sample_span_s': times[-1],
        'max_abs_skew_ms': max(abs(p.t_ns - p.odom_ns) for p in rows) / 1e6,
        'max_gap_s': max(((b.t_ns - a.t_ns) / 1e9 for a, b in pairwise(rows)), default=None),
        'position_rmse_m': _rms(position),
        'position_max_m': max(position),
        'position_final_m': position[-1],
        'yaw_rmse_rad': _rms(yaw),
        'yaw_max_rad': max(map(abs, yaw)),
        'yaw_final_rad': yaw[-1],
        'estimated_goal_error_m': dist((end.ex, end.ey), target),
        'truth_goal_error_m': dist((end.tx, end.ty), target),
    }
    if any(isinstance(v, float) and not isfinite(v) for v in metrics.values()):
        raise ValueError(f'{folder}: localization metric overflow')
    return metrics, list(zip(times, position))


def _tick(maximum):
    """Choose a ceiling in four equal intervals using familiar axis steps."""
    goal = max(maximum, .01) / 4
    unit = 10 ** floor(log10(goal))
    return next(k * unit for k in (1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10)
                if k * unit >= goal)


def render(trials):
    """Draw synchronized axis scales for all budgets and final distance pairs."""
    mode = trials[0][0]['localization']
    estimate = 'Fixed' if mode == 'fixed' else 'AMCL'
    ink, muted, rule = '#15384a', '#486477', '#c9d9e1'
    colors = ('#007969', '#6a4bc1', '#ca4f18')
    xstep = _tick(max(m['sample_span_s'] for m, _ in trials))
    ystep = _tick(max(m['position_max_m'] for m, _ in trials) * 100)
    end_max = max(max(m['estimated_goal_error_m'], m['truth_goal_error_m'])
                  for m, _ in trials)
    bar_limit = 4 * _tick(end_max * 100)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="702" '
        'viewBox="0 0 1200 702" font-family="Arial, Helvetica, sans-serif">',
        f'<title>{LABELS[mode]} and distance to the requested goal</title>',
        '<desc>Each row shows planar distance between the estimated pose and the '
        'Gazebo world reference, then each pose’s distance to the target at the '
        'last paired sample. Units are centimetres and seconds.</desc>',
        '<rect width="1200" height="702" fill="#f6f9fb"/>',
    ]

    def text(x, y, content, size=16, color=muted, weight=400, anchor='start'):
        svg.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" fill="{color}" '
                   f'font-weight="{weight}" text-anchor="{anchor}">{escape(str(content))}</text>')

    def line(x1, y1, x2, y2, color=rule, width=1):
        svg.append(f'<path d="M{x1:.2f} {y1:.2f}L{x2:.2f} {y2:.2f}" '
                   f'stroke="{color}" stroke-width="{width}"/>')

    text(34, 45, LABELS[mode], 32, ink, 700)
    text(1166, 42, 'TURTLEBOT3 BURGER   /   MAP FRAME', 16, colors[0], 700, 'end')
    text(34, 91, 'Grid budget', 19, ink, 700)
    text(265, 91, 'Planar localization error (cm)', 19, ink, 700)
    text(770, 91, 'Elapsed time (s)', 15, muted, 400, 'end')
    text(828, 91, 'Distance to target', 19, ink, 700)
    text(1166, 91, 'last pair · cm', 15, muted, 400, 'end')

    for index, (metrics, points) in enumerate(trials):
        color = colors[index]
        top = 106 + 175 * index
        line(34, top, 1166, top)
        text(34, top + 46, f'{metrics["budget_m"]:.2f} m', 31, color, 700)
        text(34, top + 78, metrics['status'].replace('_', ' ').capitalize(), 19, ink, 700)
        text(34, top + 107, f'{metrics["duration_s"]:.2f} s   ·   {metrics["samples"]} pairs')
        text(34, top + 136, f'Max skew {metrics["max_abs_skew_ms"]:.2f} ms', 15)

        left, base, w, h = 265, top + 101, 505, 76
        for i in range(5):
            x = left + w * i / 4
            line(x, base - h, x, base, '#dbe5eb')
            text(x, base + 20, f'{i * xstep:g}', 14, anchor='middle')
        for i in (0, 2, 4):
            y = base - h * i / 4
            line(left, y, left + w, y)
            text(left - 10, y + 5, f'{i * ystep:g}', 14, anchor='end')
        xy = [(left + t / (4 * xstep) * w, base - d * 100 / (4 * ystep) * h)
              for t, d in points]
        coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in xy)
        x, y = xy[-1]
        if len(points) > 1:
            svg.append(f'<polygon points="{left},{base} {coords} {x:.2f},{base}" '
                       f'fill="{color}" fill-opacity=".09"/>')
            svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" '
                       'stroke-width="2.5" stroke-linejoin="round"/>')
        svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="4.5" fill="{color}"/>')
        for x, label, key in ((265, 'RMSE', 'rmse'), (450, 'Peak', 'max'), (628, 'Last', 'final')):
            value = metrics[f'position_{key}_m'] * 100
            text(x, top + 152, f'{label}  {value:.2f} cm', 16, ink, 700)

        for offset, label, key, fill in ((55, estimate, 'estimated', color),
                                         (100, 'World', 'truth', ink)):
            y = top + offset
            value = 100 * metrics[f'{key}_goal_error_m']
            text(828, y + 5, label, 16, ink)
            line(899, y, 1088, y, '#dfe9ee', 13)
            line(899, y, 899 + 189 * value / bar_limit, y, fill, 13)
            text(1166, y + 6, f'{value:.2f}', 17, fill, 700, 'end')
        text(899, top + 143, '0', 14, anchor='middle')
        text(1088, top + 143, f'{bar_limit:g} cm', 14, anchor='middle')

    line(34, 631, 1166, 631)
    text(34, 671, 'RMSE weights each pose pair equally. Time starts at the first sample.', 16)
    text(1166, 671, 'Skew is the absolute difference between client and odometry timestamps.',
         16, anchor='end')
    return '\n'.join(svg + ['</svg>', ''])


def analyze(directory: Path, svg: Path | None = None) -> list[dict]:
    """Evaluate three trial directories, optionally writing a new SVG."""
    trials = [_trial(directory / budget) for budget in BUDGETS]
    if len({metrics['localization'] for metrics, _ in trials}) != 1:
        raise ValueError('Use one localization condition per directory')
    if svg is not None:
        figure = render(trials)
        with svg.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(figure)
    return [metrics for metrics, _ in trials]


def main():
    """Print per-trial JSON and optionally save a comparison chart."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials_dir', type=Path, help='directory containing 1.25, 2.30 and 4.30')
    parser.add_argument('--svg', type=Path, help='new SVG output path')
    args = parser.parse_args()
    try:
        trials = analyze(args.trials_dir, args.svg)
    except (ValueError, OSError, OverflowError, csv.Error) as exc:
        parser.error(str(exc))
    print(json.dumps({'trials': trials}, allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
