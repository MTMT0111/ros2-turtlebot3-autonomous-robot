"""Inspect a saved Nav2 trinary PGM map offline, using only the standard library."""

import argparse
from collections import Counter
from dataclasses import dataclass
from itertools import groupby
from math import cos, isfinite, sin
from pathlib import Path

from my_robot.frontiers import component_sizes, FREE, frontier_cells, neighbors, OCCUPIED, UNKNOWN


@dataclass
class Grid:
    """Occupancy values in ROS row order, starting at the bottom of the image."""

    width: int
    height: int
    resolution: float
    data: list[int]
    origin: tuple[float, float, float] | None = None

    def map_xy(self, index: int) -> list[float]:
        """Rotate the center of a cell about the map origin, then translate to metres."""
        if self.origin is None:
            raise ValueError('Goal export needs a map origin [x, y, yaw]')
        ox, oy, yaw = self.origin
        v, u = divmod(index, self.width)
        x, y = (u + 0.5) * self.resolution, (v + 0.5) * self.resolution
        return [ox + x * cos(yaw) - y * sin(yaw), oy + x * sin(yaw) + y * cos(yaw)]


def load_map(path: Path) -> Grid:
    """Read the flat YAML and 8-bit P5 format emitted by the Nav2 map saver."""
    fields = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        line = line.partition('#')[0].strip()
        if line:
            key, value = line.split(':', 1)
            fields[key.strip()] = value.strip().strip('"\'')
    if fields['mode'] != 'trinary' or fields['negate'] not in ('0', '1'):
        raise ValueError('Expected mode trinary and negate 0 or 1')
    free, occupied = float(fields['free_thresh']), float(fields['occupied_thresh'])
    resolution = float(fields['resolution'])
    if not (0 <= free < occupied <= 1 and isfinite(resolution) and resolution > 0):
        raise ValueError('Invalid occupancy thresholds or resolution')

    with (path.parent / fields['image']).open('rb') as image:
        header = []
        while len(header) < 4:
            line = image.readline()
            if not line:
                raise ValueError('Incomplete PGM header')
            header.extend(line.partition(b'#')[0].split())
        if len(header) != 4 or header[0] != b'P5' or header[3] != b'255':
            raise ValueError('Expected an 8-bit binary PGM')
        width, height = map(int, header[1:3])
        pixels = image.read()
    if width < 1 or height < 1 or len(pixels) != width * height:
        raise ValueError('PGM dimensions do not match pixel count')

    def classify(pixel):
        shade = pixel / 255
        probability = shade if fields['negate'] == '1' else 1 - shade
        if probability > occupied:
            return OCCUPIED
        if probability < free:
            return FREE
        return UNKNOWN

    # PGM rows run top to bottom, while OccupancyGrid rows run bottom to top.
    data = [classify(pixel) for y in reversed(range(height))
            for pixel in pixels[y * width:(y + 1) * width]]
    origin = None
    if 'origin' in fields:
        raw = fields['origin']
        if not raw.startswith('[') or not raw.endswith(']'):
            raise ValueError('Expected origin [x, y, yaw]')
        ox, oy, yaw = (float(item) for item in raw[1:-1].split(','))
        if not all(map(isfinite, (ox, oy, yaw))):
            raise ValueError('Map origin must be finite')
        origin = (ox, oy, yaw)
    return Grid(width, height, resolution, data, origin)


@dataclass
class Report:
    """Frontier cell indices, component-size histogram and obstacle proximity."""

    cells: set[int]
    sizes: Counter
    touching: int


def analyze(grid: Grid) -> Report:
    """Apply the same edge adjacency to detection, grouping and obstacle contacts."""
    w, h = grid.width, grid.height
    cells = frontier_cells(grid.data, w, h)
    sizes = Counter(component_sizes(cells, w, h))
    touching = sum(any(grid.data[j] == OCCUPIED for j in neighbors(i, w, h)) for i in cells)
    return Report(cells, sizes, touching)


def grid_paths(grid: Grid, colors: dict, kind_at) -> list[str]:
    """Merge horizontal runs of identical cells into compact, exact SVG paths."""
    paths = {kind: [] for kind in colors if kind != UNKNOWN}
    for y in range(grid.height):
        start = (grid.height - 1 - y) * grid.width
        row = (kind_at(i) for i in range(start, start + grid.width))
        x = 0
        for kind, group in groupby(row):
            n = sum(1 for _ in group)
            if kind != UNKNOWN:
                paths[kind].append(f'M{x} {y}h{n}v1h-{n}Z')
            x += n
    return [f'<path fill="{colors[kind]}" d="{"".join(runs)}"/>'
            for kind, runs in paths.items() if runs]


def render_svg(grid: Grid, report: Report) -> str:
    """Draw the complete map in image orientation, preserving each cell's area."""
    w, h = grid.width, grid.height
    ink, teal, pale, orange = '#15384a', '#087a74', '#d1e0e7', '#e85e1b'
    colors = {UNKNOWN: pale, FREE: '#ffffff', OCCUPIED: ink, 'frontier': orange}
    scale = min(544 / w, 524 / h)
    dx, dy = 304 - w * scale / 2, 294 - h * scale / 2
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="620" '
        'viewBox="0 0 1080 620" font-family="Arial, sans-serif">',
        '<title>Saved occupancy grid and four-connected frontier components</title>',
        '<rect width="1080" height="620" fill="#f6f9fa"/>',
        f'<g transform="translate({dx:g} {dy:g}) scale({scale:.9g})" '
        'shape-rendering="crispEdges">',
        f'<rect width="{w}" height="{h}" fill="{pale}"/>',
    ]
    svg.extend(grid_paths(
        grid, colors, lambda i: 'frontier' if i in report.cells else grid.data[i]))
    svg.append('</g>')

    def label(x, y, content, size=21, weight=400, color=ink):
        svg.append(f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" '
                   f'font-weight="{weight}">{content}</text>')

    for x, name, kind in [(32, 'Free', FREE), (143, 'Occupied', OCCUPIED),
                          (307, 'Unknown', UNKNOWN), (469, 'Frontier', 'frontier')]:
        svg.append(f'<rect x="{x}" y="580" width="16" height="16" '
                   f'fill="{colors[kind]}" stroke="#8ca3af"/>')
        label(x + 25, 595, name, 19)

    label(624, 61, 'SAVED MAP  /  4-NEIGHBOR RULE', 18, 700, teal)
    label(624, 130, f'{len(report.cells):,} frontier cells', 46, 700)
    label(624, 175, f'{report.touching:,} adjacent to occupied cells', 24)
    svg.append('<path d="M624 215h420 M624 526h420" stroke="#bfd0d9" stroke-width="2"/>')
    label(624, 264, f'{sum(report.sizes.values()):,} connected groups', 29, 700)
    counts = [report.sizes[n] for n in (1, 2, 3)]
    counts.append(sum(report.sizes.values()) - sum(counts))
    for i, count in enumerate(counts):
        y = 319 + i * 50
        label(624, y, ['1 cell', '2 cells', '3 cells', '4+ cells'][i])
        width = 233 * count / max(1, max(counts))
        svg.append(f'<rect x="725" y="{y - 17}" width="{width:g}" height="18" fill="{teal}"/>')
        label(976, y, f'{count:,}', 21, 700)

    label(624, 571, f'{w} × {h} cells  /  {grid.resolution:g} m per cell', 22, 700)
    svg.append('</svg>')
    return '\n'.join(svg) + '\n'


def main():
    """Print the map report, optionally writing a reproducible SVG."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path, nargs='?', default=Path('maps/my_map_trinary.yaml'))
    parser.add_argument('--svg', type=Path, help='Write the map and histogram as SVG')
    args = parser.parse_args()
    try:
        grid = load_map(args.map)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(f'Cannot read map {args.map}: {exc}')
    report = analyze(grid)
    counts = Counter(grid.data)
    print(f'{grid.width} x {grid.height} at {grid.resolution:g} m/cell')
    print(f'free={counts[FREE]} occupied={counts[OCCUPIED]} unknown={counts[UNKNOWN]}')
    print(f'frontiers={len(report.cells)} adjacent_to_occupied={report.touching}')
    print(f'groups={sum(report.sizes.values())} sizes={dict(sorted(report.sizes.items()))}')
    if args.svg:
        args.svg.parent.mkdir(parents=True, exist_ok=True)
        args.svg.write_bytes(render_svg(grid, report).encode('utf-8'))


if __name__ == '__main__':
    main()
