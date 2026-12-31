"""Package a self-contained, offline player from the verified Gazebo captures."""

import argparse
import json
from math import dist
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from my_robot.map_report import load_map
from .explore import local_point
from .paired import SEEDS, STRATEGIES
from .replay_pairs import PAIRS, replay


def _drive(seed, strategy, drive):
    folder = PAIRS/str(seed)/strategy
    info = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    row = drive.row
    frame = drive.grid
    corner = [frame.origin[0], frame.origin[1]+frame.height*frame.resolution]
    if frame.origin[2] != 0:
        raise ValueError('Expected an axis-aligned initial map')
    maps = []
    symbols = {0: '.', 100: '#', -1: '?'}
    for i, key in enumerate(('start_ns', 'mid_ns', 'end_ns')):
        g = load_map(folder/f'stop{i}.yaml')
        meta = info['maps'][f'stop{i}']
        pixels = ''.join(symbols[cell] for cell in g.data)
        maps.append(dict(w=g.width, h=g.height, pixels=pixels, known=meta['known'],
                         stamp=meta['stamp_ns']/1e9, at=(row[key]-row['start_ns'])/1e9))
    # Retain every world sample and time. Quantize only for drawing and display.
    points = []
    previous = drive.poses[0][1:3]
    distance = 0.
    for t, x, y, yaw in drive.poses:
        distance += dist(previous, (x, y))
        previous = (x, y)
        points.append([(t-row['start_ns'])//1_000_000, round(x*10000), round(y*10000),
                       round(yaw*10000), round(distance*10000)])
    leg = info['metrics']['legs'][0]
    return dict(points=points, maps=maps, corner=[round(v, 8) for v in local_point(drive.transform, corner)],
                rotation=drive.transform[2], steps=[row['steps_1'], row['steps_2']],
                rates=[None, round(leg['m2_per_m'], 8), round(row['m2_per_m'], 8)])


def render():
    drives = replay()
    data = {seed: [_drive(seed, s, drives[seed, s]) for s in STRATEGIES] for seed in SEEDS}
    template = Path(__file__).with_name('live.html').read_text(encoding='utf8')
    return template.replace('__DATA__', json.dumps(data, separators=(',', ':'), allow_nan=False))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New .html preview or .zip containing live.html')
    path = parser.parse_args(argv).output
    try:
        if path.suffix not in ('.html', '.zip') or path.exists() or path.is_symlink():
            raise ValueError('Give a new .html or .zip filename')
        html = render().encode('utf8')
        if path.suffix == '.zip':
            with ZipFile(path, 'x') as archive:
                item = ZipInfo('live.html')
                item.create_system = 3
                item.external_attr = 0o100644 << 16
                archive.writestr(item, html, compress_type=ZIP_DEFLATED, compresslevel=9)
        else:
            with path.open('xb') as output:
                output.write(html)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
