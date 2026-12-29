"""Rebuild three Odom Drift Lab CSVs from the archived Gazebo capture streams."""

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from .record import align, write_csv


ARCHIVE = Path(__file__).resolve().with_name('archive')
ROUTES = ('calibration', 'evaluation', 'validation')
INPUTS = ('joints.csv', 'world.csv', 'commands.csv', 'summary.json')
HEADER = 't_ns,left_rad,right_rad,x_m,y_m,yaw_rad'


def _stream(path, header):
    with path.open(encoding='utf-8', newline='') as source:
        rows = csv.reader(source, strict=True)
        if next(rows, None) != header.split(','):
            raise ValueError(f'Unexpected header in {path}')
        return [(int(t), *map(float, values)) for t, *values in rows]


def rebuild(output: Path):
    """Verify all original inputs and regenerated outputs before publishing any CSV."""
    manifest = json.loads((ARCHIVE / 'manifest.json').read_text(encoding='utf-8'))
    destinations = {name: output / f'{name}.csv' for name in ROUTES}
    for path in destinations.values():
        if path.exists() or path.is_symlink():
            raise FileExistsError(f'Refusing to overwrite {path}')

    with TemporaryDirectory() as tmp:
        for name, path in destinations.items():
            folder = ARCHIVE / name
            meta = manifest[name]
            for filename in INPUTS:
                actual = sha256((folder / filename).read_bytes()).hexdigest()
                if actual != meta['input_sha256'][filename]:
                    raise ValueError(f'Archive checksum mismatch for {name}/{filename}')
            joints = _stream(folder / 'joints.csv', 't_ns,left_rad,right_rad')
            world = _stream(folder / 'world.csv', 't_ns,x_m,y_m,yaw_rad')
            rows, interpolated = align(joints, world)
            summary = json.loads((folder / 'summary.json').read_text(encoding='utf-8'))
            if (summary['route'] != name or summary['pairs'] != len(rows)
                    or summary['interpolated_world'] != interpolated):
                raise ValueError(f'Alignment differs from the original {name} summary')
            staged = Path(tmp) / path.name
            write_csv(staged, HEADER, rows)
            if sha256(staged.read_bytes()).hexdigest() != meta['aligned_sha256']:
                raise ValueError(f'Rebuilt {path.name} differs from the recorded aligned.csv')

        output.mkdir(parents=True, exist_ok=True)
        for path in destinations.values():
            with path.open('xb') as destination:
                destination.write((Path(tmp) / path.name).read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, metavar='OUTDIR')
    args = parser.parse_args()
    try:
        rebuild(args.output)
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        parser.error(str(exc))
    print(f'Verified and rebuilt {len(ROUTES)} CSVs in {args.output}')


if __name__ == '__main__':
    main()
