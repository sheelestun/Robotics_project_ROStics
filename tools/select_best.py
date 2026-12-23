"""Compare verified trials and package the fastest 50/50 run for replay."""
import argparse
from itertools import product
import json
from pathlib import Path
import shutil


def select(source, destination):
    reports = []
    for score_file in sorted(source.glob('*/score.json')):
        result = json.loads(score_file.read_text())
        if not result['verified'] or result['score'] != 50 or result['lap_s'] is None:
            raise ValueError(f'Unverified trial: {score_file}')
        reports.append((result, score_file.parent))
    sides = ('left', 'right')
    seen = {(r['draw']['first'], r['draw']['occupied']) for r, _ in reports}
    if seen != set(product(sides, sides)):
        raise ValueError(f'Missing draw, available: {sorted(seen)}')
    reports.sort(key=lambda pair: pair[0]['lap_s'])
    best, folder = reports[0]
    destination.mkdir(parents=True, exist_ok=True)
    for name in ('run.mp4', 'finish.png', 'layout.json', 'score.json', 'trajectory.csv'):
        shutil.copyfile(folder / name, destination / name)
    (destination / 'results.json').write_text(
        json.dumps([r for r, _ in reports], indent=2) + '\n')
    print('BEST', json.dumps(best))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    select(args.source, args.destination)
