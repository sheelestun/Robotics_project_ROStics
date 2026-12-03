"""Summarize the AutoRace route trials and plot the normalized pixel-error trace."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


MODES = ('P', 'PD', 'PI', 'PID')
COLORS = {'P': '#34495e', 'PD': '#05887d', 'PI': '#bd711e', 'PID': '#7557a8'}


def read_run(path):
    lines = path.read_text().splitlines()
    rows = list(csv.DictReader(line for line in lines if line and not line.startswith('#')))
    valid = [row for row in rows if row['status'] == 'ok' and row['error']]
    if len(valid) < 2:
        raise ValueError(f'Too few valid rows in {path}')
    start = float(rows[0]['clock'])
    times = np.array([float(row['clock']) - start for row in valid])
    errors = np.array([float(row['error']) for row in valid])
    angular = np.array([float(row['w_cmd']) for row in valid])
    return lines, rows, valid, times, errors, angular


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path)
    parser.add_argument('--output', type=Path, default=Path('evidence/stage4'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    stats = []
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 6.4), sharex=True, layout='constrained')
    for mode in MODES:
        paths = sorted(args.runs.glob(f'{mode}-*.csv'))
        results = []
        for path in paths:
            lines, rows, valid, times, errors, angular = read_run(path)
            elapsed = times[-1] - times[0]
            complete = '# reached_exit=True' in lines
            rms = float(np.sqrt(np.trapezoid(errors ** 2, times) / elapsed))
            substantial_yaw = np.sign(angular[np.abs(angular) >= 0.02])
            reversals = int(np.count_nonzero(np.diff(substantial_yaw)))
            runtime_log = args.runs.parent / 'runtime' / (path.stem + '.log')
            runtime = runtime_log.read_text().splitlines() if runtime_log.exists() else None
            timeouts = sum(line.rstrip().endswith(': camera_timeout') for line in runtime) if runtime is not None else ''
            stats.append({
                'trial': path.stem, 'completed': complete, 'duration_sim_s': round(elapsed, 3),
                'rms_e': round(rms, 7), 'peak_abs_e': round(float(np.max(np.abs(errors))), 7),
                'yaw_variation_per_s': round(float(np.sum(np.abs(np.diff(angular))) / elapsed), 7),
                'yaw_sign_reversals': reversals,
                'camera_timeouts': timeouts,
                'stop_samples': sum(float(row['v_cmd']) == 0.0 for row in rows),
                'end_yaw_rad': round(float(valid[-1]['yaw']), 5),
            })
            if complete:
                results.append((times, errors, angular))

        if not results:
            continue
        timeline = np.linspace(max(run[0][0] for run in results), min(run[0][-1] for run in results), 320)
        for ax, channel in zip(axes, (1, 2)):
            profiles = np.stack([np.interp(timeline, run[0], run[channel]) for run in results])
            ax.plot(timeline, np.median(profiles, axis=0), color=COLORS[mode], label=mode, linewidth=1.6)
            ax.fill_between(timeline, profiles.min(axis=0), profiles.max(axis=0), color=COLORS[mode], alpha=0.10)

    if not stats:
        parser.error('No trial CSVs were found')
    axes[0].set_title('AutoRace 2026 · short route at 0.10 m/s', loc='left', fontweight='bold')
    axes[0].set_ylabel('Normalized lane error e')
    axes[0].legend(title='Median across runs', ncols=4, loc='lower left', frameon=False)
    axes[1].set_ylabel('Yaw command (rad/s)')
    axes[1].set_xlabel('Elapsed simulation time (s)')
    for ax in axes:
        ax.axhline(0, color='#88929c', linewidth=0.6)
        ax.grid(linestyle=':', alpha=0.42)
        ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(args.output / 'error-comparison.png', dpi=150)
    with (args.output / 'metrics.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(stats[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(stats)
    for mode in MODES:
        rows = [row for row in stats if row['trial'].startswith(mode + '-')]
        if not rows:
            continue
        clean = [row['rms_e'] for row in rows if row['completed'] and row['camera_timeouts'] == 0]
        print(mode, f'{sum(row["completed"] for row in rows)}/{len(rows)} completed',
              f'RMS e median={np.median([row["rms_e"] for row in rows]):.6f}',
              f'yaw variation/s median={np.median([row["yaw_variation_per_s"] for row in rows]):.6f}')
        if clean:
            print(f'  With no camera timeout: {len(clean)} runs, median RMS e={np.median(clean):.6f}')


if __name__ == '__main__':
    main()
