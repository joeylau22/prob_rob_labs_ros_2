#!/usr/bin/env python3
"""Plot an in-place rotation interval from the saved cyan Gazebo scan."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


START_S = 719.5
END_S = 727.5


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('csv_path', type=Path)
    parser.add_argument('--output', type=Path, default=Path('rotation_distance.png'))
    args = parser.parse_args()
    with args.csv_path.open(newline='') as stream:
        rows = [{key: float(value) if key != 'color' else value
                 for key, value in row.items()} for row in csv.DictReader(stream)]
    selected = [row for row in rows if START_S <= row['stamp_s'] <= END_S]
    if len(selected) < 30:
        raise ValueError('Rotation interval has too few measurements')

    elapsed = [row['stamp_s'] - START_S for row in selected]
    fig, axes = plt.subplots(2, 1, figsize=(8.3, 5.0), sharex=True)
    axes[0].plot(elapsed, [row['measured_distance_m'] for row in selected],
                 label='Camera measurement', lw=1.3)
    axes[0].plot(elapsed, [row['true_distance_m'] for row in selected],
                 label='Gazebo ground truth', lw=1.2)
    axes[0].set_ylabel('Distance (m)')
    axes[0].legend(loc='best', fontsize=8)
    axes[1].plot(elapsed, [row['measured_bearing_rad'] for row in selected],
                 color='#ad4f27', lw=1.3)
    axes[1].set(xlabel='Time since interval start (s)',
                ylabel='Measured bearing (rad)')
    for ax in axes:
        ax.grid(alpha=.25)
    fig.suptitle('In-place yaw sweep: distance remains nearly constant', fontsize=11)
    fig.tight_layout()
    fig.savefig(args.output, dpi=190)
    plt.close(fig)
    print(f'{len(selected)} rows, {START_S}-{END_S} s')


if __name__ == '__main__':
    main()
