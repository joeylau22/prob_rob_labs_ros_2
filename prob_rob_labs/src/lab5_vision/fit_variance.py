#!/usr/bin/env python3
"""Fit and plot a simple empirical variance lookup from Lab 5 CSV data."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib.pyplot as plt


DISTANCE_EDGES = [0, 2, 4, 6, 8, 10]
BEARING_EDGES = [0, .15, .30, .50]


def mean_square(values):
    return sum(v*v for v in values)/len(values)


def sample_variance(values):
    mean = sum(values)/len(values)
    return sum((v-mean)**2 for v in values)/(len(values)-1)


def isolated_truth_spikes(rows):
    """Flag one-frame truth-angle jumps unsupported by neighboring measurements.

    This is a diagnostic for the saved Gazebo scan, not proof of which ROS
    component caused a spike. Raw CSV rows are never removed or rewritten.
    """
    flagged = []
    for i in range(1, len(rows)-1):
        before, current, after = rows[i-1:i+2]
        dt1 = current['stamp_s'] - before['stamp_s']
        dt2 = after['stamp_s'] - current['stamp_s']
        if not (0 < dt1 <= .15 and 0 < dt2 <= .15):
            continue
        if abs(after['true_bearing_rad'] - before['true_bearing_rad']) >= .02:
            continue
        if abs(after['measured_bearing_rad'] - before['measured_bearing_rad']) >= .02:
            continue
        if abs(after['true_distance_m'] - before['true_distance_m']) >= .03:
            continue
        weight = dt1 / (dt1 + dt2)
        expected = (before['true_bearing_rad'] * (1-weight)
                    + after['true_bearing_rad'] * weight)
        measured_expected = (before['measured_bearing_rad'] * (1-weight)
                             + after['measured_bearing_rad'] * weight)
        if abs(current['measured_bearing_rad'] - measured_expected) >= .02:
            continue
        residual = current['true_bearing_rad'] - expected
        if abs(residual) > .02:
            flagged.append({'row_index': i, 'stamp_s': current['stamp_s'],
                            'truth_bearing_residual_rad': residual})
    return flagged


def fit(rows, raw_count=None, flagged=None):
    bins = []
    for dlo, dhi in zip(DISTANCE_EDGES[:-1], DISTANCE_EDGES[1:]):
        for blo, bhi in zip(BEARING_EDGES[:-1], BEARING_EDGES[1:]):
            selected = [r for r in rows
                        if dlo <= r['measured_distance_m'] < dhi
                        and blo <= abs(r['measured_bearing_rad']) < bhi]
            if len(selected) < 30:
                raise ValueError(f'Insufficient data for {dlo}-{dhi} m, '
                                 f'{blo}-{bhi} rad: {len(selected)} records')
            de = [r['distance_error_m'] for r in selected]
            be = [r['bearing_error_rad'] for r in selected]
            bins.append({
                'distance_min': dlo, 'distance_max': dhi,
                'abs_bearing_min': blo, 'abs_bearing_max': bhi,
                'samples': len(selected),
                'distance_mean_error_m': sum(de)/len(de),
                'bearing_mean_error_rad': sum(be)/len(be),
                'distance_variance_m2': max(.05**2, sample_variance(de)),
                'bearing_variance_rad2': max(.002**2, sample_variance(be)),
            })
    return {'method': 'binned sample variance after mean-bias calibration, with floors',
            'distance_edges_m': DISTANCE_EDGES,
            'absolute_bearing_edges_rad': BEARING_EDGES,
            'distance_data_min_m': min(r['measured_distance_m'] for r in rows),
            'distance_data_max_m': max(r['measured_distance_m'] for r in rows),
            'abs_bearing_data_max_rad': max(abs(r['measured_bearing_rad']) for r in rows),
            'records_total': len(rows),
            'records_raw': raw_count if raw_count is not None else len(rows),
            'excluded_truth_spikes': flagged or [], 'bins': bins}


def plot(rows, model, out):
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5))
    time0 = rows[0]['stamp_s']
    t = [r['stamp_s']-time0 for r in rows]
    axes[0,0].plot(t, [r['distance_error_m'] for r in rows], lw=.55)
    axes[0,0].set(xlabel='Simulation elapsed time (s)', ylabel='Distance error (m)')
    axes[0,1].plot(t, [r['bearing_error_rad'] for r in rows], lw=.55)
    axes[0,1].set(xlabel='Simulation elapsed time (s)', ylabel='Bearing error (rad)')
    axes[1,0].scatter([r['measured_distance_m'] for r in rows],
                      [r['distance_error_m'] for r in rows], s=1.5, alpha=.28)
    axes[1,0].set(xlabel='Measured distance (m)', ylabel='Distance error (m)')
    axes[1,1].scatter([abs(r['measured_bearing_rad']) for r in rows],
                      [r['bearing_error_rad'] for r in rows], s=1.5, alpha=.28)
    axes[1,1].set(xlabel='Absolute measured bearing (rad)',
                  ylabel='Bearing error (rad)')
    for spike in model['excluded_truth_spikes']:
        row = rows[spike['row_index']]
        axes[0,1].scatter(row['stamp_s']-time0,
                          row['bearing_error_rad'], marker='x', s=55,
                          color='crimson', zorder=5)
        axes[1,1].scatter(abs(row['measured_bearing_rad']),
                          row['bearing_error_rad'], marker='x', s=55,
                          color='crimson', zorder=5)
    for ax in axes.flat:
        ax.grid(alpha=.25)
    fig.tight_layout()
    fig.savefig(out, dpi=180)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv_path', type=Path)
    ap.add_argument('--model', type=Path, default=Path(__file__).with_name('variance_model.json'))
    ap.add_argument('--plot', type=Path, default=Path(__file__).with_name('error_characterization.png'))
    args = ap.parse_args()
    with args.csv_path.open(newline='') as stream:
        rows = [{k: float(v) if k not in ('color',) else v
                 for k,v in r.items()} for r in csv.DictReader(stream)]
    flagged = isolated_truth_spikes(rows)
    excluded = {spike['row_index'] for spike in flagged}
    fitted_rows = [row for i, row in enumerate(rows) if i not in excluded]
    model = fit(fitted_rows, raw_count=len(rows), flagged=flagged)
    args.model.write_text(json.dumps(model, indent=2)+'\n', encoding='utf-8')
    plot(rows, model, args.plot)
    print(f'{len(rows)} raw records, {len(fitted_rows)} fitted, '
          f'{len(flagged)} isolated truth spikes flagged, '
          f'{len(model["bins"])} bins, '
          f'distance {min(r["measured_distance_m"] for r in rows):.2f}-'
          f'{max(r["measured_distance_m"] for r in rows):.2f} m, '
          f'|bearing| up to {max(abs(r["measured_bearing_rad"]) for r in rows):.3f} rad')


if __name__ == '__main__':
    main()
