#!/usr/bin/env python3
"""Plot a 20-second moving segment from the preserved ROS error CSV."""
import csv
from pathlib import Path
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
rows = list(csv.DictReader((root / 'submission' / 'lab5_cyan_measurements.csv').open(newline='')))
segment = [r for r in rows if 800 <= float(r['stamp_s']) <= 820]
t = [float(r['stamp_s']) - 800 for r in segment]
fig, ax = plt.subplots(2, 1, figsize=(9, 4.7), sharex=True, constrained_layout=True)
ax[0].plot(t, [float(r['distance_error_m']) for r in segment], lw=1, color='#2463a6')
ax[1].plot(t, [float(r['bearing_error_rad']) for r in segment], lw=1, color='#c26023')
ax[0].set_ylabel('Distance error (m)')
ax[1].set_ylabel('Bearing error (rad)')
ax[1].set_xlabel('Time since 800 s (s)')
for axis in ax:
    axis.grid(alpha=.3)
fig.suptitle('20-second moving interval from recorded ROS error topics (CSV)')
fig.savefig(root / 'submission' / 'error_window_20s.png', dpi=180)
print(f'{len(segment)} records, 800–820 s')
