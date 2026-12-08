"""Figure + table: occupancy grid while driving, learned depth vs the emulated radar point cloud.

Usage: python3 plot_sources.py SOURCES_RUN8.json SOURCES_RUN9.json OUT.png OUT.csv
"""
import csv
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

r8, r9 = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
OUT_PNG, OUT_CSV = sys.argv[3], sys.argv[4]
SURFACE, PAGE = '#fcfcfb', '#f9f9f7'
INK, INK2, MUTED, GRID, AXIS, WASH = '#0b0b0b', '#52514e', '#898781', '#e1e0d9', '#c3c2b7', '#f0efec'
SOURCES = [('model (live chain)', 'learned depth (live chain)', '#2a78d6'),
           ('classical-64 loops', 'radar point cloud, emulated (CFAR)', '#eb6834')]
FOOT = (-0.20, 0.11, -0.16, 0.16)

plt.rcParams.update({'font.family': 'sans-serif', 'font.size': 9, 'axes.edgecolor': AXIS, 'axes.linewidth': 0.8,
                     'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.labelcolor': INK2, 'text.color': INK,
                     'axes.titlecolor': INK, 'axes.titlesize': 9.5, 'axes.facecolor': SURFACE, 'figure.facecolor': PAGE})
fig = plt.figure(figsize=(13, 9.2), dpi=150)
gs = fig.add_gridspec(3, 3, height_ratios=[1, 1, 0.9], hspace=0.55, wspace=0.12, left=0.06, right=0.98, top=0.80, bottom=0.07)
fig.suptitle('Occupancy grid while driving: learned depth vs a radar point cloud, same recorded motion (run 8)',
             x=0.06, ha='left', fontsize=13, fontweight='semibold')
fig.text(0.06, 0.925, 'Both from the same raw frames and odometry, through the same grid code. Shaded: the free floor between the robot '
         'and the obstacle (|y| <= 0.6 m,\nending 0.25 m short of it): any cell there is a phantom. The point cloud is an offline '
         'emulation of the radar firmware\'s chain (windowed FFTs + CFAR),\nnot the firmware\'s own output. Middle column: the moment '
         'with the most model phantoms.', fontsize=9, color=INK2, va='top')
model_series = r8['results'][SOURCES[0][0]]['series']
drive_s = r8['drive_s']
peak = max((e for e in model_series if 0.5 <= e['t'] <= drive_s), key=lambda e: e['band'])['t']
keys = sorted(r8['results'][SOURCES[0][0]]['snapshots'], key=float)
pick = lambda ts: min(keys, key=lambda k: abs(float(k) - ts))
times = (pick(-1.0), pick(peak), pick(drive_s - 0.5))
for row, (key, label, color) in enumerate(SOURCES):
    res = r8['results'][key]
    for col, (tag, snap_key) in enumerate(zip(('rest', 'peak', 'end'), times)):
        ax = fig.add_subplot(gs[row, col])
        snap = res['snapshots'][snap_key]
        cells = np.array(snap['cells']) if snap['cells'] else np.zeros((0, 2))
        s = min(res['series'], key=lambda e: abs(e['t'] - snap['t']))
        band_end = FOOT[1] + s['expected'] - 0.25
        ax.add_patch(Rectangle((FOOT[1], -0.6), max(band_end - FOOT[1], 0), 1.2, facecolor=WASH, edgecolor='none', zorder=0))
        for cx, cy in cells:
            ax.add_patch(Rectangle((cx - 0.05, cy - 0.05), 0.1, 0.1, facecolor=color, edgecolor=SURFACE, lw=0.6, zorder=2))
        ax.add_patch(Rectangle((FOOT[0], FOOT[2]), FOOT[1] - FOOT[0], FOOT[3] - FOOT[2], facecolor=WASH, edgecolor=INK2, lw=1.0, zorder=3))
        ax.set_xlim(-0.4, 2.6); ax.set_ylim(-1.2, 1.2); ax.set_aspect('equal')
        inband = int(((cells[:, 0] >= FOOT[1]) & (cells[:, 0] < band_end) & (np.abs(cells[:, 1]) <= 0.6)).sum()) if len(cells) else 0
        what = {'rest': 'at rest', 'peak': 'driving, most model phantoms', 'end': 'end of drive'}[tag]
        ax.set_title(f'{label}\n{what} ({snap["t"]:+.1f} s), {inband} phantom cell{"s" if inband != 1 else ""}', loc='left')
        ax.tick_params(length=2, labelsize=8)
        if row == 1:
            ax.set_xlabel('x, forward from the wheel axle (m)', fontsize=8.5)
        if col == 0:
            ax.set_ylabel('y, left (m)', fontsize=8.5)
        else:
            ax.set_yticklabels([])
        for side in ('top', 'right'):
            ax.spines[side].set_visible(False)
rows_csv = []
bottom = gs[2, :].subgridspec(1, 2, wspace=0.12)
for col, (name, res_all) in enumerate((('run 8', r8), ('run 9', r9))):
    ax = fig.add_subplot(bottom[0, col])
    drive = res_all['drive_s']
    ax.axvspan(0, drive, color=WASH, lw=0, zorder=0)
    ax.text(0.2, 0.96, 'driving', transform=ax.get_xaxis_transform(), va='top', fontsize=8.5, color=MUTED)
    for key, label, color in SOURCES:
        ser = res_all['results'][key]['series']
        t = [e['t'] for e in ser]; b = [e['band'] for e in ser]
        ax.plot(t, b, color=color, lw=2, solid_capstyle='round', solid_joinstyle='round', label=label, zorder=3)
        rows_csv += [[name, label, e['t'], e['band'], e['nearest'], e['expected']] for e in ser]
    ax.set_title(f'{name}: phantom cells in the free floor', loc='left')
    ax.set_xlabel('seconds after the start of the drive'); ax.set_ylabel('cells')
    ax.set_ylim(0, 14); ax.set_yticks([0, 4, 8, 12])
    ax.grid(axis='y', color=GRID, lw=0.8); ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    if col == 1:
        ax.legend(loc='upper right', frameon=False, fontsize=8.5, labelcolor=INK2)
fig.savefig(OUT_PNG, facecolor=PAGE)
with open(OUT_CSV, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['run', 'source', 't_s', 'phantom_cells_free_band', 'nearest_corridor_cell_m', 'expected_m'])
    w.writerows(rows_csv)
print('wrote', OUT_PNG, OUT_CSV)
