"""Grid distance to the obstacle while driving: no correction vs the run-6 live notch vs the tuned setting, runs 5 and 6.

Usage: python3 plot_tuning.py RUN5_JSON RUN6_JSON OUT_PNG OUT_CSV
"""
import csv
import sys

import matplotlib
matplotlib.use('Agg')
import json
import matplotlib.pyplot as plt
import numpy as np

r5, r6 = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
OUT_PNG, OUT_CSV = sys.argv[3], sys.argv[4]
SURFACE, PAGE = '#fcfcfb', '#f9f9f7'
INK, INK2, MUTED, GRID, AXIS, WASH = '#0b0b0b', '#52514e', '#898781', '#e1e0d9', '#c3c2b7', '#f0efec'
VARIANTS = [('notch 1.04 m, confirmations 2', 'tuned: notch < 1.04 m + 2 confirmations', '#2a78d6'),
            ('notch 0.91 m, confirmations 2', 'run-6 live: notch < 0.91 m + 2 confirmations', '#eb6834'),
            ('no notch, confirmations 1', 'this morning: no notch, 1 confirmation', '#1baf7a')]

plt.rcParams.update({'font.family': 'sans-serif', 'font.size': 9, 'axes.edgecolor': AXIS, 'axes.linewidth': 0.8,
                     'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.labelcolor': INK2, 'text.color': INK,
                     'axes.titlecolor': INK, 'axes.titlesize': 10, 'axes.facecolor': SURFACE, 'figure.facecolor': PAGE})
fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), dpi=150, sharey=True)
fig.subplots_adjust(left=0.06, right=0.98, top=0.76, bottom=0.22, wspace=0.08)
fig.suptitle('Occupancy grid while driving: distance to the nearest occupied corridor cell, by correction setting',
             x=0.06, ha='left', fontsize=13, fontweight='semibold')
fig.text(0.06, 0.885, 'Grid rebuilt offline from the recorded raw frames with radar_node\'s own filter and grid. Grey line: where the '
         'model puts the obstacle at rest before the start, minus odometry travel,\nso the gap to it is the error caused by '
         'driving. (At rest the model also reads ~0.1-0.16 m short of the tape; that bias is not shown here.)',
         fontsize=9, color=INK2, va='top')
rows = []
for ax, (title, res) in zip(axes, (('Run 5 · corner reflector', r5), ('Run 6 · wide obstacle', r6))):
    any_v = res[VARIANTS[0][0]]
    d0, (t0, t1), x0 = any_v['start'], any_v['drive'], any_v['x_start']
    ax.axvspan(t0, t1, color=WASH, lw=0, zorder=0)
    ax.text(t0 + 0.2, 0.97, 'driving', transform=ax.get_xaxis_transform(), va='top', fontsize=8.5, color=MUTED)
    s = np.array([[np.nan if v is None else v for v in row] for row in any_v['series']])
    expected = d0 - (s[:, 1] - x0)
    expected[s[:, 0] < t0] = d0
    ax.plot(s[:, 0], expected, color=MUTED, lw=1.0, zorder=2)
    for key, label, color in reversed(VARIANTS):           # tuned drawn last, on top
        a = np.array([[np.nan if v is None else v for v in row] for row in res[key]['series']])
        ax.plot(a[:, 0], a[:, 2], color=color, lw=2, solid_capstyle='round', solid_joinstyle='round', zorder=3, label=label)
        for row, e in zip(a, expected):
            rows.append([title, label, round(row[0], 3), None if np.isnan(row[2]) else round(row[2], 3), round(e, 3)])
    ax.set_title(title, loc='left')
    ax.set_xlabel('seconds after the start')
    ax.set_xlim(-6, 22); ax.set_ylim(0, 1.5)
    ax.grid(axis='y', color=GRID, lw=0.8); ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    ax.tick_params(length=2)
    m = res[VARIANTS[0][0]]
    med = 0.0 if abs(m['median_dev']) < 0.005 else m['median_dev']
    ax.text(0.99, 0.03, f'tuned: median {med:+.2f} m vs at-rest distance while driving, '
            f'{m["too_near"]} of {m["n"]} grids > 0.25 m too near', transform=ax.transAxes, ha='right', fontsize=8.5, color=INK2)
axes[0].set_ylabel('m')
axes[0].text(-5.6, 1.04 + 0.03, 'at-rest distance minus travel', fontsize=8.5, color=MUTED, va='bottom')
handles, labels = axes[1].get_legend_handles_labels()
fig.legend(handles[::-1], labels[::-1], loc='lower left', bbox_to_anchor=(0.06, 0.02), ncol=3, frameon=False,
           fontsize=9, labelcolor=INK2)
fig.savefig(OUT_PNG, facecolor=PAGE)
with open(OUT_CSV, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['run', 'setting', 't_s_after_start', 'grid_nearest_corridor_cell_m', 'true_distance_m'])
    w.writerows(rows)
print('wrote', OUT_PNG, OUT_CSV)
