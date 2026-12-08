"""Run 6 occupancy grid while the robot drives: snapshots (small multiples) + corridor cell counts + obstacle distance.

Reads the JSON/NPY extracted from the bag; writes a PNG and its table twin (CSV).
Palette: dataviz reference instance (light): sequential blue ramp for occupancy, categorical slots 1-2 for series.
"""
import csv
import json
import math
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon, Rectangle

OUT_PNG, OUT_CSV = sys.argv[1], sys.argv[2]
SURFACE, PAGE = '#fcfcfb', '#f9f9f7'
INK, INK2, MUTED, GRID, AXIS, WASH = '#0b0b0b', '#52514e', '#898781', '#e1e0d9', '#c3c2b7', '#f0efec'
SERIES = ['#2a78d6', '#eb6834']                       # categorical slots 1, 2 (fixed order)
RAMP = ['#86b6ef', '#6da7ec', '#5598e7', '#3987e5', '#2a78d6', '#256abf', '#1c5cab', '#184f95', '#104281']
FOOTPRINT = (-0.20, 0.11, -0.16, 0.16)
FRONT, HALF, STOP = 0.11, 0.26, 0.60
DRIVE = (0.0, 14.9)                                   # seconds after the start: driving

rows = json.load(open('run6_occupancy_series.json'))
grids = np.load('run6_grids.npy'); meta = json.load(open('run6_grids_meta.json'))
odom = json.load(open('run6_odom.json'))

with open(OUT_CSV, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['t_s_after_start', 'robot_x_m', 'corridor_cells_within_0.45m_of_front', 'corridor_cells_further_ahead',
                'nearest_corridor_cell_ahead_of_front_m', 'occupied_cells_total'])
    for r in rows:
        w.writerow([r['t'], r['robot_x'], r['near'], r['ahead'], r['nearest_ahead'], r['occupied_total']])

plt.rcParams.update({'font.family': 'sans-serif', 'font.size': 9, 'axes.edgecolor': AXIS, 'axes.linewidth': 0.8,
                     'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.labelcolor': INK2, 'text.color': INK,
                     'axes.titlecolor': INK, 'axes.titlesize': 10, 'axes.facecolor': SURFACE, 'figure.facecolor': PAGE})
fig = plt.figure(figsize=(13, 8.6), dpi=150)
gs = fig.add_gridspec(2, 5, height_ratios=[1.0, 1], width_ratios=[1, 1, 1, 1, 0.05], hspace=0.30, wspace=0.16,
                      left=0.05, right=0.95, top=0.86, bottom=0.10)
fig.suptitle('Run 6: the occupancy grid while the robot drives toward the obstacle (motion notch on)',
             x=0.05, ha='left', fontsize=13, color=INK, fontweight='semibold')
fig.text(0.05, 0.925, 'radar_node grid in odom, 0.1 m cells; blue = occupied (shade = confidence), background = unknown. '
         'Outline: robot; thin box: the corridor depth_approach checks (|y| <= 0.26 m).', fontsize=9, color=INK2)

cmap = ListedColormap(RAMP)
cmap.set_bad(SURFACE)


def pose_at(t):
    o = min(odom, key=lambda e: abs(e[0] - t)); return o[1], o[2], o[3]


def grid_at(t):
    i = min(range(len(meta)), key=lambda k: abs(meta[k]['t'] - t)); return grids[i], meta[i]


def rect(ax, x0, y0, th, xs, ys, **kw):
    c, s = math.cos(th), math.sin(th)
    pts = [(x0 + c * x - s * y, y0 + s * x + c * y) for x, y in ((xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1]))]
    ax.add_patch(Polygon(pts, closed=True, **kw))


snaps = [(-1.0, 'waiting'), (4.0, 'driving'), (10.0, 'driving'), (17.0, 'stopped')]
for k, (t, what) in enumerate(snaps):
    ax = fig.add_subplot(gs[0, k])
    data, m = grid_at(t)
    vals = np.where(data >= 0, data.astype(float), np.nan)
    vals = np.where(vals >= 65, vals, np.nan)                    # occupied cells only (Nav2 lethal threshold 65)
    h, w = data.shape
    im = ax.imshow(vals, origin='lower', cmap=cmap, vmin=65, vmax=100, interpolation='nearest',
                   extent=[m['ox'], m['ox'] + w * m['res'], m['oy'], m['oy'] + h * m['res']])
    x0, y0, th = pose_at(t)
    rect(ax, x0, y0, th, (FRONT, FRONT + 2.5), (-HALF, HALF), fill=False, edgecolor=MUTED, linewidth=0.8)
    rect(ax, x0, y0, th, FOOTPRINT[:2], FOOTPRINT[2:], facecolor=WASH, edgecolor=INK2, linewidth=1.0)
    ax.plot([x0 + 0.10 * math.cos(th) - 0.07 * math.sin(th)], [y0 + 0.10 * math.sin(th) + 0.07 * math.cos(th)],
            'o', ms=4, color=INK2, mec=SURFACE, mew=1.0)          # the radar
    ax.set_xlim(-0.45, 2.35); ax.set_ylim(-1.0, 1.0); ax.set_aspect('equal')
    r = min(rows, key=lambda e: abs(e['t'] - t))
    near_txt = f'nearest corridor cell {r["nearest_ahead"]:.2f} m ahead' if r['nearest_ahead'] is not None else 'corridor empty'
    ax.set_title(f'{t:+.0f} s  ·  {what}  ·  travelled {x0:.2f} m\n{near_txt}', loc='left', fontsize=9.5)
    ax.tick_params(length=2, labelsize=8)
    ax.set_xlabel('x, forward (m)', fontsize=8.5)
    if k == 0:
        ax.set_ylabel('y, left (m)', fontsize=8.5)
    else:
        ax.set_yticklabels([])
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
cax = fig.add_subplot(gs[0, 4])
cb = fig.colorbar(im, cax=cax)
cb.set_label('occupancy (%)', color=INK2, fontsize=8.5); cb.outline.set_visible(False); cb.ax.tick_params(labelsize=8, length=2)

t = np.array([r['t'] for r in rows])
keep = (t > -6) & (t < 22)
t = t[keep]
near = np.array([r['near'] for r in rows])[keep]
ahead = np.array([r['ahead'] for r in rows])[keep]
dist = np.array([np.nan if r['nearest_ahead'] is None else r['nearest_ahead'] for r in rows])[keep]

ax1 = fig.add_subplot(gs[1, 0:2])
ax1.axvspan(*DRIVE, color=WASH, zorder=0, lw=0)
ax1.text(DRIVE[0] + 0.2, 0.97, 'driving (0.05 m/s)', transform=ax1.get_xaxis_transform(), va='top', fontsize=8.5, color=MUTED)
l1, = ax1.plot(t, ahead, color=SERIES[0], lw=2, solid_capstyle='round', solid_joinstyle='round', label='obstacle zone: corridor cells > 0.45 m ahead')
l2, = ax1.plot(t, near, color=SERIES[1], lw=2, solid_capstyle='round', solid_joinstyle='round', label='near zone: corridor cells <= 0.45 m ahead (false)')
ax1.text(t[-1] + 0.3, ahead[-1], 'obstacle zone', va='center', fontsize=8.5, color=INK2)
ax1.text(t[-1] + 0.3, near[-1], 'near zone', va='center', fontsize=8.5, color=INK2)
ax1.set_xlim(t[0], t[-1] + 3.2); ax1.set_ylim(0, max(ahead.max(), 5) * 1.15)
ax1.set_title('Occupied cells in the corridor ahead of the robot', loc='left')
ax1.set_xlabel('seconds after the start'); ax1.set_ylabel('cells')
ax1.grid(axis='y', color=GRID, lw=0.8); ax1.set_axisbelow(True)
ax1.legend(loc='upper left', bbox_to_anchor=(0.0, -0.15), ncol=2, frameon=False, fontsize=8.5, labelcolor=INK2)
for side in ('top', 'right'):
    ax1.spines[side].set_visible(False)
ax1.tick_params(length=2)

ax2 = fig.add_subplot(gs[1, 2:4])
ax2.axvspan(*DRIVE, color=WASH, zorder=0, lw=0)
ax2.axhline(STOP, color=AXIS, lw=1.0, zorder=1)
ax2.text(t[0] + 0.2, STOP + 0.02, 'stop distance 0.60 m', fontsize=8.5, color=MUTED, va='bottom')
x_robot = np.array([r['robot_x'] for r in rows])[keep]
start = np.where(t < 0)[0]
d0 = float(np.nanmedian(dist[start])) if len(start) else float(dist[0])
expected = d0 - (x_robot - x_robot[start[-1] if len(start) else 0])
ax2.plot(t, expected, color=MUTED, lw=1.0, zorder=2)
ax2.text(DRIVE[1] - 0.3, float(np.interp(DRIVE[1] - 0.3, t, expected)) - 0.06, 'expected from odometry\n(start distance minus travel)',
         fontsize=8, color=MUTED, ha='right', va='top')
ax2.plot(t, dist, color=SERIES[0], lw=2, solid_capstyle='round', solid_joinstyle='round', zorder=3)
last = np.where(np.isfinite(dist))[0][-1]
ax2.plot([t[last]], [dist[last]], 'o', ms=6, color=SERIES[0], mec=SURFACE, mew=2)
ax2.text(t[last] + 0.4, dist[last], f'{dist[last]:.2f} m', va='center', fontsize=8.5, color=INK2)
first = np.where(np.isfinite(dist))[0][0]
ax2.text(t[first] + 0.2, dist[first] + 0.04, f'{dist[first]:.2f} m', va='bottom', fontsize=8.5, color=INK2)
ax2.set_xlim(t[0], t[-1] + 3.2); ax2.set_ylim(0, 1.6)
ax2.set_title('Distance from the robot front to the nearest occupied corridor cell (grid)', loc='left')
ax2.set_xlabel('seconds after the start'); ax2.set_ylabel('m')
ax2.grid(axis='y', color=GRID, lw=0.8); ax2.set_axisbelow(True)
for side in ('top', 'right'):
    ax2.spines[side].set_visible(False)
ax2.tick_params(length=2)
fig.savefig(OUT_PNG, facecolor=PAGE)
print('wrote', OUT_PNG, OUT_CSV)
