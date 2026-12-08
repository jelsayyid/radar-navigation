"""Odometry-only mapping vs the SLAM baseline, side by side, from slam_replay.sh outputs.

Usage: python3 plot_mapping.py [OUT.png] [RUN ...]
Reads ~/mmwave_depth/recordings/slam_replays/<run>/{odom,slam}/ (map.npy, map_info.json,
trajectory.csv). One row per run: left the odometry-only map (scans at odometry poses), right the
SLAM map (scan matching + loop closing), on the same axes. Odometry path orange dashed, SLAM path
blue. For runs with a tape-measured obstacle front (TAPE), it marks it and prints where each map
puts the nearest occupied cell in the corridor ahead.
"""
import csv
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.expanduser('~/mmwave_depth/recordings/slam_replays')
RUNS = ['2026-11-16_approach_run7', '2026-11-16_avoid_run8', '2026-11-16_avoid_run9', '2026-11-16_avoid_run10']
# Obstacle front in the odom frame from the tape (PROGRESS.md 2026-11-16, run 7: radar board front to
# the obstacle 0.90 m at the end, after 0.69 m of odometry travel; radar at x = 0.10 m): 0.10 + 0.69 + 0.90.
TAPE = {'2026-11-16_approach_run7': dict(x=1.69, half_width=0.20)}
# Loop drives (ended within centimetres of their start): column labels; panels report the end gap.
LABELS = {'2026-11-18_161643_loop': 'loop 2026-11-18: wheel odometry (as recorded)',
          '2026-11-18_161643_loop_imu': 'loop 2026-11-18: wheel distance + IMU heading',
          '2026-11-21_120341_loop': 'loop 2026-11-21 12:03: IMU odometry (live), 0.15 m/s'}


def is_loop(run):
    """loop.launch.py drives (<date>_<time>_loop, and the _imu copies) end where they started."""
    return run in LABELS or run.endswith(('_loop', '_loop_imu'))
SURFACE, GRID, TEXT, MUTED = '#fcfcfb', '#e1e0d9', '#0b0b0b', '#898781'
ODOM, SLAM, TAPE_C = '#eb6834', '#2a78d6', '#1baf7a'   # series-2, series-1 (the viewers' tokens), series-3


def load(run, variant):
    d = os.path.join(ROOT, run, variant)
    if not os.path.isfile(os.path.join(d, 'map.npy')):
        return None
    grid = np.load(os.path.join(d, 'map.npy'))
    info = json.load(open(os.path.join(d, 'map_info.json')))
    rows = list(csv.DictReader(open(os.path.join(d, 'trajectory.csv'))))
    t = np.array([[float(r[k]) for k in ('odom_x', 'odom_y', 'slam_x', 'slam_y')] for r in rows])
    summary = json.load(open(os.path.join(d, 'summary.json')))
    return dict(grid=grid, info=info, traj=t, summary=summary)


def extent(m):
    r, (ox, oy) = m['info']['resolution'], m['info']['origin']
    return [ox, ox + m['info']['width'] * r, oy, oy + m['info']['height'] * r]


def image(grid):
    """slam_toolbox's 0 free / 100 occupied / -1 unknown -> RGB on the chart surface."""
    rgb = np.empty(grid.shape + (3,))
    rgb[:] = np.array([int(GRID[i:i + 2], 16) for i in (1, 3, 5)]) / 255     # unknown
    rgb[grid == 0] = np.array([int(SURFACE[i:i + 2], 16) for i in (1, 3, 5)]) / 255
    rgb[grid >= 65] = np.array([int(TEXT[i:i + 2], 16) for i in (1, 3, 5)]) / 255
    return rgb


def nearest_ahead(m, x_from, half_width):
    """x of the nearest occupied cell centre with |y| <= half_width and x >= x_from, or None."""
    g, (x0, x1, y0, y1) = m['grid'], extent(m)
    r = m['info']['resolution']
    ys = y0 + (np.arange(g.shape[0]) + 0.5) * r
    xs = x0 + (np.arange(g.shape[1]) + 0.5) * r
    occ = (g >= 65) & (np.abs(ys)[:, None] <= half_width) & (xs[None, :] >= x_from)
    return float(xs[np.flatnonzero(occ.any(axis=0))[0]]) if occ.any() else None


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'odom_vs_slam.png')
    runs = sys.argv[2:] or RUNS
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 9, 'axes.edgecolor': MUTED, 'axes.labelcolor': '#52514e',
                         'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.titlesize': 10})
    single = len(runs) == 1                      # one run: the two maps side by side, larger
    fig, grid = plt.subplots(1 if single else 2, 2 if single else len(runs),
                             figsize=(14, 6.8) if single else (3.6 * len(runs), 10.5), squeeze=False, facecolor=SURFACE)
    cell = (lambda row, col: grid[0][row]) if single else (lambda row, col: grid[row][col])
    axes = grid
    report = []
    for col, run in enumerate(runs):
        maps = {v: load(run, v) for v in ('odom', 'slam')}
        have = [m for m in maps.values() if m]
        if not have:
            continue
        ex = [min(extent(m)[0] for m in have), max(extent(m)[1] for m in have),
              min(extent(m)[2] for m in have), max(extent(m)[3] for m in have)]
        for row, (variant, m) in enumerate(maps.items()):
            ax = cell(row, col)
            ax.set_facecolor(GRID)
            if m is None:
                ax.text(0.5, 0.5, 'not replayed', transform=ax.transAxes, ha='center', color=MUTED)
                continue
            ax.imshow(image(m['grid']), origin='lower', extent=extent(m), interpolation='nearest')
            t = m['traj']
            ax.plot(t[:, 0], t[:, 1], '--', color=ODOM, lw=2, label='odometry path')
            if variant == 'slam':
                ok = np.isfinite(t[:, 2])
                ax.plot(t[ok, 2], t[ok, 3], '-', color=SLAM, lw=2, label='SLAM path')
            ax.plot(t[0, 0], t[0, 1], 'o', color=TEXT, ms=5, label='start')
            s = m['summary']
            name = LABELS.get(run, run.replace('2026-11-16_', '').replace('_', ' '))
            if variant == 'odom':
                lines = [name, f"{s.get('scans_received', '?')} scans at odometry poses"]
            else:
                c = s['correction_final']
                lines = [name, f"{s.get('graph_vertices', '?')} scans matched; ends {c['pos_m']:.2f} m, {c['yaw_deg']:.0f}° off odometry"]
            if is_loop(run):                     # a loop: the robot ended where it started
                if variant == 'odom':
                    gap = math.hypot(t[-1, 0] - t[0, 0], t[-1, 1] - t[0, 1])
                    lines.append(f'odometry path ends {gap:.2f} m from its start (truth: cm)')
                else:
                    ok = np.flatnonzero(np.isfinite(t[:, 2]))
                    gap = math.hypot(t[ok[-1], 2] - t[ok[0], 2], t[ok[-1], 3] - t[ok[0], 3])
                    lines.append(f'SLAM path ends {gap:.2f} m from its start (truth: cm)')
                report.append(f'{run} {variant}: path ends {gap:.2f} m from its start')
            tape = TAPE.get(run)
            if tape:
                ax.plot([tape['x']] * 2, [-tape['half_width'], tape['half_width']], color=TAPE_C,
                        lw=3, solid_capstyle='butt', label='obstacle front (tape)')
                x = nearest_ahead(m, 0.3, tape['half_width'])
                if x is not None:
                    lines.append(f"obstacle front {x:.2f} m (tape {tape['x']:.2f}, {x - tape['x']:+.2f} m)")
                    report.append(f"{run} {variant}: obstacle front at {x:.2f} m, tape {tape['x']:.2f} m, error {x - tape['x']:+.2f} m")
            ax.set_title('\n'.join(lines), loc='left', color=TEXT, fontsize=9)
            ax.set_xlim(ex[0], ex[1]); ax.set_ylim(ex[2], ex[3]); ax.set_aspect('equal')
            ax.set_xlabel('x (m, start heading)')
            if col == 0:
                ax.set_ylabel(('ODOMETRY-ONLY MAP' if variant == 'odom' else 'SLAM MAP (slam_toolbox as is)') +
                              '\ny (m, left +)', color=TEXT)
            for spine in ax.spines.values():
                spine.set_visible(False)
    handles, labels = [], []
    for ax in axes.ravel():
        for h, l in zip(*ax.get_legend_handles_labels()):
            if l not in labels:
                handles.append(h); labels.append(l)
    handles += [plt.Rectangle((0, 0), 1, 1, fc=TEXT), plt.Rectangle((0, 0), 1, 1, fc=SURFACE, ec=MUTED),
                plt.Rectangle((0, 0), 1, 1, fc=GRID)]
    labels += ['occupied', 'free', 'unknown']
    fig.legend(handles, labels, loc='upper center', ncol=8, frameon=False,
               bbox_to_anchor=(0.5, 0.945 if single else 0.975))
    fig.suptitle('Radar depth mapping, recorded run replayed: odometry-only (left) vs SLAM (right), 5 cm cells' if single
                 else 'Radar depth mapping, recorded runs replayed: odometry-only (top) vs SLAM (bottom), 5 cm cells',
                 y=0.995, fontsize=13, color=TEXT, fontweight='bold')
    fig.tight_layout(rect=(0, 0, 1, 0.9 if single else 0.955))
    fig.savefig(out, dpi=100, bbox_inches='tight', facecolor=SURFACE)
    print('\n'.join(report)); print('saved', out)


if __name__ == '__main__':
    main()
