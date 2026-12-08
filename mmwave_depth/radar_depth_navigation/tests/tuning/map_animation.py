"""Animation of the odometry-only radar map being built, from a loop.launch.py recording.

Usage: python3 map_animation.py RUN_DIR [--fps 30] [--width 1280] [--out FILE.mp4]

Replays the recorded depth scans (radar/depth/scan) in the order they arrived, places each at its
wheel+IMU odometry pose (/odom at the scan's capture stamp, radar mount from /tf_static), and adds it
to an occupancy grid with slam_toolbox's (Karto's) rules as config/slam_toolbox_depth_odom.yaml sets
them: 5 cm cells; a beam passes through every cell up to its end and hits its end cell; a cell needs
more than min_pass_through (2) passes to be known, and is occupied when hits / passes > 0.1;
beams without an obstacle (+inf, NaN) are skipped, ranges beyond 8.1 m are traced as free to 8.1 m.
So the last frame is the odometry-only map of slam_replay.sh <run>/bag odom.

Each video frame (real time, --fps) shows the map so far, the path so far, the robot and the radar's
current view, and a clock from the start of the recording. Scans appear when they arrived (about
0.3 s after capture), as they would have live. Writes RUN_DIR/analysis/map_animation.mp4 (H.264) and
map_animation_sync.json: the recording time of video t = 0 and when the robot first moved, to line the
animation up with a video of the drive (match the first movement).
"""
import argparse
import json
import math
import os
import time

import numpy as np

RES = 0.05                        # m per cell (slam_toolbox resolution)
MIN_PASS, OCC_RATIO = 2, 0.1      # slam_toolbox min_pass_through, occupancy_threshold
MAX_RANGE = 8.1                   # slam_toolbox max_laser_range in config/slam_toolbox_depth*.yaml
SURFACE, GRID, TEXT, MUTED, SEC = '#fcfcfb', '#e1e0d9', '#0b0b0b', '#898781', '#52514e'
ODOM, ROBOT = '#eb6834', '#2a78d6'
FOOTPRINT = (-0.20, 0.11, -0.16, 0.16)
MOUNT = (0.10, 0.07, 0.0)         # radar in base_footprint (x, y, yaw) unless /tf_static says otherwise


def rgb(hexcolor):
    return np.array([int(hexcolor[i:i + 2], 16) for i in (1, 3, 5)], dtype=np.uint8)


def read_run(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/radar/depth/scan', '/odom', '/tf_static']))
    st = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec
    yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    scans, odom, mount, first = [], [], MOUNT, None
    while r.has_next():
        topic, data, received = r.read_next()
        received *= 1e-9
        first = received if first is None else min(first, received)
        if topic == '/radar/depth/scan':
            m = deserialize_message(data, LaserScan)
            scans.append(dict(received=received, stamp=st(m.header), a0=m.angle_min, da=m.angle_increment,
                              ranges=np.asarray(m.ranges, dtype=np.float64)))
        elif topic == '/odom':
            m = deserialize_message(data, Odometry)
            p = m.pose.pose.position
            odom.append((st(m.header), p.x, p.y, yaw(m.pose.pose.orientation)))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == 'base_footprint' and tr.child_frame_id == 'radar_link':
                    t = tr.transform.translation
                    mount = (t.x, t.y, yaw(tr.transform.rotation))
    o = np.array(odom)
    o[:, 3] = np.unwrap(o[:, 3])
    return scans, o, mount, first


def pose_at(o, t):
    return (float(np.interp(t, o[:, 0], o[:, 1])), float(np.interp(t, o[:, 0], o[:, 2])),
            float(np.interp(t, o[:, 0], o[:, 3])))


def radar_pose(base, mount):
    x, y, th = base
    mx, my, mth = mount
    return x + mx * math.cos(th) - my * math.sin(th), y + mx * math.sin(th) + my * math.cos(th), th + mth


def scan_cells(scan, rp):
    """(pass cells, hit cells) in world metres -> integer cell keys, for one scan at radar pose rp."""
    r = scan['ranges']
    angles = scan['a0'] + np.arange(len(r)) * scan['da'] + rp[2]
    use = np.isfinite(r) & (r > 0)
    r, angles = r[use], angles[use]
    hit = r <= MAX_RANGE
    length = np.minimum(r, MAX_RANGE)
    pts_x, pts_y, ray_id = [], [], []
    for i, (L, a) in enumerate(zip(length, angles)):
        s = np.arange(0.0, L + 1e-9, RES / 2)
        pts_x.append(rp[0] + s * math.cos(a)); pts_y.append(rp[1] + s * math.sin(a)); ray_id.append(np.full(len(s), i))
    if not pts_x:
        return np.zeros((0, 2), np.int64), np.zeros((0, 2), np.int64)
    cx = np.floor(np.concatenate(pts_x) / RES).astype(np.int64)
    cy = np.floor(np.concatenate(pts_y) / RES).astype(np.int64)
    rid = np.concatenate(ray_id)
    passes = np.unique(np.stack([rid, cx, cy], 1), axis=0)[:, 1:]          # each ray counts a cell once
    ex = np.floor((rp[0] + r[hit] * np.cos(angles[hit])) / RES).astype(np.int64)
    ey = np.floor((rp[1] + r[hit] * np.sin(angles[hit])) / RES).astype(np.int64)
    return passes, np.stack([ex, ey], 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run')
    ap.add_argument('--fps', type=float, default=30.0)
    ap.add_argument('--width', type=int, default=1280, help='video width in pixels (height follows the map)')
    ap.add_argument('--out', default=None)
    ap.add_argument('--preview', type=float, default=None,
                    help='only save the frame at this many seconds into the video as a PNG (a quick look)')
    args = ap.parse_args()
    run = os.path.realpath(os.path.expanduser(args.run))
    out = args.out or os.path.join(run, 'analysis', 'map_animation.mp4')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    t_start = time.time()
    scans, o, mount, first = read_run(os.path.join(run, 'bag'))
    scans.sort(key=lambda s: s['received'])
    print(f'{len(scans)} scans, {len(o)} odometry poses, mount {mount}')

    # every scan's cell updates, and the map's extent
    updates = []
    for s in scans:
        rp = radar_pose(pose_at(o, s['stamp']), mount)
        updates.append(scan_cells(s, rp) + (rp,))
    allc = np.concatenate([u[0] for u in updates if len(u[0])] + [np.floor(o[:, 1:3] / RES).astype(np.int64)])
    lo, hi = allc.min(axis=0) - 6, allc.max(axis=0) + 7
    shape = (hi[1] - lo[1], hi[0] - lo[0])                  # rows = y, cols = x
    passes = np.zeros(shape, np.int32); hits = np.zeros(shape, np.int32)
    extent = [lo[0] * RES, hi[0] * RES, lo[1] * RES, hi[1] * RES]

    # the final map, to size the view to what ends up known
    for p, h, _ in updates:
        np.add.at(passes, (p[:, 1] - lo[1], p[:, 0] - lo[0]), 1)
        np.add.at(hits, (h[:, 1] - lo[1], h[:, 0] - lo[0]), 1)
    known = passes > MIN_PASS
    rows, cols = np.nonzero(known)
    view = [extent[0] + (cols.min() - 4) * RES, extent[0] + (cols.max() + 5) * RES,
            extent[2] + (rows.min() - 4) * RES, extent[2] + (rows.max() + 5) * RES]
    view = [min(view[0], o[:, 1].min() - 0.5), max(view[1], o[:, 1].max() + 0.5),
            min(view[2], o[:, 2].min() - 0.5), max(view[3], o[:, 2].max() + 0.5)]
    final_occ = int(((hits / np.maximum(passes, 1) > OCC_RATIO) & known).sum())
    passes[:] = 0; hits[:] = 0

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    plt.rcParams.update({'font.size': 11, 'axes.edgecolor': MUTED, 'axes.labelcolor': SEC,
                         'xtick.color': MUTED, 'ytick.color': MUTED})
    aspect = (view[3] - view[2]) / (view[1] - view[0])
    dpi = 100
    w_in = args.width / dpi
    h_in = max(3.2, w_in * aspect * 0.86 + 1.6)               # map plus title, legend and margins
    fig = plt.figure(figsize=(w_in, h_in), dpi=dpi, facecolor=SURFACE)
    ax = fig.add_axes([0.06, 0.16, 0.92, 0.66 if h_in < 5 else 0.72])     # bottom room: x label above the legend
    ax.set_facecolor(GRID)
    img = np.empty(shape + (3,), np.uint8); img[:] = rgb(GRID)
    im = ax.imshow(img, origin='lower', extent=extent, interpolation='nearest')
    path_line, = ax.plot([], [], '--', color=ODOM, lw=2, label='path (wheel + IMU odometry)')
    ax.plot(o[0, 1], o[0, 2], 'o', color=TEXT, ms=6, label='start', zorder=5)
    fan = Polygon(np.zeros((3, 2)), closed=True, fc=ROBOT, ec='none', alpha=0.16, zorder=3, label="radar's current view")
    ax.add_patch(fan)
    beams = ax.scatter([], [], s=6, color=ROBOT, zorder=4)
    robot = Polygon(np.zeros((4, 2)), closed=True, fc=ROBOT, ec=SURFACE, lw=1.2, zorder=6, label='robot')
    ax.add_patch(robot)
    nose, = ax.plot([], [], '-', color=SURFACE, lw=2, zorder=7)
    ax.set_xlim(view[0], view[1]); ax.set_ylim(view[2], view[3]); ax.set_aspect('equal')
    ax.set_xlabel('x (m, start heading)'); ax.set_ylabel('y (m, left +)')
    for sp in ax.spines.values():
        sp.set_visible(False)
    fig.text(0.06, 0.955, 'Radar map built live: learned depth + odometry (no SLAM)', fontsize=15,
             fontweight='bold', color=TEXT, va='top')
    clock = fig.text(0.98, 0.955, '', fontsize=15, color=TEXT, va='top', ha='right', family='monospace')
    stats = fig.text(0.06, 0.885, '', fontsize=11, color=SEC, va='top')
    handles = [path_line, robot, fan, beams,
               plt.Rectangle((0, 0), 1, 1, fc=TEXT), plt.Rectangle((0, 0), 1, 1, fc=SURFACE, ec=MUTED),
               plt.Rectangle((0, 0), 1, 1, fc=GRID)]
    labels = ['path (wheel + IMU odometry)', 'robot', "radar's current view", 'obstacle in view',
              'occupied', 'free', 'unknown']
    fig.legend(handles, labels, loc='lower center', ncol=7, frameon=False, fontsize=10, bbox_to_anchor=(0.5, 0.0))
    fig.canvas.draw()
    W, H = fig.canvas.get_width_height()
    W, H = W - W % 2, H - H % 2                          # H.264 needs even sizes

    import cv2
    writer = None if args.preview is not None else cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'avc1'), args.fps, (W, H))
    if writer is not None and not writer.isOpened():
        raise SystemExit(f'cannot write {out}')

    t0, t1 = first, max(scans[-1]['received'], o[-1, 0])
    # first movement: odometry over 0.25 s windows faster than 2 cm/s or 3 deg/s
    idx = np.searchsorted(o[:, 0], o[:, 0] + 0.25)
    ok = idx < len(o)
    dt = o[idx[ok], 0] - o[ok, 0]
    moving = (np.hypot(o[idx[ok], 1] - o[ok, 1], o[idx[ok], 2] - o[ok, 2]) / dt > 0.02) | \
             (np.abs(o[idx[ok], 3] - o[ok, 3]) / dt > math.radians(3))
    t_move = float(o[np.flatnonzero(moving)[0], 0]) if moving.any() else None
    t_stop = float(o[np.flatnonzero(moving)[-1], 0]) if moving.any() else None
    occ_c, free_c, unk_c = rgb(TEXT), rgb(SURFACE), rgb(GRID)
    nxt, n_frames, last_scan, path_n = 0, int(math.ceil((t1 - t0) * args.fps)) + 1, None, 0
    for f in range(n_frames):
        tf = t0 + f / args.fps
        changed = []
        while nxt < len(scans) and scans[nxt]['received'] <= tf:
            p, h, rp = updates[nxt]
            np.add.at(passes, (p[:, 1] - lo[1], p[:, 0] - lo[0]), 1)
            np.add.at(hits, (h[:, 1] - lo[1], h[:, 0] - lo[0]), 1)
            changed.append(p)
            last_scan = (scans[nxt], rp, h)
            nxt += 1
        if changed:
            c = np.unique(np.concatenate(changed), axis=0)
            rr, cc = c[:, 1] - lo[1], c[:, 0] - lo[0]
            pa, hi_ = passes[rr, cc], hits[rr, cc]
            state = np.where(pa > MIN_PASS, np.where(hi_ / np.maximum(pa, 1) > OCC_RATIO, 2, 1), 0)
            img[rr, cc] = np.where(state[:, None] == 2, occ_c, np.where(state[:, None] == 1, free_c, unk_c))
            im.set_data(img)
        if args.preview is not None and tf - t0 < args.preview:
            continue
        sel = o[:, 0] <= tf
        path_line.set_data(o[sel, 1], o[sel, 2])
        bx, by, bth = pose_at(o, tf)
        x0, x1, y0, y1 = FOOTPRINT
        corners = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
        R = np.array([[math.cos(bth), -math.sin(bth)], [math.sin(bth), math.cos(bth)]])
        robot.set_xy(corners @ R.T + [bx, by])
        nose.set_data([bx, bx + 0.25 * math.cos(bth)], [by, by + 0.25 * math.sin(bth)])
        if last_scan is not None:
            s, rp, h = last_scan
            r = s['ranges']; a = s['a0'] + np.arange(len(r)) * s['da'] + rp[2]
            reach = np.where(np.isfinite(r), np.minimum(r, MAX_RANGE), 2.5)   # no obstacle: a short open ray
            fan.set_xy(np.vstack([[rp[0], rp[1]], np.stack([rp[0] + reach * np.cos(a), rp[1] + reach * np.sin(a)], 1)]))
            fin = np.isfinite(r) & (r <= MAX_RANGE)
            beams.set_offsets(np.stack([rp[0] + r[fin] * np.cos(a[fin]), rp[1] + r[fin] * np.sin(a[fin])], 1))
        el = tf - t0
        clock.set_text(f't = {int(el // 60)}:{el % 60:04.1f}')
        driven = float(np.sum(np.hypot(np.diff(o[sel, 1]), np.diff(o[sel, 2])))) if sel.sum() > 1 else 0.0
        stats.set_text(f'{nxt} radar scans mapped   ·   {driven:.1f} m driven   ·   '
                       f'map {int((img == occ_c).all(axis=2).sum())} occupied cells (5 cm)')
        if args.preview is not None:
            png = os.path.join(os.path.dirname(out), f'map_animation_preview_{args.preview:.0f}s.png')
            fig.savefig(png, dpi=dpi, facecolor=SURFACE); print('preview', png, f'{W}x{H}'); return
        fig.canvas.draw()
        frame = np.asarray(fig.canvas.buffer_rgba())[:H, :W, :3]
        writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
        if f % int(args.fps * 20) == 0:
            print(f'  frame {f}/{n_frames} (t = {el:.0f} s), {time.time() - t_start:.0f} s elapsed', flush=True)
    writer.release()
    fig.savefig(os.path.join(os.path.dirname(out), 'map_animation_last_frame.png'), dpi=dpi, facecolor=SURFACE)
    sync = dict(video=out, fps=args.fps, size=[W, H], frames=n_frames, duration_s=round(n_frames / args.fps, 2),
                video_t0_recording_time=round(t0, 3),
                video_t0_local=time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t0)) + f'.{int((t0 % 1) * 1000):03d}',
                robot_first_moves_at_video_s=round(t_move - t0, 2) if t_move else None,
                robot_last_moves_at_video_s=round(t_stop - t0, 2) if t_stop else None,
                scans=len(scans), final_occupied_cells=final_occ,
                note='Line up the drive video by its first movement: shift so the robot starts moving at '
                     'robot_first_moves_at_video_s in this animation.')
    json.dump(sync, open(os.path.join(os.path.dirname(out), 'map_animation_sync.json'), 'w'), indent=1)
    print(json.dumps(sync, indent=1)); print(f'done in {time.time() - t_start:.0f} s')


if __name__ == '__main__':
    main()
