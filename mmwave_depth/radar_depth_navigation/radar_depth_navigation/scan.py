"""Learned depth -> a planar laser scan for 2D SLAM (slam_toolbox, Cartographer). No ROS imports.

Every column of the depth map is one azimuth: its rays share one horizontal direction in
radar_link (rays.ray_directions gives atan2(y, x) = -azimuth at every elevation). So the depth
map becomes a laser scan with one beam per column. A beam's range is the horizontal distance from
the radar to the column's nearest ray that depth_obstacles' filter keeps (obstacles.classify and
mark_near: above the floor cut, below the overhead cut, within max_range, outside the robot,
beyond the near zone), moved out by the same range calibration as the published obstacles
(obstacles.push_out). The scan is the planar version of the cloud the occupancy grid is built from.

Beams follow REP 117:
- +inf: the column saw floor, overhead or far returns but nothing in the obstacle band, so no
  obstacle within range_max;
- NaN: the column has no usable return at all (no model return, or only near-zone returns,
  which are unreliable while moving).

LaserScan angles grow counter-clockwise (to the left) and the model's azimuth grows to the right,
so beam k is depth-map column n_az - 1 - k.
"""
import math

import numpy as np

from .obstacles import REASONS, push_out

KEPT = REASONS.index('kept')
# Returns that show the column was observed with nothing in the obstacle band. 'robot' is left out:
# a hit on the robot's own body says nothing about the space beyond it.
OBSERVED = [REASONS.index(r) for r in ('floor', 'overhead', 'far')]


def beam_angles(az_min, az_max, n_az):
    """Scan layout for a model grid: (angle_min, angle_increment, beams), radians.

    The grid's columns are centred at az_min + (j + 0.5) * step, step = (az_max - az_min) / n_az,
    positive to the right (rays.py). Beam k is column n_az - 1 - k, at angle -azimuth.
    """
    step = (az_max - az_min) / n_az
    return -(az_min + (n_az - 0.5) * step), step, int(n_az)


def column_ranges(sensor_points, label, range_offset=0.0):
    """Nearest kept obstacle in each depth-map column -> scan ranges, beam k = column n_az - 1 - k.

    Args:
        sensor_points: (n_el, n_az, 3) points in radar_link (a level mount), NaN where a ray had
            no return.
        label: (n_el, n_az) decisions from obstacles.classify and mark_near (0 = kept).
        range_offset: metres added along each ray before measuring, as obstacles.push_out.

    Returns:
        (n_az,) float32 ranges in metres: the horizontal distance from the radar to the column's
        nearest kept point; +inf where the column saw only floor, overhead or far returns; NaN
        where it saw nothing usable.
    """
    p = np.asarray(sensor_points, dtype=np.float64)
    label = np.asarray(label)
    if p.ndim != 3 or p.shape[2] != 3 or p.shape[:2] != label.shape:
        raise ValueError(f'expected (n_el, n_az, 3) points and (n_el, n_az) labels, '
                         f'got {p.shape} and {label.shape}')
    kept = label == KEPT
    moved = push_out(p.reshape(-1, 3), range_offset).reshape(p.shape)
    with np.errstate(invalid='ignore'):
        horizontal = np.where(kept, np.hypot(moved[..., 0], moved[..., 1]), np.inf)
    nearest = horizontal.min(axis=0)
    observed = np.isin(label, OBSERVED).any(axis=0)
    ranges = np.where(np.isfinite(nearest), nearest, np.where(observed, np.inf, np.nan))
    return ranges[::-1].astype(np.float32)


def beam_counts(ranges):
    """Beams with an obstacle, free (+inf) and unknown (NaN), as a dict."""
    r = np.asarray(ranges)
    return dict(obstacle=int(np.isfinite(r).sum()), free=int(np.isposinf(r).sum()),
                unknown=int(np.isnan(r).sum()))


def beam_states(ranges):
    """LaserScan ranges -> (rounded ranges with None, state string 'o'/'f'/'u', counts, nearest)."""
    out, states, nearest = [], [], None
    for i, r in enumerate(ranges):
        if math.isfinite(r):
            out.append(round(float(r), 3))
            states.append('o')
            if nearest is None or r < ranges[nearest]:
                nearest = i
        else:
            out.append(None)
            states.append('f' if r > 0 else 'u')            # +inf free; NaN (and -inf) unknown
    s = ''.join(states)
    return out, s, dict(obstacle=s.count('o'), free=s.count('f'), unknown=s.count('u')), nearest
