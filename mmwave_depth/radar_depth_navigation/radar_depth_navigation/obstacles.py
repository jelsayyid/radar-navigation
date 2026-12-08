"""Depth-map points -> obstacle points: drop the floor, overhead returns, far returns and the robot.

No ROS imports. Heights are z in the robot's base_footprint (z = 0 on the floor plane the wheels
stand on), so the filter needs the radar mount transform (base_footprint <- radar_link).

This project's base_footprint has +x out of the radar's antennas. Since 2026-11-16 that is the
stock TurtleBot3's own forward (radar_navigation's base_coordinates.RADAR_FACES_NATIVE_REAR =
False). The stock Waffle Pi body box spans x -0.197..0.069 m and its wheels reach |y| = 0.153 m.
The radar's antenna centre is at x 0.10 m (measured), past the front plate, so the robot's front
edge is taken as 0.11 m. Until 2026-11-15 the radar faced the native
rear and the outline was (-0.07, 0.20, -0.16, 0.16).
"""
import numpy as np

FOOTPRINT = (-0.20, 0.11, -0.16, 0.16)    # x_min, x_max, y_min, y_max of the robot, base_footprint (m)
# Label values are indices here; new reasons go at the end so recorded labels keep their meaning.
REASONS = ('kept', 'floor', 'overhead', 'far', 'robot', 'no_return', 'near')


def rotation_matrix(qx, qy, qz, qw):
    """Unit quaternion -> 3 x 3 rotation matrix."""
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def to_base(points, rotation, translation):
    """(..., 3) points in the sensor frame -> the same points in base_footprint."""
    return np.asarray(points, dtype=np.float64) @ np.asarray(rotation).T + np.asarray(translation)


def classify(base_points, sensor_xy, min_height, max_height, max_range, footprint=FOOTPRINT,
             margin=0.05):
    """Label every point with the index of its reason in REASONS (0 = kept as an obstacle).

    Args:
        base_points: (..., 3) points in base_footprint; NaN where a ray had no return.
        sensor_xy: radar position (x, y) in base_footprint, for the range limit.
        min_height, max_height: obstacle heights kept, metres above the floor. Below
            min_height is the floor (or below it); above max_height is overhead.
        max_range: horizontal distance from the radar beyond which returns are dropped.
        footprint: robot outline (x_min, x_max, y_min, y_max) in base_footprint; returns inside
            it, grown by margin, are the robot itself.
    """
    p = np.asarray(base_points, dtype=np.float64)
    x, y, z = p[..., 0], p[..., 1], p[..., 2]
    label = np.zeros(p.shape[:-1], dtype=np.uint8)
    x0, x1, y0, y1 = footprint
    with np.errstate(invalid='ignore'):          # NaN rays compare False; labelled below
        robot = (x >= x0 - margin) & (x <= x1 + margin) & (y >= y0 - margin) & (y <= y1 + margin)
        far = np.hypot(x - sensor_xy[0], y - sensor_xy[1]) > max_range
        label[z > max_height] = REASONS.index('overhead')
        label[z < min_height] = REASONS.index('floor')
        label[far] = REASONS.index('far')
        label[robot] = REASONS.index('robot')
    label[~np.isfinite(p).all(axis=-1)] = REASONS.index('no_return')
    return label


def mark_near(label, sensor_points, min_depth):
    """Relabel would-be obstacles within min_depth of the radar as 'near' (ignored). In place.

    While the robot moves, the model returns hundreds to thousands of false points at its two
    shortest depth steps (0.26 and 0.43 m); at rest it returns none (PROGRESS.md, 2026-11-16).
    depth_approach ignores the same zone. Only points that would have been kept change label, so
    the floor still shows as floor.

    Args:
        label: labels from classify(), changed in place and returned.
        sensor_points: the same points in the radar's own frame, so that their norm is the
            distance from the radar.
        min_depth: metres; 0 keeps every obstacle.
    """
    if min_depth > 0:
        with np.errstate(invalid='ignore'):
            near = np.linalg.norm(np.asarray(sensor_points, dtype=np.float64), axis=-1) < min_depth
        label[(label == REASONS.index('kept')) & near] = REASONS.index('near')
    return label


def push_out(points, offset):
    """Move (N, 3) points in the radar's own frame `offset` metres further out along their rays.

    The model reads obstacles short: tape vs model on 2026-11-16 (radar board front to the obstacle):
    run 5 1.13/0.96 m and 0.70/0.54 m, run 7 ~1.6/~1.43 m and 0.90/0.76 m: -0.14 to -0.17 m, about
    constant from 0.7 to 1.6 m (one depth step is 0.17 m, so single readings scatter +-0.09 m).
    Applied after the filter decisions, which stay on the model's own distances.
    """
    p = np.asarray(points, dtype=np.float64)
    if offset == 0 or len(p) == 0:
        return p
    norm = np.linalg.norm(p, axis=-1, keepdims=True)
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.where(norm > 0, p * (norm + offset) / norm, p)


def counts(label):
    """Number of points per reason, as a dict keyed by REASONS."""
    found = np.bincount(np.ravel(label), minlength=len(REASONS))
    return {name: int(found[i]) for i, name in enumerate(REASONS)}


def one_per_voxel(points, voxel):
    """Sorted indices of one point (the first) per voxel cube of side `voxel`, for (N, 3) points.

    Thins the cloud for consumers that work per point in Python (radar_node). With voxels
    smaller than their grid cells, the occupancy they build is unchanged. voxel <= 0 keeps all.
    """
    points = np.asarray(points)
    if voxel <= 0 or len(points) == 0:
        return np.arange(len(points))
    _, first = np.unique(np.floor(points / voxel).astype(np.int64), axis=0, return_index=True)
    return np.sort(first)
