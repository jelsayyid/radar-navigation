"""Model depth maps -> ray directions and points in radar_link. No ROS imports.

The model's output grid (model.json "grid") is the training camera's view. Row i has elevation
el_min + (i + 0.5) * d_el and column j azimuth az_min + (j + 0.5) * d_az, with az = atan2(x, z)
and el = atan2(y, z) in camera axes (x right, y down, z forward). So row 0 is the top of the
view and column 0 its left. Each depth is the radial distance along the ray in metres, NaN
where the model found no return.

radar_link uses ROS axes (x forward, y left, z up), so a camera direction (x, y, z) is
(z, -x, -y) there. The model's origin is the training rig's camera, about 4 cm from radar0;
it is treated as the radar's own position (a quarter of one 17 cm depth bin).
"""
import numpy as np


def ray_directions(azimuth, elevation):
    """Unit vector of every ray, in radar_link axes.

    Args:
        azimuth: (n_az,) radians, positive to the right of the boresight.
        elevation: (n_el,) radians, positive below the boresight.

    Returns:
        (n_el, n_az, 3) float32; [i, j] is the ray of depth-map row i, column j.
    """
    tan_az = np.tan(np.asarray(azimuth, dtype=np.float64))[None, :]
    tan_el = np.tan(np.asarray(elevation, dtype=np.float64))[:, None]
    norm = np.sqrt(1.0 + tan_az ** 2 + tan_el ** 2)
    return np.stack([1.0 / norm, -tan_az / norm, -tan_el / norm], axis=-1).astype(np.float32)


def depth_points(depth, directions):
    """Depth map (n_el, n_az) -> points (n_el, n_az, 3) float32 in radar_link.

    Rays without a return (NaN depth) give NaN points, so the result keeps the image layout.
    """
    depth = np.asarray(depth, dtype=np.float32)
    if depth.shape != directions.shape[:2]:
        raise ValueError(f'depth map {depth.shape} does not match the ray grid {directions.shape[:2]}')
    return depth[..., None] * directions


def summary(depth):
    """Share of rays with a return, and the median and nearest of their depths (m)."""
    hits = np.asarray(depth)[np.isfinite(depth)]
    if not hits.size:
        return dict(returns=0.0, median_m=None, nearest_m=None)
    return dict(returns=round(hits.size / np.asarray(depth).size, 4),
                median_m=round(float(np.median(hits)), 3), nearest_m=round(float(hits.min()), 3))
