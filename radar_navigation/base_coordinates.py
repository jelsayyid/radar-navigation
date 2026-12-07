"""Native TurtleBot axes -> radar-facing canonical body/world axes.

The canonical frames (odom, base_footprint, base_link) have +x where the radar looks. Whether
that is the TurtleBot's own (native) forward depends on where the radar is mounted:

- Since 2026-11-16 the radar faces the native forward (it sits just ahead of the left wheel,
  past the front plate). Canonical axes are the native axes, every mapping here is the identity,
  and base_frame_adapter publishes no half-turns. Floor check 2026-11-16: the previous mapping
  drove the robot 0.11 m (native odometry -0.1095 m) away from the radar's view.
- 2026-11-08 to 2026-11-15 the radar faced the native rear (RADAR_FACES_NATIVE_REAR = True).
  Supported-wheel isolation verified native right is canonical left, native left is canonical
  right, and positive native wheel motion rolls both backward. A half turn of both world and
  body preserves yaw and negates planar position.
"""
import math

RADAR_FACES_NATIVE_REAR = False
_S = -1 if RADAR_FACES_NATIVE_REAR else 1     # sign of planar x/y between native and canonical


def native_command(linear, angular):
    return _S*linear, angular


def canonical_wheels(left, right):
    return (-right, -left) if RADAR_FACES_NATIVE_REAR else (left, right)


def canonical_pose(position, quaternion):
    x,y,z=position;qx,qy,qz,qw=quaternion
    # Rz(pi) * T_native * Rz(pi)^-1 when flipped (quaternion conjugation); identity otherwise.
    return (_S*x,_S*y,z),(_S*qx,_S*qy,qz,qw)


def canonical_vector(vector):
    x,y,z=vector
    return _S*x,_S*y,z


def canonical_covariance(covariance):
    if len(covariance)!=36:raise ValueError('Expected 6x6 covariance')
    signs=(_S,_S,1,_S,_S,1)
    return [float(covariance[i*6+j])*signs[i]*signs[j] for i in range(6) for j in range(6)]
