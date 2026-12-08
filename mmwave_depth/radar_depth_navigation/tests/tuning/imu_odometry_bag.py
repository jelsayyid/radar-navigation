"""Copy a recording with its wheel odometry replaced by wheel distance + IMU heading.

Usage: python3 imu_odometry_bag.py IN_BAG OUT_BAG

The base's odometry (turtlebot3_node, odometry.use_imu false in base.launch.py) takes heading from the
wheel speed difference, which a skidding wheel corrupts (2026-11-18 loop: -497 deg of wheel heading
for -342 deg of gyro). Here the heading is the IMU's orientation yaw (/base/native_imu, relative to its
first value) and the travel is the mean wheel advance (/base/native_joint_states, radius 0.033 m),
integrated at the joint-state rate. The copy keeps /radar/depth/points and /tf_static unchanged, and
rewrites the native_odom -> native_base_footprint transforms in /tf and /odom with that pose, so the
mapping replays (slam_replay.sh) run on it unchanged.
"""
import math
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage

RADIUS = 0.033                     # radar_navigation config/waffle_pi_base.yaml wheels.radius
KEEP = ['/radar/depth/points', '/tf', '/tf_static', '/odom']
PARENT, CHILD = 'native_odom', 'native_base_footprint'


def stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


def main():
    src, dst = sys.argv[1], sys.argv[2]
    # pass 1: the IMU heading and wheel advance
    imu, joints = [], []
    r = reader(src, ['/base/native_imu', '/base/native_joint_states'])
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/base/native_imu':
            m = deserialize_message(data, Imu)
            imu.append((stamp(m.header), yaw_of(m.orientation)))
        else:
            m = deserialize_message(data, JointState)
            pos = dict(zip(m.name, m.position))
            joints.append((stamp(m.header), pos['wheel_left_joint'], pos['wheel_right_joint']))
    I, J = np.array(imu), np.array(joints)
    imu_yaw = np.unwrap(I[:, 1]) - np.unwrap(I[:, 1])[0]
    advance = np.diff(J[:, 1] + J[:, 2]) / 2 * RADIUS
    tm = (J[1:, 0] + J[:-1, 0]) / 2
    heading_mid = np.interp(tm, I[:, 0], imu_yaw)
    x = np.concatenate([[0.0], np.cumsum(advance * np.cos(heading_mid))])
    y = np.concatenate([[0.0], np.cumsum(advance * np.sin(heading_mid))])

    def pose(t):
        return (float(np.interp(t, J[:, 0], x)), float(np.interp(t, J[:, 0], y)),
                float(np.interp(t, I[:, 0], imu_yaw)))

    def set_pose(p, q, t):
        px, py, th = pose(t)
        p.x, p.y = px, py
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(th / 2), math.cos(th / 2)

    # pass 2: copy, rewriting the odometry
    meta = {t.name: t for t in reader(src, KEEP).get_all_topics_and_types()}
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name in KEEP:
        if name in meta:
            w.create_topic(meta[name])
    r = reader(src, KEEP)
    rewritten = 0
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == '/tf':
            m = deserialize_message(data, TFMessage)
            for tr in m.transforms:
                if tr.header.frame_id == PARENT and tr.child_frame_id == CHILD:
                    set_pose(tr.transform.translation, tr.transform.rotation, stamp(tr.header))
                    rewritten += 1
            data = serialize_message(m)
        elif topic == '/odom':
            m = deserialize_message(data, Odometry)
            set_pose(m.pose.pose.position, m.pose.pose.orientation, stamp(m.header))
            data = serialize_message(m)
        w.write(topic, data, t)
    del w
    end = pose(J[-1, 0])
    print(f'{rewritten} odometry transforms rewritten; wheel + IMU end pose x {end[0]:+.3f} y {end[1]:+.3f} m, '
          f'heading {math.degrees(end[2]):+.1f} deg ({math.hypot(end[0], end[1]):.3f} m from the start)')


if __name__ == '__main__':
    main()
