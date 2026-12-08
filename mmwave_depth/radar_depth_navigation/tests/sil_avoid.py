"""Software-in-the-loop: real depth_approach (avoid on) + real approach_go against a simulated 2-D world.

Fake world (this process): odom -> base_footprint TF (x, y, yaw) from integrating /radar/cmd_vel_safe
(linear and angular) with a 0.2 s actuation delay; base_footprint -> radar_link mount; obstacle
clouds of box surfaces seen from the radar (+-50 deg azimuth, +-34 deg elevation, radial depth in
0.1729 m steps), captured at 4.5 Hz and delivered 0.30 s later with the capture stamp. No hardware;
use an unused ROS domain:

    source ~/mmwave_depth/install/setup.bash
    ROS_DOMAIN_ID=89 python3 tests/sil_avoid.py <scenario> <log dir>

scenarios: right_block (a box ahead extending to the right: expect a left turn and 'avoided'),
left_block (mirror: right turn), boxed (walls on both sides and ahead: expect no escape).
Prints one JSON result line (outcome, plan, closest approach to any box point); logs in <log dir>.
"""
import array
import json
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

MOUNT = (0.10, 0.07, 0.19)
BIN = 0.1729
LIB = os.path.expanduser('~/mmwave_depth/install/radar_depth_navigation/lib/radar_depth_navigation/')
FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'doppler'))]
OUTLINE = ((0.11, 0.16), (0.11, -0.16), (0.11, 0.0), (-0.20, 0.16), (-0.20, -0.16))


def box(x0, x1, y0, y1, z0=0.0, z1=0.5, step=0.05):
    """Surface points of an axis-aligned box (all four sides and the top)."""
    pts = []
    for z in np.arange(z0, z1 + 1e-9, step):
        for x in np.arange(x0, x1 + 1e-9, step):
            pts += [(x, y0, z), (x, y1, z)]
        for y in np.arange(y0, y1 + 1e-9, step):
            pts += [(x0, y, z), (x1, y, z)]
    for x in np.arange(x0, x1 + 1e-9, step):
        for y in np.arange(y0, y1 + 1e-9, step):
            pts.append((x, y, z1))
    return np.array(pts)


SCENARIOS = {
    'right_block': lambda: box(1.75, 1.95, -0.85, 0.12),
    'left_block': lambda: box(1.75, 1.95, -0.12, 0.85),
    'boxed': lambda: np.concatenate([box(1.75, 1.85, -1.4, 1.4), box(0.3, 1.85, 0.55, 0.62), box(0.3, 1.85, -0.62, -0.55)]),
}


class World(Node):
    def __init__(self, points):
        super().__init__('sil_avoid_world')
        self.world = points
        self.x = self.y = self.yaw = 0.0
        self.commands, self.pending, self.status = [], [], None
        self.trace = []
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'radar_link'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = MOUNT
        tf.transform.rotation.w = 1.0
        self.static = StaticTransformBroadcaster(self); self.static.sendTransform(tf)
        self.tfb = TransformBroadcaster(self)
        self.cloud_pub = self.create_publisher(PointCloud2, 'radar/depth/obstacles', 5)
        self.create_subscription(Twist, '/radar/cmd_vel_safe', lambda m: self.commands.append((time.monotonic(), m.linear.x, m.angular.z)), 10)
        self.create_subscription(String, 'radar/depth/approach_status', lambda m: setattr(self, 'status', json.loads(m.data)), 10)
        self.create_timer(0.05, self.step)
        self.create_timer(0.2215, self.capture)
        self.create_timer(0.01, self.deliver)

    def step(self):
        now = time.monotonic()
        v, w = next(((v, w) for c, v, w in reversed(self.commands) if c <= now - 0.2), (0.0, 0.0))
        self.x += v * math.cos(self.yaw) * 0.05; self.y += v * math.sin(self.yaw) * 0.05; self.yaw += w * 0.05
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'odom', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.tfb.sendTransform(tf)
        self.trace.append((self.x, self.y, self.yaw))

    def capture(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rx, ry = self.x + c * MOUNT[0] - s * MOUNT[1], self.y + s * MOUNT[0] + c * MOUNT[1]
        d = self.world - [rx, ry, MOUNT[2]]
        local = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], axis=1)
        r = np.linalg.norm(local, axis=1)
        az = np.degrees(np.arctan2(local[:, 1], local[:, 0]))
        el = np.degrees(np.arcsin(np.clip(local[:, 2] / np.maximum(r, 1e-9), -1, 1)))
        keep = (np.abs(az) <= 50) & (np.abs(el) <= 34) & (r > 0.2) & (r < 8)
        local, r = local[keep], r[keep]
        q = (np.floor(r / BIN) + 0.5) * BIN                       # model depth steps
        pts = np.zeros((len(local), 4), dtype=np.float32)
        pts[:, :3] = local * (q / r)[:, None]
        self.pending.append((time.monotonic() + 0.30, self.get_clock().now(), pts))

    def deliver(self):
        while self.pending and self.pending[0][0] <= time.monotonic():
            _, stamp, pts = self.pending.pop(0)
            msg = PointCloud2(height=1, width=len(pts), fields=FIELDS, is_bigendian=False, point_step=16,
                              row_step=16 * len(pts), is_dense=True)
            msg.header.stamp, msg.header.frame_id = stamp.to_msg(), 'radar_link'
            msg.data = array.array('B', pts.tobytes())
            self.cloud_pub.publish(msg)

    def clearance(self):
        worst = math.inf
        flat = self.world[:, :2]
        for x, y, yaw in self.trace[::4]:
            c, s = math.cos(yaw), math.sin(yaw)
            for px, py in OUTLINE:
                wx, wy = x + c * px - s * py, y + s * px + c * py
                worst = min(worst, float(np.min(np.hypot(flat[:, 0] - wx, flat[:, 1] - wy))))
        return worst


def main():
    scenario, logdir = sys.argv[1], sys.argv[2]
    os.makedirs(logdir, exist_ok=True)
    node_log = open(os.path.join(logdir, f'{scenario}_node.log'), 'w')
    go_log = open(os.path.join(logdir, f'{scenario}_go.log'), 'w')
    approach = subprocess.Popen([LIB + 'depth_approach', '--ros-args', '-p', 'avoid:=true', '-p', 'stop_gap:=0.75',
                                 '-p', 'start_gap:=0.95', '-p', 'max_travel:=1.5', '-p', 'avoid_distance:=0.6',
                                 '-p', f'run_log:={os.path.join(logdir, scenario + "_runs.jsonl")}'],
                                stdout=node_log, stderr=subprocess.STDOUT)
    rclpy.init()
    world = World(SCENARIOS[scenario]())
    go, t0, result = None, time.monotonic(), {}
    try:
        while time.monotonic() - t0 < 120:
            rclpy.spin_once(world, timeout_sec=0.01)
            if go is None and time.monotonic() - t0 > 4:
                go = subprocess.Popen([LIB + 'approach_go', '--start-at', str(time.time() + 3)],
                                      stdin=subprocess.DEVNULL, stdout=go_log, stderr=subprocess.STDOUT)
            if go is not None and go.poll() is not None:
                end = time.monotonic() + 3
                while time.monotonic() < end:
                    rclpy.spin_once(world, timeout_sec=0.01)
                break
        run = (world.status or {}).get('run') or {}
        result = dict(scenario=scenario, go_exit=go.returncode if go else None, reason=run.get('reason'),
                      approach=run.get('approach'), chosen_deg=(run.get('plan') or {}).get('chosen_deg'),
                      turned_deg=run.get('turned_deg'), check_gap=run.get('check_gap'),
                      end_pose=[round(world.x, 3), round(world.y, 3), round(math.degrees(world.yaw), 1)],
                      closest_to_box=round(world.clearance(), 3), max_angular=max((abs(w) for _, _, w in world.commands), default=0))
    finally:
        if go is not None and go.poll() is None:
            go.send_signal(signal.SIGINT); go.wait(5)
        approach.send_signal(signal.SIGINT)
        try:
            approach.wait(10)
        except subprocess.TimeoutExpired:
            approach.kill(); approach.wait(); result['node_killed'] = True
        result['node_exit'] = approach.returncode
        result['last_cmds'] = [(v, w) for _, v, w in world.commands[-3:]]
        world.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(result))


if __name__ == '__main__':
    main()
