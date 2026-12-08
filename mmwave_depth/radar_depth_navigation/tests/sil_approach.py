"""Software-in-the-loop: real depth_approach + real approach_go against a simulated robot and box.

Fake world (this process): odom -> base_footprint TF from integrating /radar/cmd_vel_safe with a
0.2 s actuation delay; base_footprint -> radar_link mount; obstacle clouds (box face + far wall) in
radar_link, captured at 4.5 Hz, depth quantized to 0.1729 m bins from the radar, delivered 0.30 s
after capture with the capture stamp. No hardware; use an unused ROS domain:

    source ~/mmwave_depth/install/setup.bash
    ROS_DOMAIN_ID=89 python3 tests/sil_approach.py <scenario> <log dir>

scenarios: box (stop for a box, gap 1.40 m at the start), missed (box never detected: max_travel,
here 1.2 m), dropout (obstacle clouds stop 12 s in: stale_perception), sigint (Ctrl+C to
approach_go mid-run: enable_released), scheduled (approach_go --start-at). Prints one JSON result line; logs go to <log dir>.
Not collected by pytest (it starts processes and takes about 30 s per scenario).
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
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

MOUNT = (0.10, 0.07, 0.19)            # radar_navigation's radar_mount.yaml since 2026-11-16
from radar_depth_navigation.obstacles import FOOTPRINT
FRONT = FOOTPRINT[1]
LIB = os.path.expanduser('~/mmwave_depth/install/radar_depth_navigation/lib/radar_depth_navigation/')
BIN = 0.1729
FIELDS = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(('x', 'y', 'z', 'doppler'))]


class World(Node):
    def __init__(self, box, detect, dropout_at):
        super().__init__('sil_world')
        self.box, self.detect, self.dropout_at = box, detect, dropout_at
        self.x, self.commands, self.pending = 0.0, [], []
        self.t0 = time.monotonic()
        self.static = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'radar_link'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = MOUNT
        tf.transform.rotation.w = 1.0
        self.static.sendTransform(tf)
        self.tfb = TransformBroadcaster(self)
        self.cloud_pub = self.create_publisher(PointCloud2, 'radar/depth/obstacles', 5)
        self.create_subscription(Twist, '/radar/cmd_vel_safe', self.cmd, 10)
        self.status = None
        self.create_subscription(String, 'radar/depth/approach_status', self.on_status, 10)
        self.create_timer(0.05, self.step)
        self.create_timer(0.2215, self.capture)
        self.create_timer(0.01, self.deliver)
        self.max_cmd = 0.0

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def cmd(self, msg):
        self.commands.append((time.monotonic(), msg.linear.x))
        self.max_cmd = max(self.max_cmd, msg.linear.x)

    def step(self):
        now = time.monotonic()
        applied = next((v for c, v in reversed(self.commands) if c <= now - 0.2), 0.0)
        self.x += applied * 0.05
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'odom', 'base_footprint'
        tf.transform.translation.x = self.x
        tf.transform.rotation.w = 1.0
        self.tfb.sendTransform(tf)

    def capture(self):
        if self.dropout_at is not None and time.monotonic() - self.t0 > self.dropout_at:
            return
        stamp = self.get_clock().now()
        pts = []
        def face(x_odom, ys, zs):
            d = x_odom - (self.x + MOUNT[0])
            q = (math.floor(d / BIN) + 0.5) * BIN
            for y in ys:
                for z in zs:
                    pts.append((q, y - MOUNT[1], z - MOUNT[2], 0.0))
        face(5.0, np.arange(-1.5, 1.5, 0.05), [0.3, 0.6])              # far wall
        if self.detect:
            face(self.box, np.arange(-0.2, 0.2, 0.05), np.arange(0.12, 0.5, 0.05))
        self.pending.append((time.monotonic() + 0.30, stamp, np.array(pts, dtype=np.float32)))

    def deliver(self):
        while self.pending and self.pending[0][0] <= time.monotonic():
            _, stamp, pts = self.pending.pop(0)
            msg = PointCloud2(height=1, width=len(pts), fields=FIELDS, is_bigendian=False,
                              point_step=16, row_step=16 * len(pts), is_dense=True)
            msg.header.stamp, msg.header.frame_id = stamp.to_msg(), 'radar_link'
            msg.data = array.array('B', pts.tobytes())
            self.cloud_pub.publish(msg)


def main():
    scenario, logdir = sys.argv[1], sys.argv[2]
    box = FRONT + 1.40             # box face 1.40 m ahead of the robot's front
    detect = scenario != 'missed'
    dropout = 12.0 if scenario == 'dropout' else None
    run_log = os.path.join(logdir, f'{scenario}_runs.jsonl')
    node_log = open(os.path.join(logdir, f'{scenario}_node.log'), 'w')
    go_log = open(os.path.join(logdir, f'{scenario}_go.log'), 'w')
    approach = subprocess.Popen([LIB + 'depth_approach', '--ros-args',
                                 '-p', f'run_log:={run_log}', '-p', 'max_travel:=1.2'],
                                stdout=node_log, stderr=subprocess.STDOUT)
    rclpy.init()
    world = World(box, detect, dropout)
    go = None
    t0 = time.monotonic()
    result = {}
    try:
        while time.monotonic() - t0 < 60:
            rclpy.spin_once(world, timeout_sec=0.01)
            if go is None and time.monotonic() - t0 > 4:
                if scenario == 'scheduled':     # approach_go --start-at, no Enter
                    go = subprocess.Popen([LIB + 'approach_go', '--start-at', str(time.time() + 5)],
                                          stdin=subprocess.DEVNULL, stdout=go_log, stderr=subprocess.STDOUT)
                else:
                    go = subprocess.Popen([LIB + 'approach_go'],
                                          stdin=subprocess.PIPE, stdout=go_log, stderr=subprocess.STDOUT, text=True)
                    go.stdin.write('\n')
                    go.stdin.flush()
            if scenario == 'sigint' and go is not None and go.poll() is None and world.x > 0.3:
                go.send_signal(signal.SIGINT)
            if go is not None and go.poll() is not None:
                # let the robot settle and the node finish its summary
                end = time.monotonic() + 3
                while time.monotonic() < end:
                    rclpy.spin_once(world, timeout_sec=0.01)
                break
        result = dict(scenario=scenario, go_exit=go.returncode if go else None, robot_x=round(world.x, 4),
                      true_final_gap=round(box - (world.x + FRONT), 4), max_cmd=world.max_cmd,
                      status_state=(world.status or {}).get('state'), status_reason=(world.status or {}).get('reason'),
                      run=(world.status or {}).get('run'))
    finally:
        if go is not None and go.poll() is None:
            go.send_signal(signal.SIGINT); go.wait(5)
        approach.send_signal(signal.SIGINT)
        try:
            approach.wait(10)
        except subprocess.TimeoutExpired:
            approach.kill(); approach.wait()
            result['node_killed'] = True
        result['node_exit'] = approach.returncode
        # after the node exits, the last commands it sent must be zero
        result['last_cmds'] = [v for _, v in world.commands[-3:]]
        world.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(result))


if __name__ == '__main__':
    main()
