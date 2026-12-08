"""ROS 2 node depth_approach: slow straight approach that stops before the nearest obstacle ahead.

The logic is approach.py (ROS-free). This node feeds it:
- obstacles: radar/depth/obstacles from depth_obstacles (floor, overhead and robot already removed),
  stamped with the radar frame's capture time. Each cloud is moved into fixed_frame (odom) with
  the robot's pose at that capture time, then, on every tick, back into base_frame with the
  robot's pose now. So the 0.3 s from capture to here is compensated with odometry. The last
  window_frames clouds are kept; the gap acted on is the one confirm_frames of them agree on
  (approach.confirmed_gap: by default 2 of 3), which rejects the model's single-frame bursts of
  false near returns while moving. Points closer than min_depth to the radar (default 0.45 m: the
  model's two shortest depth steps, which fill with false returns whenever the robot moves) are
  ignored, so the robot is blind to anything that appears that close; stop_gap (0.60 m) keeps the
  stop a full depth step outside that zone.
- the enable lease: /radar/enable (std_msgs/Bool), the same lease radar_navigation's
  base_watchdog requires; true must be refreshed within 0.3 s. approach_go holds it.
- odometry: the TF fixed_frame -> base_frame (radar_navigation's base.launch.py).

Publishes /radar/cmd_vel_safe (geometry_msgs/Twist, radar-facing: +x is towards the radar's view),
which only radar_navigation's base_watchdog reads. The watchdog adds its own leases and caps and
sends nothing but zero unless it was started with actuate:=true. Also publishes
radar/depth/approach_status (std_msgs/String JSON, 5 Hz): state, reason, gap, nearest corridor
point, ages, travel, the current or last run's summary, and the settings.

With fixed_frame equal to base_frame (no odometry: stationary), it never drives; it reports the
gap only (monitoring, e.g. for the box test). Runs in the system Python.
"""
import json
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from .approach import (ACTIVE, DRIVING, ESCAPING, STOPPED, TURNING, Approach, _round as _r, beyond, confirmed_gap,
                       corridor_gap)
from .obstacle_node import cloud_xyz
from .obstacles import FOOTPRINT, rotation_matrix, to_base


def matrix(tf):
    """TransformStamped -> (rotation 3 x 3, translation 3)."""
    t, q = tf.transform.translation, tf.transform.rotation
    return rotation_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


class DepthApproach(Node):
    def __init__(self):
        super().__init__('depth_approach')
        p = {name: self.declare_parameter(name, default).value for name, default in dict(
            input_topic='radar/depth/obstacles', fixed_frame='odom', base_frame='base_footprint',
            cmd_topic='/radar/cmd_vel_safe', enable_topic='/radar/enable',
            speed=0.05, stop_gap=0.60, start_gap=0.80, max_travel=1.0, min_depth=0.45,
            front=FOOTPRINT[1], half_width=0.26, min_points=1,
            perception_timeout=0.8, odom_timeout=0.3, reaction=0.25, rate=20.0,
            confirm_frames=2, window_frames=3,
            avoid=False, avoid_angles_deg=[15.0, 20.0, 30.0, 40.0, 50.0, 60.0], avoid_clear=1.0,
            avoid_distance=0.6, avoid_half_width=0.36, turn_rate=0.2, settle_time=1.5, rotate_clearance=0.40,
            escape_hop=0.3, avoid_side='auto', stall_time=3.0, stall_travel=0.01,
            run_log=os.path.expanduser('~/mmwave_depth/recordings/approach_runs.jsonl')).items()}
        self.p = p
        if not 1 <= p['confirm_frames'] <= p['window_frames']:
            raise ValueError('need 1 <= confirm_frames <= window_frames')
        self.drive = p['fixed_frame'] != p['base_frame']
        self.approach = Approach(speed=p['speed'], stop_gap=p['stop_gap'], start_gap=p['start_gap'],
                                 max_travel=p['max_travel'], perception_timeout=p['perception_timeout'],
                                 odom_timeout=p['odom_timeout'], reaction=p['reaction'], drive=self.drive,
                                 avoid=p['avoid'], avoid_angles=tuple(p['avoid_angles_deg']),
                                 avoid_clear=p['avoid_clear'], avoid_distance=p['avoid_distance'],
                                 avoid_half_width=p['avoid_half_width'], turn_rate=p['turn_rate'],
                                 settle_time=p['settle_time'], rotate_clearance=p['rotate_clearance'],
                                 escape_hop=p['escape_hop'], avoid_side=p['avoid_side'],
                                 stall_time=p['stall_time'], stall_travel=p['stall_travel'],
                                 front=p['front'], half_width=p['half_width'])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cmd_pub = self.create_publisher(Twist, p['cmd_topic'], 10)
        self.status_pub = self.create_publisher(String, 'radar/depth/approach_status', 10)
        self.create_subscription(PointCloud2, p['input_topic'], self.receive, 5)
        self.create_subscription(Bool, p['enable_topic'], self.receive_enable, 10)
        self.pending = []           # (capture time s, points in the cloud's frame, frame id)
        self.clouds = deque(maxlen=p['window_frames'])   # (capture time s, points in fixed_frame (N, 3))
        self.view = dict(gap=math.nan, frame_gaps=[], nearest=None, count=0, perception_age=math.inf,
                         odom_age=math.inf, pose=None, linear=0.0)
        self.last_state = None
        self.create_timer(1.0 / p['rate'], self.tick)
        self.create_timer(0.2, self.publish_status)
        self.create_timer(2.0, self.log_line)
        if self.drive and p['speed'] > 0.05:
            self.get_logger().warning('speed above 0.05 m/s: base_watchdog caps it at 0.05 m/s by default')
        self.get_logger().info(
            ('drive' if self.drive else 'MONITORING ONLY (no odometry frame)') +
            f': {p["speed"]:.2f} m/s straight, stop {p["stop_gap"]:.2f} m before the nearest obstacle '
            f'within +-{p["half_width"]:.2f} m, start only if clear beyond {p["start_gap"]:.2f} m, '
            f'at most {p["max_travel"]:.2f} m per run, ignoring returns within {p["min_depth"]:.2f} m of the '
            f'radar, obstacle confirmed by {p["confirm_frames"]} of the '
            f'last {p["window_frames"]} frames; obstacles {p["input_topic"]}, '
            f'commands {p["cmd_topic"]}, enable lease {p["enable_topic"]}')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def receive_enable(self, msg):
        self.approach.enable(self.now(), bool(msg.data))

    def receive(self, msg):
        try:
            points = cloud_xyz(msg).reshape(-1, 3)
        except ValueError as e:
            self.get_logger().error(f'cloud rejected: {e}', throttle_duration_sec=5.0)
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        # In the cloud's own frame (radar_link), a point's length is its distance from the radar.
        points = beyond(points[np.isfinite(points).all(axis=1)], self.p['min_depth'])
        self.pending.append((stamp, points, msg.header.frame_id))
        self.resolve()

    def resolve(self):
        """Move pending clouds into fixed_frame with the robot's pose at their capture time."""
        keep = []
        for stamp, points, frame in self.pending:
            if self.clouds and stamp <= self.clouds[-1][0]:
                continue
            try:
                tf = self.buffer.lookup_transform(self.p['fixed_frame'], frame,
                                                  Time(nanoseconds=int(stamp * 1e9)), Duration(seconds=0))
            except Exception as e:  # noqa: BLE001 -- tf2 raises several types; all mean "not yet"
                if self.now() - stamp <= self.p['perception_timeout']:
                    keep.append((stamp, points, frame))
                else:
                    self.get_logger().warning(f'cloud dropped, no pose at its capture time: {e}',
                                              throttle_duration_sec=5.0)
                continue
            self.clouds.append((stamp, to_base(points, *matrix(tf))))
        self.pending = keep

    def tick(self):
        now = self.now()
        if self.pending:
            self.resolve()
        v = self.view
        here = None
        v.update(gap=math.nan, frame_gaps=[], nearest=None, count=0, pose=None, odom_age=math.inf,
                 perception_age=now - self.clouds[-1][0] if self.clouds else math.inf)
        try:
            tf = self.buffer.lookup_transform(self.p['fixed_frame'], self.p['base_frame'], Time())
            rotation, translation = matrix(tf)
            stamp = Time.from_msg(tf.header.stamp).nanoseconds / 1e9
            v['pose'] = (float(translation[0]), float(translation[1]), math.atan2(rotation[1, 0], rotation[0, 0]))
            v['odom_age'] = now - stamp if stamp > 0 else 0.0     # stamp 0: a static transform
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'no robot pose in {self.p["fixed_frame"]}: {e}', throttle_duration_sec=5.0)
            rotation = None
        if rotation is not None and self.clouds:
            # Each kept frame at the robot's pose now. fixed -> base is the inverse of
            # base -> fixed: p_base = R^T (p_fixed - t). Newest frame last.
            here = [(points - translation) @ rotation for _, points in self.clouds]
            frames = [corridor_gap(h, self.p['front'], self.p['half_width'], self.p['min_points']) for h in here]
            v['frame_gaps'] = [f[0] for f in frames]
            v['gap'] = confirmed_gap(v['frame_gaps'], self.p['confirm_frames'])
            _, v['nearest'], v['count'] = frames[-1]
        planning = here if (self.p['avoid'] and here) else None      # every kept frame, at the pose now
        linear, angular = self.approach.step(now, v['gap'], v['perception_age'], v['odom_age'], v['pose'],
                                             points=np.concatenate(planning) if planning else None)
        v['linear'], v['angular'] = linear, angular
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(linear), float(angular)
        self.cmd_pub.publish(cmd)
        self.on_change()

    def on_change(self):
        a = self.approach
        if a.state != self.last_state:
            if a.state == DRIVING:
                s = a.summary
                self.get_logger().info(f'run {s["run"]}: DRIVING, corridor clear for {_m(s["start_gap"])}')
            elif a.state == STOPPED:
                s = a.summary
                self.get_logger().info(f'run {s["run"]}: STOPPED ({a.reason}) after {s["travel_at_stop"]:.3f} m, '
                                       f'{s["duration"]:.1f} s; gap {_m(s["gap_at_stop"])}')
                if 'plan' in s:
                    self.get_logger().info(f'run {s["run"]}: avoid summary: approach {s.get("approach")}, plan '
                                           f'{s["plan"]}, turned {s.get("turned_deg")} deg, check gap '
                                           f'{s.get("check_gap")}')
            elif a.state == TURNING:
                plan = a.summary.get('plan', {})
                self.get_logger().info(f'run {a.summary["run"]}: TURNING {plan.get("chosen_deg")} deg toward the '
                                       f'free side; candidates (deg, gap m): {plan.get("candidates")}')
            elif a.state == ESCAPING:
                self.get_logger().info(f'run {a.summary["run"]}: ESCAPING: turned {a.summary.get("turned_deg")} deg, '
                                       f'corridor clear for {_m(a.summary.get("check_gap"))}; driving '
                                       f'{self.p["avoid_distance"]:.2f} m in verified hops of {self.p["escape_hop"]:.2f} m')
            else:
                self.get_logger().info(f'{a.state.upper()}: {a.reason}')
            self.last_state = a.state
        while a.finished:
            s = a.finished.pop(0)
            if s['settled']:
                self.get_logger().info(f'run {s["run"]}: at rest, model gap {_m(s["settled_gap"])}, '
                                       f'travel {s["travel"]:.3f} m (overshoot {s["overshoot"]:.3f} m). '
                                       'Tape-measure the real gap (robot front to obstacle) now.')
            else:
                self.get_logger().warning(f'run {s["run"]}: no gap measured at rest (no fresh frame)')
            if self.p['run_log']:
                record = dict(s, settings={k: self.p[k] for k in (
                    'speed', 'stop_gap', 'start_gap', 'max_travel', 'half_width', 'front', 'min_points',
                    'confirm_frames', 'window_frames', 'min_depth', 'input_topic', 'stall_time')},
                    wall_time=time.strftime('%Y-%m-%dT%H:%M:%S'))
                try:
                    with open(self.p['run_log'], 'a') as f:
                        f.write(json.dumps(record) + '\n')
                except OSError as e:
                    self.get_logger().error(f'run log not written: {e}')

    def status(self):
        a, v = self.approach, self.view
        return dict(state=a.state, reason=a.reason, enabled=a.enabled(self.now()), drive=self.drive,
                    gap=_r(v['gap']), frame_gaps=[_r(g) for g in v['frame_gaps']], nearest=[round(c, 3) for c in v['nearest']] if v['nearest'] else None,
                    corridor_points=v['count'], perception_age=_r(v['perception_age']),
                    odom_age=_r(v['odom_age']), travel=round(a.travel(v['pose']), 4) if a.state in ACTIVE else None,
                    yaw_deg=round(math.degrees(v['pose'][2]), 1) if v['pose'] else None,
                    linear=v['linear'], angular=v.get('angular', 0.0), run=a.summary,
                    settings={k: self.p[k] for k in ('speed', 'stop_gap', 'start_gap', 'max_travel',
                                                     'half_width', 'front', 'fixed_frame', 'avoid',
                                                     'avoid_distance', 'avoid_clear', 'turn_rate',
                                                     'input_topic', 'min_depth')})

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self.status())))

    def log_line(self):
        v, a = self.view, self.approach
        near = f' at x {v["nearest"][0]:.2f} y {v["nearest"][1]:+.2f}' if v['nearest'] else ''
        self.get_logger().info(f'gap {_m(v["gap"])}{near} ({v["count"]} corridor pts), perception age '
                               f'{_s(v["perception_age"])}, odom age {_s(v["odom_age"])} | {a.state}: {a.reason}')

    def stop_output(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.02)


def _m(value):
    """Gap for the log: a number, inf or 'inf' (corridor clear), NaN or None (unknown)."""
    if value == 'inf' or value == math.inf:
        return 'clear'
    return 'unknown' if value is None or math.isnan(value) else f'{value:.2f} m'


def _s(value):
    return f'{value:.2f} s' if math.isfinite(value) else 'none'


def main():
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    try:
        node = DepthApproach()
    except ValueError as e:
        rclpy.logging.get_logger('depth_approach').fatal(str(e))
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        while rclpy.ok() and not requested.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        begin_cleanup()
        node.stop_output()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
