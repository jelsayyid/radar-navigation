"""Direction check: drive the current "forward" a short, bounded distance and record which way it went.

Supervised floor test, for after the radar mount moved. Needs radar_navigation's base running with
actuation (ros2 launch radar_navigation base.launch.py actuate:=true) and nothing else commanding it.

    python3 tests/direction_check.py --floor-confirmed --start-at <unix time> --output <new dir>

At --start-at it publishes /radar/enable true and /radar/cmd_vel_safe linear.x = +speed (the
"forward" of the current convention) at 20 Hz until odometry says it covered --distance, or for
--timeout s at most, then zero and enable false. base_watchdog converts that command to the native
TurtleBot command (base_coordinates.native_command). Records the converted /odom and the native
/base/native_odom before and after, the native command the watchdog sent, and its states, so the
result says which way the robot moved in native TurtleBot axes (+x = the stock TurtleBot's front).
Ctrl+C or SIGTERM stops at once (zero + enable false). The power switch is the emergency stop.

With --wheels-lifted-confirmed (robot on a stand, wheels clear of the ground) the limits are 15 s and
1.0 m of odometry instead, to spin the wheels long enough to watch the radar while they turn.
With --straight-confirmed --clear-ahead M (floor, the operator has tape-measured M metres of free
floor ahead) it drives up to min(1.0, M - 0.6) m: a bounded straight drive with no perception at
all, used to record a sensor while moving (e.g. the radar's own point cloud vs the learned depth).
"""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return dict(x=p.x, y=p.y, yaw=2 * math.atan2(q.z, q.w), frame=msg.header.frame_id,
                child=msg.child_frame_id)


class Check(Node):
    def __init__(self):
        super().__init__('direction_check')
        self.cmd = self.create_publisher(Twist, '/radar/cmd_vel_safe', 10)
        self.enable = self.create_publisher(Bool, '/radar/enable', 10)
        self.odom = self.native = self.status = None
        self.odom_at = self.status_at = -1e9
        self.native_cmds, self.reasons = [], []
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/base/native_odom', self.on_native, 10)
        self.create_subscription(String, '/base/watchdog_status', self.on_status, 10)
        self.create_subscription(Twist, '/base/driver_cmd_vel', self.on_driver, 10)

    def on_odom(self, msg):
        self.odom, self.odom_at = pose(msg), time.monotonic()

    def on_native(self, msg):
        self.native = pose(msg)

    def on_status(self, msg):
        self.status, self.status_at = json.loads(msg.data), time.monotonic()
        if not self.reasons or self.reasons[-1][1] != self.status.get('reason'):
            self.reasons.append((round(time.time(), 3), self.status.get('reason')))

    def on_driver(self, msg):
        self.native_cmds.append((round(time.time(), 3), msg.linear.x, msg.angular.z))

    def send(self, linear, enable):
        t = Twist()
        t.linear.x = float(linear)
        self.cmd.publish(t)
        self.enable.publish(Bool(data=enable))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--floor-confirmed', action='store_true', help='operator watching, area clear both ways')
    ap.add_argument('--wheels-lifted-confirmed', action='store_true',
                    help='robot on a stand, wheels clear of the ground: allows up to 15 s and 1.0 m')
    ap.add_argument('--straight-confirmed', action='store_true',
                    help='floor straight drive; needs --clear-ahead: at most min(1.0, clear-ahead - 0.6) m')
    ap.add_argument('--clear-ahead', type=float, default=0.0, help='m of free floor ahead, tape-measured')
    ap.add_argument('--start-at', type=float, required=True, help='unix time to start, within 180 s')
    ap.add_argument('--output', type=Path, required=True, help='new directory for the JSON record')
    ap.add_argument('--distance', type=float, default=0.10, help='m by odometry (max 0.15)')
    ap.add_argument('--speed', type=float, default=0.05, help='m/s (max 0.05)')
    ap.add_argument('--timeout', type=float, default=4.0, help='s of commanded motion at most (max 4)')
    args = ap.parse_args()
    if args.floor_confirmed + args.wheels_lifted_confirmed + args.straight_confirmed != 1:
        raise SystemExit('pass exactly one of --floor-confirmed (operator watching, area clear both ways), '
                         '--wheels-lifted-confirmed (robot on a stand) or --straight-confirmed --clear-ahead M')
    if args.wheels_lifted_confirmed:
        max_distance, max_timeout = 1.0, 15.0
    elif args.straight_confirmed:
        max_distance = min(1.0, args.clear_ahead - 0.6)
        if max_distance <= 0:
            raise SystemExit('--straight-confirmed needs --clear-ahead of more than 0.6 m')
        max_timeout = max_distance / 0.04 + 5.0      # odometry decides; this only bounds a stall
    else:
        max_distance, max_timeout = 0.15, 4.0
    if not (0 < args.distance <= max_distance and 0 < args.speed <= 0.05 and 0 < args.timeout <= max_timeout):
        raise SystemExit(f'limits: distance <= {max_distance} m, speed <= 0.05 m/s, timeout <= {max_timeout} s')
    if not 0 <= args.start_at - time.time() <= 180:
        raise SystemExit('--start-at must be within the next 180 s')
    args.output.mkdir(parents=True, exist_ok=False)

    stop = {'flag': False}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.update(flag=True))
    rclpy.init(args=sys.argv[:1])
    node = Check()
    spin = lambda s: rclpy.spin_once(node, timeout_sec=s)
    record = dict(args={k: str(v) for k, v in vars(args).items()}, events=[])
    event = lambda what, **kw: (record['events'].append(dict(t=round(time.time(), 3), what=what, **kw)),
                                print(f'{time.strftime("%H:%M:%S")} {what} {kw if kw else ""}', flush=True))
    cause = None
    try:
        # Before the start: zero, no enable; check the graph and the base.
        while time.time() < args.start_at and not stop['flag']:
            node.send(0.0, False)
            spin(0.05)
        if stop['flag']:
            cause = 'interrupted before the start'
        others = {t: node.count_publishers(t) - 1 for t in ('/radar/cmd_vel_safe', '/radar/enable')}
        now = time.monotonic()
        if cause is None and any(others.values()):
            cause = f'other command sources running: {others}'
        elif cause is None and (node.status is None or now - node.status_at > 0.5):
            cause = 'no fresh /base/watchdog_status: is base.launch.py running?'
        elif cause is None and not node.status.get('actuate'):
            cause = 'base_watchdog is dry (actuate:=false): nothing would move'
        elif cause is None and (node.odom is None or now - node.odom_at > 0.3 or node.native is None):
            cause = 'no fresh /odom or /base/native_odom'
        record['before'] = dict(odom=node.odom, native=node.native, watchdog=node.status)
        if cause is None:
            event('start', odom=node.odom, native=node.native)
            start, began = node.odom, time.monotonic()
            travel = 0.0
            while not stop['flag']:
                node.send(args.speed, True)
                spin(0.05)
                travel = math.hypot(node.odom['x'] - start['x'], node.odom['y'] - start['y'])
                if travel >= args.distance:
                    cause = f'distance reached ({travel:.3f} m)'
                    break
                if time.monotonic() - began >= args.timeout:
                    cause = f'timeout {args.timeout} s ({travel:.3f} m)'
                    break
            else:
                cause = f'interrupted ({travel:.3f} m)'
        event('stop', cause=cause)
    finally:
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            node.send(0.0, False)
            spin(0.05)
        settle = time.monotonic() + 1.5
        while time.monotonic() < settle:
            spin(0.05)
        record.update(cause=cause, after=dict(odom=node.odom, native=node.native, watchdog=node.status),
                      watchdog_reasons=node.reasons,
                      native_commands_nonzero=[c for c in node.native_cmds if c[1] or c[2]])
        b, a = record.get('before') or {}, record['after']
        if b.get('native') and a.get('native') and b.get('odom') and a.get('odom'):
            d = lambda k: dict(dx=round(a[k]['x'] - b[k]['x'], 4), dy=round(a[k]['y'] - b[k]['y'], 4),
                               dyaw_deg=round(math.degrees(a[k]['yaw'] - b[k]['yaw']), 2))
            record['moved'] = dict(converted_odom=d('odom'), native_odom=d('native'))
            # In native axes: the stock TurtleBot's front is native +x of its starting heading.
            yaw0 = b['native']['yaw']
            n = record['moved']['native_odom']
            forward = n['dx'] * math.cos(yaw0) + n['dy'] * math.sin(yaw0)
            record['moved']['native_forward_m'] = round(forward, 4)
        (args.output / 'direction_check.json').write_text(json.dumps(record, indent=2) + '\n')
        node.destroy_node()
        rclpy.try_shutdown()
    moved = record.get('moved')
    if moved:
        f = moved['native_forward_m']
        print(f'moved {f:+.3f} m along the TurtleBot\'s own forward axis '
              f'({"toward its stock FRONT" if f > 0.01 else "toward its stock REAR (caster end)" if f < -0.01 else "no clear motion"}); '
              f'converted /odom says {moved["converted_odom"]["dx"]:+.3f} m. Record: {args.output}/direction_check.json')
    sys.exit(0 if cause and cause.startswith('distance reached') else 1)


if __name__ == '__main__':
    main()
