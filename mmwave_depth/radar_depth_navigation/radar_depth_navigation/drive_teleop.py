"""drive_teleop: hold-to-drive keyboard teleop for radar_navigation's guarded base (base_watchdog).

The watchdog drives the wheels only while one node sends /radar/cmd_vel_safe (Twist, radar-facing:
+x towards the radar's view, the robot's forward since 2026-11-16) at least every 0.25 s and holds
/radar/enable true, refreshed within 0.3 s; it accepts no reversing (linear < 0) and caps speed at
its max_speed / max_turn (0.05 m/s, 0.2 rad/s by default). This node is that one publisher:

  hold W or Up       forward
  hold A / D         turn left / right in place      (also Left / Right arrows)
  hold Q / E         forward while turning left / right
  Space or S         stop now;  release any key: stop within --hold seconds (0.6 s default)
  Ctrl+C             stop and quit

A key counts as held while the terminal's key repeat keeps sending it, so the first repeat delay
(about 0.5 s on most keyboards) must fit inside --hold. It publishes at 20 Hz: the command and enable
true while a key is held, zero and enable false otherwise. It refuses to start while another node
publishes either topic, and, with the base actuated, while the base reports its power off.
It shows the watchdog's state, whether its commands reach the base (the watchdog's command and
enable ages: useful on a dry base, whose wheels never turn), the battery, and the odometry pose with
the distance back to the start.

Runs in the system Python.
"""
import argparse
import json
import math
import os
import select
import sys
import termios
import time
import tty

# key -> (forward share of --speed, turn share of --turn); left turns are positive
KEYS = {'w': (1.0, 0.0), 'a': (0.0, 1.0), 'd': (0.0, -1.0), 'q': (1.0, 0.5), 'e': (1.0, -0.5),
        'UP': (1.0, 0.0), 'LEFT': (0.0, 1.0), 'RIGHT': (0.0, -1.0)}
STOP_KEYS = (' ', 's')
ARROWS = {'\x1b[A': 'UP', '\x1b[D': 'LEFT', '\x1b[C': 'RIGHT', '\x1bOA': 'UP', '\x1bOD': 'LEFT', '\x1bOC': 'RIGHT'}
NAMES = {'w': 'forward', 'UP': 'forward', 'a': 'turn left', 'LEFT': 'turn left', 'd': 'turn right',
         'RIGHT': 'turn right', 'q': 'forward + left', 'e': 'forward + right'}


def parse_keys(text):
    """Terminal input -> list of key names (letters lower-cased; arrows as UP/LEFT/RIGHT)."""
    keys, i = [], 0
    while i < len(text):
        for seq, name in ARROWS.items():
            if text.startswith(seq, i):
                keys.append(name)
                i += len(seq)
                break
        else:
            keys.append(text[i].lower())
            i += 1
    return keys


class Hold:
    """Which motion key is held, from key events and the time since the last one."""

    def __init__(self, hold_s=0.6, speed=0.05, turn=0.2):
        if not (0 < hold_s <= 1.5 and 0 < speed <= 0.20 and 0 < turn <= 0.35):
            raise ValueError('hold 0-1.5 s, speed 0-0.20 m/s, turn 0-0.35 rad/s (the base caps)')
        self.hold_s, self.speed, self.turn = hold_s, speed, turn
        self.key, self.at = None, -math.inf

    def press(self, key, now):
        if key in STOP_KEYS:
            self.key, self.at = None, -math.inf
        elif key in KEYS:
            self.key, self.at = key, now

    def command(self, now):
        """(linear m/s, angular rad/s, active)."""
        if self.key is None or now - self.at > self.hold_s:
            return 0.0, 0.0, False
        forward, turn = KEYS[self.key]
        return forward * self.speed, turn * self.turn, True


def watchdog_caps(node, timeout=3.0):
    """(max_speed, max_turn) from the running base_watchdog's parameters, or None."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    client = node.create_client(GetParameters, '/base_watchdog/get_parameters')
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(GetParameters.Request(names=['max_speed', 'max_turn']))
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    values = future.result().values if future.result() else []
    if len(values) != 2 or not all(v.double_value > 0 for v in values):
        return None
    return values[0].double_value, values[1].double_value


def main():
    ap = argparse.ArgumentParser(description='Hold-to-drive keyboard teleop for the guarded base.')
    ap.add_argument('--speed', type=float, default=None,
                    help="m/s forward; default: the base watchdog's max_speed (0.05, or loop.launch.py's max_speed)")
    ap.add_argument('--turn', type=float, default=None,
                    help="rad/s turning; default: the base watchdog's max_turn (0.2, or loop.launch.py's max_turn)")
    ap.add_argument('--hold', type=float, default=0.6, help='s a key stays held after its last repeat (default 0.6)')
    args, ros_args = ap.parse_known_args()

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import Bool, String
    from turtlebot3_msgs.msg import SensorState

    rclpy.init(args=['drive_teleop', *ros_args])
    node = Node('drive_teleop')
    cmd_pub = node.create_publisher(Twist, '/radar/cmd_vel_safe', 1)
    enable_pub = node.create_publisher(Bool, '/radar/enable', 1)
    state = dict(watchdog=None, watchdog_at=-math.inf, odom=None, start=None, battery=None, torque=None)

    def on_watchdog(msg):
        state['watchdog'], state['watchdog_at'] = json.loads(msg.data), time.monotonic()

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        state['odom'] = pose
        if state['start'] is None:
            state['start'] = pose

    def on_sensor(msg):
        state['battery'], state['torque'] = msg.battery, msg.torque

    node.create_subscription(String, '/base/watchdog_status', on_watchdog, 10)
    node.create_subscription(Odometry, '/odom', on_odom, 10)
    node.create_subscription(SensorState, '/sensor_state', on_sensor, 10)

    def say(text):
        sys.stdout.write('\r\x1b[K' + text + '\n')
        sys.stdout.flush()

    def send(linear, angular, enable):
        t = Twist()
        t.linear.x, t.angular.z = float(linear), float(angular)
        cmd_pub.publish(t)
        enable_pub.publish(Bool(data=bool(enable)))

    try:
        # pre-flight: the base must be up, we must be the only commander, and powered when actuated
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and (state['watchdog'] is None or state['odom'] is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        if state['watchdog'] is None:
            say('refusing: no /base/watchdog_status: start the base first (loop.launch.py or base.launch.py)')
            return 1
        others = [t for t in ('/radar/cmd_vel_safe', '/radar/enable') if node.count_publishers(t) > 1]
        if others:
            say(f'refusing: another node publishes {" and ".join(others)} (depth_approach or approach_go?); stop it first')
            return 1
        # drive at the watchdog's own caps unless told otherwise: it clips anything faster anyway
        caps = watchdog_caps(node)
        speed = args.speed if args.speed is not None else (caps[0] if caps else 0.05)
        turn = args.turn if args.turn is not None else (caps[1] if caps else 0.2)
        if caps and (speed > caps[0] + 1e-9 or turn > caps[1] + 1e-9):
            say(f'note: the base caps at {caps[0]:.2f} m/s and {math.degrees(caps[1]):.0f} deg/s; faster commands are clipped')
            speed, turn = min(speed, caps[0]), min(turn, caps[1])
        hold = Hold(args.hold, speed, turn)
        actuated = bool(state['watchdog'].get('actuate'))
        end = time.monotonic() + 2.0
        while time.monotonic() < end and state['battery'] is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        powered = state['torque'] and state['battery'] is not None and 10 <= state['battery'] <= 15
        if actuated and not powered:
            b = 'unknown' if state['battery'] is None else f'{state["battery"]:.2f} V'
            say(f'refusing: the base is not ready (battery {b}, torque {"on" if state["torque"] else "off"}): '
                "switch on the robot's power")
            return 1
        say('base ACTUATED: the robot WILL move while you hold a key' if actuated else
            'base dry (actuate:=false): wheels will not turn')
        say(f'hold W/Up forward, A/D (Left/Right) turn, Q/E forward + turn; Space/S stop; Ctrl+C quit. '
            f'{speed:.2f} m/s, {math.degrees(turn):.0f} deg/s, hold {args.hold:.1f} s')
    except KeyboardInterrupt:
        return 0

    saved = termios.tcgetattr(sys.stdin) if sys.stdin.isatty() else None
    if saved:
        tty.setcbreak(sys.stdin)                 # keys arrive one by one; Ctrl+C still raises SIGINT
    period, next_send, next_line = 0.05, time.monotonic(), 0.0
    try:
        while rclpy.ok():
            now = time.monotonic()
            if select.select([sys.stdin], [], [], 0.0)[0]:
                for key in parse_keys(os.read(sys.stdin.fileno(), 64).decode(errors='ignore')):
                    hold.press(key, now)
            if now >= next_send:
                linear, angular, active = hold.command(now)
                send(linear, angular, active)
                next_send = now + period
            if now >= next_line:
                next_line = now + 0.25
                w = state['watchdog'] or {}
                fresh = now - state['watchdog_at'] < 1.0
                motion = NAMES.get(hold.key, 'stopped') if hold.command(now)[2] else 'stopped'
                odom, start = state['odom'], state['start']
                pose = (f'odom x {odom[0]:+.2f} y {odom[1]:+.2f} m, heading {math.degrees(odom[2]):+.0f} deg; '
                        f'{math.hypot(odom[0] - start[0], odom[1] - start[1]):.2f} m from the start'
                        if odom and start else 'no odometry')
                base = f'base {w.get("reason", "?")}' if fresh else 'base: NO STATUS'
                c, e = w.get('command_age'), w.get('enable_age')
                link = ('commands reaching base' if fresh and c is not None and e is not None and c < 0.25 and e < 0.3
                        else 'no commands at base')
                battery = f'{state["battery"]:.1f} V' if state['battery'] is not None else '? V'
                sys.stdout.write(f'\r\x1b[K{motion:<14} | {base:<24} | {link:<22} | {battery} | {pose}')
                sys.stdout.flush()
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            send(0.0, 0.0, False)
            time.sleep(0.02)
        if saved:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        say('stopped')
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
