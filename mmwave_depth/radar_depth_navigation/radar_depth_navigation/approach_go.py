"""approach_go: hold the enable lease for one approach-and-stop run, from a terminal.

    ros2 run radar_depth_navigation approach_go

Waits for depth_approach to be ready, shows the run's settings and whether the base will really
move (base_watchdog's actuate), and asks for Enter. Then it publishes /radar/enable true at 20 Hz
while showing the gap and travel live. It releases the lease (publishes false, then nothing) when
- the run stops (obstacle, max_travel, stale input) or is refused,
- any key is pressed, or Ctrl+C,
- depth_approach's status stops arriving for 0.5 s.
After a stop it waits for the robot to come to rest and prints the run's summary.

    ros2 run radar_depth_navigation approach_go --start-at <unix time>

starts at that time instead of on Enter (within the next 180 s), for a run whose start the
operator was told in advance. Keys still stop the run if stdin is a terminal.

With actuate on, it refuses to start (at Enter, or at the start time) unless base_watchdog reports
the base hardware ready: the OpenCR's /sensor_state fresh, motor torque on and the battery 10-15 V.
With the robot's power off the OpenCR still answers over USB, but the wheels cannot turn
(2026-11-17: battery 0.05 V, torque off); it says so instead of holding a run that cannot move.
Releasing the lease stops both depth_approach and base_watchdog within 0.3 s; the robot's power
switch remains the emergency stop.
"""
import argparse
import json
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

STATUS_TIMEOUT = 0.5


class Go(Node):
    def __init__(self):
        super().__init__('approach_go')
        self.enable_pub = self.create_publisher(Bool, '/radar/enable', 10)
        self.status = self.watchdog = None
        self.status_at = self.watchdog_at = -1e9
        self.create_subscription(String, 'radar/depth/approach_status', self.on_status, 10)
        self.create_subscription(String, '/base/watchdog_status', self.on_watchdog, 10)
        self.sensor = None          # (battery V, torque on) from the OpenCR, if its driver runs
        try:
            from turtlebot3_msgs.msg import SensorState
            self.create_subscription(SensorState, '/sensor_state',
                                     lambda m: setattr(self, 'sensor', (float(m.battery), bool(m.torque))), 10)
        except ImportError:
            pass

    def on_status(self, msg):
        self.status, self.status_at = json.loads(msg.data), time.monotonic()

    def on_watchdog(self, msg):
        self.watchdog, self.watchdog_at = json.loads(msg.data), time.monotonic()

    def fresh(self):
        return self.status is not None and time.monotonic() - self.status_at <= STATUS_TIMEOUT

    def enable(self, value):
        self.enable_pub.publish(Bool(data=value))

    def base_problem(self):
        """None if base_watchdog reports the hardware ready (fresh sensor state, torque, battery)."""
        w = self.watchdog
        if w is None or time.monotonic() - self.watchdog_at > STATUS_TIMEOUT:
            return 'no base_watchdog status'
        age = w.get('hardware_age')
        if age is not None and 0 <= age <= 0.3:
            return None
        if self.sensor is None:
            return 'base hardware not ready (no /sensor_state from the OpenCR)'
        battery, torque = self.sensor
        return (f'base hardware not ready: OpenCR battery {battery:.2f} V (needs 10-15 V), motor torque '
                f'{"on" if torque else "off"}. Switch on the robot\'s power (or connect/charge the battery)')


class Keys:
    """Single key presses from the terminal, without waiting for Enter (if stdin is a terminal)."""

    def __init__(self):
        self.tty = sys.stdin.isatty()
        self.saved = termios.tcgetattr(sys.stdin) if self.tty else None

    def __enter__(self):
        if self.tty:
            tty.setcbreak(sys.stdin)     # Ctrl+C still raises SIGINT
        return self

    def __exit__(self, *_):
        if self.tty:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.saved)

    def pressed(self):
        if self.tty and select.select([sys.stdin], [], [], 0)[0]:
            return os.read(sys.stdin.fileno(), 32).decode(errors='replace')
        return None


def say(text):
    sys.stdout.write('\r\033[K' + text + '\n')
    sys.stdout.flush()


def live(text):
    sys.stdout.write('\r\033[K' + text)
    sys.stdout.flush()


def gap_text(value):
    """Gap as published: a number, 'inf' (corridor clear) or None (unknown)."""
    return 'clear' if value == 'inf' else 'unknown' if value is None else f'{value:.2f} m'


def main():
    ap = argparse.ArgumentParser(description='Hold the enable lease for one approach-and-stop run.')
    ap.add_argument('--start-at', type=float, help='unix time to start (within 180 s) instead of on Enter')
    args, _ = ap.parse_known_args()
    if args.start_at is not None and not 0 <= args.start_at - time.time() <= 180:
        raise SystemExit('--start-at must be within the next 180 s')
    from radar_navigation.lifecycle import begin_cleanup, initialize
    requested = initialize()
    node = Go()
    spin = lambda seconds: rclpy.spin_once(node, timeout_sec=seconds)
    code = 1
    try:
        with Keys() as keys:
            code = run(node, keys, spin, requested, args.start_at)
    finally:
        begin_cleanup()
        for _ in range(3):
            node.enable(False)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


def run(node, keys, spin, requested, start_at=None):
    deadline = time.monotonic() + 15
    live('waiting for depth_approach (radar/depth/approach_status) ...')
    while not requested.is_set() and time.monotonic() < deadline:
        spin(0.05)
        if node.fresh() and (node.status['state'] == 'monitoring' or (
                node.status['state'] == 'idle' and node.status['reason'] == 'waiting_for_enable')):
            break
    else:
        s = node.status
        say('not ready: ' + ('no status from depth_approach (is approach.launch.py running, same '
                             'ROS_DOMAIN_ID?)' if s is None or not node.fresh() else f'{s["state"]}: {s["reason"]}'))
        return 1
    if node.status['state'] == 'monitoring':
        say('depth_approach is monitoring only (base:=false): nothing to drive')
        return 1
    others = node.count_publishers('/radar/enable') - 1
    if others > 0:
        say(f'refusing: {others} other publisher(s) of /radar/enable are running; stop them first')
        return 1
    s, w = node.status, node.watchdog
    cfg = s['settings']
    if w is None:
        base = 'NO base_watchdog status: the base is not running, nothing will move'
    elif w.get('actuate'):
        base = '\033[1mACTUATE ON: the robot WILL move\033[0m'
    else:
        base = 'dry run (actuate:=false): wheels will not turn'
    say(f'base: {base}')
    say(f'run: straight ahead at {cfg["speed"]:.2f} m/s, stop {cfg["stop_gap"]:.2f} m before the nearest '
        f'obstacle within +-{cfg["half_width"]:.2f} m, at most {cfg["max_travel"]:.2f} m.')
    if cfg.get('avoid'):
        say(f'then avoid: settle, turn in place (<= {cfg.get("turn_rate", 0.2):.2f} rad/s) toward the free side, '
            f'check the corridor is clear for {cfg.get("avoid_clear", 1.0):.2f} m, drive {cfg.get("avoid_distance", 0.6):.2f} m.')
    say(f'now: gap {gap_text(s["gap"])}, perception age {s["perception_age"]} s, odom age {s["odom_age"]} s')
    actuated = w is not None and w.get('actuate')
    if actuated and node.base_problem():
        say(f'refusing: {node.base_problem()}')
        return 1
    if start_at is not None:
        say(f'starting at {time.strftime("%H:%M:%S", time.localtime(start_at))} (Ctrl+C aborts)')
        while not requested.is_set() and time.time() < start_at:
            spin(0.05)
        if requested.is_set():
            say('aborted')
            return 1
        s = node.status if node.fresh() else None
        if s is None or s['state'] != 'idle' or s['reason'] != 'waiting_for_enable':
            say('not ready at the start time: ' + (f'{s["state"]}: {s["reason"]}' if s else 'no status'))
            return 1
        if actuated and node.base_problem():
            say(f'not starting: {node.base_problem()}')
            return 1
    else:
        say('Press Enter to start (any key during the run stops it; Ctrl+C aborts).')
        while not requested.is_set():
            spin(0.05)
            key = keys.pressed() if keys.tty else sys.stdin.readline()
            if key is None:
                continue
            if key in ('\n', '\r'):
                if actuated and node.base_problem():
                    say(f'not starting: {node.base_problem()}')
                    return 1
                break
            say('aborted')
            return 1
        else:
            return 1

    # Hold the lease. depth_approach starts the run on this press; it needs the lease to have been
    # absent for 1 s before, which it was (this program has not published until now).
    started = False
    stop_note = None
    next_send = drawn = 0.0
    pressed_at = time.monotonic()
    redraw = 0.0 if sys.stdout.isatty() else 1.0     # in a log, one line per second
    while not requested.is_set():
        now = time.monotonic()
        if now >= next_send:
            node.enable(True)
            next_send = now + 0.05
        spin(0.01)
        if keys.pressed() is not None:
            stop_note = 'key pressed'
            break
        if not node.fresh():
            stop_note = 'depth_approach status lost'
            break
        s = node.status
        if s['state'] in ('driving', 'settling', 'turning', 'escaping'):     # a run in progress
            started = True
            if node.status_at <= drawn or now - drawn < redraw:
                continue
            drawn = node.status_at
            w = node.watchdog or {}
            heading = f'  heading {s["yaw_deg"]:+.0f} deg' if s.get('yaw_deg') is not None else ''
            (live if redraw == 0 else say)(f'{s["state"].upper():9s} gap {gap_text(s["gap"])}  travel {s["travel"] or 0:.3f} m'
                                           f'{heading}  cmd {s["linear"]:.2f} m/s {s.get("angular", 0.0):+.2f} rad/s  '
                                           f'base {w.get("reason", "?")}  (any key stops)')
        elif s['state'] in ('stopped', 'refused'):
            break
        elif not started and time.monotonic() > pressed_at + 3:
            stop_note = 'run did not start'
            break
    node.enable(False)
    if requested.is_set():
        stop_note = 'Ctrl+C'
    s = node.status or {}
    if stop_note:
        say(f'released the enable ({stop_note}); the robot stops')
    if s.get('state') == 'refused':
        say(f'REFUSED: {s["reason"]}')
        return 1
    # Wait for depth_approach to report the stop and, unless Ctrl+C, for the robot to come to rest
    # and the model to measure the gap once more (depth_approach logs that either way).
    deadline = time.monotonic() + (1 if requested.is_set() else 5)
    while time.monotonic() < deadline:
        spin(0.05)
        run = (node.status or {}).get('run') or {}
        if 'settled' in run or (requested.is_set() and run.get('state') == 'stopped'):
            break
    run = (node.status or {}).get('run') or {}
    if started and run.get('state') == 'stopped':
        say(f'STOPPED: {run.get("reason", stop_note)} after {run.get("travel_at_stop", 0):.3f} m in '
            f'{run.get("duration", 0):.1f} s; gap at the stop decision {gap_text(run.get("gap_at_stop"))}')
        if run.get('plan'):
            say(f'avoid: approach stop {run.get("approach")}; turn {run["plan"].get("chosen_deg")} deg chosen, '
                f'{run.get("turned_deg")} deg turned; corridor after the turn {gap_text(run.get("check_gap"))}')
        if 'settled_gap' in run:
            say(f'at rest: gap {gap_text(run["settled_gap"])}, travel {run["travel"]:.3f} m '
                f'(overshoot {run["overshoot"]:.3f} m). Tape-measure robot front -> obstacle now.')
    return 0


if __name__ == '__main__':
    main()
