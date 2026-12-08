"""Approach and stop: corridor geometry, the run state machine, and a closed-loop simulation. No ROS."""
import math
import unittest

import numpy as np

from radar_depth_navigation.approach import (DRIVING, IDLE, MONITORING, REFUSED, STOPPED, Approach,
                                             beyond, confirmed_gap, corridor_gap)

FRONT, HALF = 0.20, 0.26
FRESH = dict(perception_age=0.35, odom_age=0.05)


class CorridorTests(unittest.TestCase):
    def test_nearest_point_in_the_corridor(self):
        points = [[1.5, 0.0, 0.3], [1.0, 0.5, 0.3], [1.2, -0.25, 0.3], [0.1, 0.0, 0.3], [np.nan, 0, 0]]
        gap, nearest, count = corridor_gap(points, FRONT, HALF)
        self.assertAlmostEqual(gap, 1.0)                # (1.2, -0.25): inside; (1.0, 0.5) is beside it
        self.assertEqual(nearest, (1.2, -0.25))
        self.assertEqual(count, 2)                      # behind the front and NaN do not count

    def test_clear_corridor_and_min_points(self):
        self.assertEqual(corridor_gap([], FRONT, HALF), (math.inf, None, 0))
        self.assertEqual(corridor_gap(np.zeros((0, 3)), FRONT, HALF), (math.inf, None, 0))
        self.assertEqual(corridor_gap([[2.0, 0.0]], FRONT, HALF, min_points=2), (math.inf, None, 1))
        self.assertAlmostEqual(corridor_gap([[2.0, 0.0], [2.1, 0.0]], FRONT, HALF, min_points=2)[0], 1.8)


class NearFieldTests(unittest.TestCase):
    def test_returns_within_min_depth_of_the_radar_are_dropped(self):
        pts = np.array([[0.26, 0.0, 0.0], [0.30, 0.30, 0.0], [0.43, 0.0, -0.05], [0.61, 0.0, 0.0], [0.0, 0.5, 0.2]])
        kept = beyond(pts, 0.45)
        np.testing.assert_allclose(kept, pts[[3, 4]])       # 0.26, 0.424 and 0.433 m dropped; 0.61, 0.539 m kept
        self.assertEqual(beyond(np.zeros((0, 3)), 0.45).shape, (0, 3))


class ConfirmTests(unittest.TestCase):
    def test_a_single_frame_burst_is_ignored_two_frames_confirm(self):
        self.assertEqual(confirmed_gap([1.0, 0.15, 1.0]), 1.0)          # one frame's burst
        self.assertEqual(confirmed_gap([0.6, 0.55, 1.0]), 0.6)          # two frames agree within 0.6
        self.assertEqual(confirmed_gap([math.inf, 0.4, math.inf]), math.inf)
        self.assertEqual(confirmed_gap([0.5, math.inf, 0.45]), 0.5)     # a missed frame is tolerated
        self.assertEqual(confirmed_gap([0.7, 0.3, 0.9], confirm=1), 0.3)
        self.assertTrue(math.isnan(confirmed_gap([0.5])))               # not enough frames yet
        self.assertTrue(math.isnan(confirmed_gap([math.nan, 0.5])))


class Runner:
    """Drives an Approach tick by tick at 20 Hz with an operator holding the lease."""

    def __init__(self, **settings):
        self.a = Approach(**settings)
        self.t = 0.0

    def tick(self, gap=3.0, hold=True, pose=(0.0, 0.0), **ages):
        self.t += 0.05
        if hold:
            self.a.enable(self.t, True)
        a = dict(FRESH, **ages)
        return self.a.step(self.t, gap, a['perception_age'], a['odom_age'], pose)

    def idle(self, seconds=1.5, **kw):
        # no presses; the lease expires 0.3 s after the last one, and rearm counts from there
        for _ in range(int(seconds / 0.05)):
            self.tick(hold=False, **kw)


class StateTests(unittest.TestCase):
    def test_press_drives_then_stops_for_the_obstacle_and_latches(self):
        r = Runner()
        r.idle()
        self.assertEqual(r.tick(gap=1.5), (0.05, 0.0))
        self.assertEqual(r.a.state, DRIVING)
        self.assertEqual(r.tick(gap=0.52), (0.05, 0.0))
        # stop when the gap left after the reaction distance (0.05 m/s * 0.25 s) reaches stop_gap
        self.assertEqual(r.tick(gap=0.51), (0.0, 0.0))
        self.assertEqual((r.a.state, r.a.reason), (STOPPED, 'obstacle'))
        # holding the lease never restarts it, even if the obstacle disappears
        for _ in range(60):
            self.assertEqual(r.tick(gap=3.0), (0.0, 0.0))
        self.assertEqual(r.a.state, STOPPED)
        r.idle(0.9)
        self.assertEqual(r.a.state, STOPPED)          # lease expired 0.6 s ago: less than rearm
        r.idle(0.5)
        self.assertEqual(r.a.state, IDLE)
        r.tick(gap=3.0)
        self.assertEqual((r.a.state, r.a.runs), (DRIVING, 2))

    def test_lease_held_from_startup_or_a_short_gap_is_not_a_press(self):
        r = Runner()
        for _ in range(40):
            self.assertEqual(r.tick(), (0.0, 0.0))
        self.assertEqual(r.a.state, IDLE)
        self.assertIn('release', r.a.reason)
        r.idle(1.2)                                     # lease expired 0.9 s < rearm 1.0 s
        r.tick()
        self.assertEqual(r.a.state, IDLE)
        r.idle(1.4)
        r.tick()
        self.assertEqual(r.a.state, DRIVING)

    def test_refused_starts_are_latched(self):
        cases = [(dict(gap=0.7), 'obstacle_within_start_gap'), (dict(perception_age=1.5), 'stale_perception'),
                 (dict(odom_age=0.5), 'stale_odometry'), (dict(gap=math.nan), 'no_obstacle_estimate'),
                 (dict(pose=None), 'stale_odometry')]
        for kw, reason in cases:
            r = Runner()
            r.idle(**kw)
            self.assertEqual(r.tick(**kw), (0.0, 0.0))
            self.assertEqual(r.a.state, REFUSED, kw)
            self.assertTrue(r.a.reason.startswith(reason), (kw, r.a.reason))
            for _ in range(20):                          # conditions recover: still refused
                self.assertEqual(r.tick(), (0.0, 0.0))
            self.assertEqual(r.a.state, REFUSED)

    def test_every_stop_reason(self):
        cases = [(dict(gap=0.4), 'obstacle'), (dict(perception_age=0.81), 'stale_perception'),
                 (dict(odom_age=0.31), 'stale_odometry'), (dict(gap=math.nan), 'no_obstacle_estimate'),
                 (dict(pose=(1.0, 0.0)), 'max_travel'), (dict(hold=False), 'enable_released')]
        for kw, reason in cases:
            r = Runner()
            r.idle()
            r.tick()
            self.assertEqual(r.a.state, DRIVING)
            outputs = [r.tick(**kw) for _ in range(7)]  # the lease lapses 0.3 s after the last press
            self.assertEqual(outputs[-1], (0.0, 0.0), kw)
            self.assertEqual((r.a.state, r.a.reason), (STOPPED, reason))

    def test_a_base_that_does_not_move_ends_the_run(self):
        # motor power off (2026-11-17): commands go out, odometry stays put. The run must end
        # rather than wait, or the robot lurches off whenever the power comes on.
        r = Runner()
        r.idle()
        r.tick()
        for _ in range(58):                              # 2.9 s of commanding motion, no progress
            self.assertEqual(r.tick(), (0.05, 0.0))
        r.tick(), r.tick()                               # 3.0 s (+ float rounding): the stall ends it
        self.assertEqual(r.tick(), (0.0, 0.0))
        self.assertEqual((r.a.state, r.a.reason), (STOPPED, 'base_not_moving'))
        for _ in range(40):                              # and it stays stopped, even if the base moves now
            self.assertEqual(r.tick(pose=(0.2, 0.0)), (0.0, 0.0))

    def test_a_moving_base_is_not_a_stall_but_a_later_stall_is(self):
        r = Runner(max_travel=2.0)
        r.idle()
        r.tick()
        x = 0.0
        for _ in range(200):                             # 10 s at 0.05 m/s: never a stall
            x += 0.0025
            self.assertEqual(r.tick(pose=(x, 0.0)), (0.05, 0.0))
        for k in range(60):                              # the wheels stop (battery cut): 3 s later it ends
            out = r.tick(pose=(x, 0.0))
        self.assertEqual(out, (0.0, 0.0))
        self.assertEqual((r.a.state, r.a.reason), (STOPPED, 'base_not_moving'))
        self.assertAlmostEqual(r.a.summary['travel_at_stop'], x, places=4)

    def test_travel_is_counted_from_the_start_pose(self):
        r = Runner(max_travel=0.5)
        r.idle(pose=(2.0, 1.0))
        r.tick(pose=(2.0, 1.0))
        self.assertEqual(r.tick(pose=(2.2, 1.3))[0], 0.05)   # 0.36 m from the start
        self.assertEqual(r.tick(pose=(2.3, 1.45))[0], 0.0)   # 0.54 m
        self.assertEqual((r.a.state, r.a.reason), (STOPPED, 'max_travel'))

    def test_monitoring_never_drives(self):
        r = Runner(drive=False)
        r.idle()
        for _ in range(20):
            self.assertEqual(r.tick(), (0.0, 0.0))
        self.assertEqual(r.a.state, MONITORING)

    def test_settled_gap_uses_frames_captured_at_rest(self):
        r = Runner()
        r.idle()
        r.tick()
        r.tick(gap=0.5)
        self.assertEqual(r.a.state, STOPPED)
        stopped = r.a.summary['stopped']
        # frames captured before the stop (age large) are ignored; after it, they count
        for i in range(60):
            capture_age = 0.35 if r.t - 0.35 >= stopped + 0.5 else r.t - stopped + 1.0
            r.tick(gap=0.62, pose=(0.4, 0.0), perception_age=min(capture_age, 0.79))
        s = r.a.summary
        self.assertEqual(s['reason'], 'obstacle')
        self.assertAlmostEqual(s['settled_gap'], 0.62)
        self.assertAlmostEqual(s['overshoot'], 0.4)

    def test_rest_measurement_finishes_after_the_release_and_is_reported_once(self):
        r = Runner()
        r.idle()
        r.tick()
        r.tick(gap=0.5)
        stopped = r.a.summary['stopped']
        for _ in range(80):                             # operator releases at once; 4 s
            at_rest = r.t + 0.05 - 0.35 >= stopped + 0.5
            r.tick(gap=0.6, hold=False, perception_age=0.35 if at_rest else 0.79, pose=(0.3, 0.0))
        self.assertEqual(r.a.state, IDLE)
        self.assertEqual(len(r.a.finished), 1)
        done = r.a.finished[0]
        self.assertTrue(done['settled'])
        self.assertAlmostEqual(done['settled_gap'], 0.6)
        self.assertEqual(r.a.summary['settled'], True)

    def test_no_frame_at_rest_or_a_quick_new_run_finish_unsettled(self):
        r = Runner()
        r.idle()
        r.tick()
        r.tick(perception_age=0.9)                      # stopped: stale perception
        r.idle(5.0, perception_age=5.0)
        self.assertEqual([f['settled'] for f in r.a.finished], [False])
        r = Runner(rearm=0.2)
        r.idle()
        r.tick()
        r.tick(gap=0.5)
        r.idle(0.6)                                     # released; re-pressed before the window ends
        r.tick(gap=3.0)
        self.assertEqual((r.a.state, r.a.runs), (DRIVING, 2))
        self.assertEqual([(f['run'], f['settled']) for f in r.a.finished], [(1, False)])

    def test_settings_are_checked(self):
        for bad in (dict(speed=0.2), dict(speed=0), dict(start_gap=0.3), dict(max_travel=math.inf)):
            with self.assertRaises(ValueError, msg=bad):
                Approach(**bad)


def simulate(box, detect=True, speed=0.05, stop_gap=0.50, max_travel=1.0, seed=0, confirm=2,
             burst_every=None, burst_after=2.0):
    """Closed loop with the measured timing of the learned-depth chain on the Jetson.

    The robot starts with its front 0.20 m ahead of base_footprint at x = 0 and a box face at
    x = box. Depth frames are captured every 0.2215 s (4.5 Hz) and reach the controller 0.30 s
    later; each reports the radar-to-box distance (radar 0.15 m ahead of base_footprint) in
    0.1729 m depth bins (bin centres). The node moves each frame by the odometry since its capture
    (exact here). The wheels follow the command 0.2 s late (measured explicit-zero stop 0.21 s).
    The controller acts on the gap `confirm` of the last 3 frames agree on. burst_every=k makes every
    k-th frame captured after burst_after s (after the start at 1.2 s) a burst of false returns
    0.26 m from the radar, as the model produced while the robot moved on 2026-11-16. Returns (final front-to-box gap, summary).
    """
    rng = np.random.default_rng(seed)
    a = Approach(speed=speed, stop_gap=stop_gap, max_travel=max_travel)
    dt, latency, period, delay, bin_m = 0.05, 0.30, 0.2215, 0.20, 0.1729
    x, t, history, commands = 0.0, 0.0, [], []
    next_capture, frames, recent, captured_n = rng.uniform(0, period), [], [], 0
    while t < 60:
        t += dt
        history.append((t, x))
        if t >= next_capture:                                   # radar captures
            d = box - (x + 0.15)
            measured = (math.floor(d / bin_m) + 0.5) * bin_m
            captured_n += 1
            burst = burst_every and t > burst_after and captured_n % burst_every == 0
            frames.append((t, x, 0.15 + 0.259 if burst else 0.15 + measured if detect else math.inf))
            next_capture += period
        while frames and frames[0][0] + latency <= t:           # frame reaches the controller
            recent = (recent + [frames.pop(0)])[-3:]
        enable_time = t if t > 1.2 else -math.inf
        a.enable(t, enable_time == t)
        if not recent:
            gap, age = math.nan, math.inf
        else:                                                    # each frame: odom, back to the robot now
            gap = confirmed_gap([ahead + x_then - x - 0.20 for _, x_then, ahead in recent], confirm)
            age = t - recent[-1][0]
        linear, _ = a.step(t, gap, age, 0.02, (x, 0.0))
        commands.append((t, linear))
        # wheels follow the command issued `delay` ago
        applied = next((v for c, v in reversed(commands) if c <= t - delay), 0.0)
        x += applied * dt
        if a.state == STOPPED and t > a.summary['stopped'] + 3:
            break
    return box - (x + 0.20), a.summary


class ClosedLoopTests(unittest.TestCase):
    def test_stops_near_stop_gap_for_boxes_at_many_distances(self):
        finals = []
        for i, box in enumerate(np.linspace(1.10, 2.00, 19)):   # gap 0.90-1.80 m at the start
            final, s = simulate(box, seed=i, max_travel=2.0)
            self.assertEqual(s['reason'], 'obstacle', (box, s))
            finals.append(final)
        finals = np.array(finals)
        # the depth bins (0.173 m) dominate: the stop is within half a bin of stop_gap, plus overshoot
        self.assertTrue(np.all(finals > 0.50 - 0.0865 - 0.02), finals)
        self.assertTrue(np.all(finals < 0.50 + 0.0865 + 0.02), finals)

    def test_single_frame_bursts_stop_the_old_rule_but_not_two_of_three(self):
        _, s = simulate(1.50, burst_every=3, confirm=1, max_travel=2.0)
        self.assertEqual(s['reason'], 'obstacle')
        self.assertLess(s['travel_at_stop'], 0.3)                # stopped early by a burst
        final, s = simulate(1.50, burst_every=3, confirm=2, max_travel=2.0)
        self.assertEqual(s['reason'], 'obstacle')
        self.assertGreater(s['travel_at_stop'], 0.6)             # drove on to the box
        # with a burst in the window it acts on the nearer of the two real frames: earlier, never later
        self.assertTrue(0.50 - 0.0865 - 0.03 < final < 0.50 + 0.0865 + 0.02, final)

    def test_missed_box_stops_at_max_travel_short_of_it(self):
        final, s = simulate(1.40, detect=False)
        self.assertEqual(s['reason'], 'max_travel')
        # 1.40 - 0.20 front = 1.20 m ahead; max_travel 1.0 m plus ~1 cm overshoot leaves ~0.19 m
        self.assertGreater(final, 0.15)


if __name__ == '__main__':
    unittest.main()
