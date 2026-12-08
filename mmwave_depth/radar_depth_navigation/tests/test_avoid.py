"""Range calibration and obstacle avoidance: push_out, choose_heading, and the avoid state machine
in a closed loop with planar kinematics. No ROS."""
import math
import unittest

import numpy as np

from radar_depth_navigation.approach import (DRIVING, ESCAPING, SETTLING, STOPPED, TURNING, Approach,
                                             choose_heading, corridor_gap, wrap)
from radar_depth_navigation.obstacles import push_out

FRONT, HALF = 0.11, 0.26


def block(x0, x1, y0, y1, step=0.05):
    """Points filling a rectangle on the floor plan (a box seen from above), (N, 2)."""
    xs, ys = np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step)
    return np.array([(x, y) for x in xs for y in ys])


class PushOutTests(unittest.TestCase):
    def test_rays_get_longer_by_the_offset(self):
        p = np.array([[1.0, 0.0, 0.0], [0.3, 0.4, 0.0], [0.0, 0.0, 0.0], [0.6, -0.8, 0.2]])
        q = push_out(p, 0.15)
        np.testing.assert_allclose(np.linalg.norm(q[[0, 1, 3]], axis=1) - np.linalg.norm(p[[0, 1, 3]], axis=1), 0.15)
        np.testing.assert_allclose(q[1] / np.linalg.norm(q[1]), p[1] / np.linalg.norm(p[1]))   # same ray
        np.testing.assert_array_equal(q[2], p[2])                       # no direction: unchanged
        np.testing.assert_array_equal(push_out(p, 0.0), p)
        self.assertEqual(push_out(np.zeros((0, 3)), 0.15).shape, (0, 3))


class ChooseHeadingTests(unittest.TestCase):
    def test_turns_the_least_toward_the_free_side(self):
        # block ahead from y = -0.6 (right) to +0.15 (left of centre), 0.6-0.8 m ahead of the front
        pts = block(0.75, 0.95, -0.6, 0.15)
        psi, table = choose_heading(pts, (15, 20, 30, 40, 50, 60), HALF, FRONT, 1.0)
        self.assertIsNotNone(psi)
        self.assertGreater(psi, 0)                                      # left: the free side
        smaller = [a for a, g in table if 0 < a < math.degrees(psi)]
        self.assertTrue(all(g < 1.0 for a, g in table if a in smaller))  # nothing smaller would do
        # and that turn really clears the block: rotate the points and check the corridor
        c, s = math.cos(psi), math.sin(psi)
        rotated = np.stack([c * pts[:, 0] + s * pts[:, 1], -s * pts[:, 0] + c * pts[:, 1]], axis=1)
        self.assertGreaterEqual(corridor_gap(rotated, FRONT, HALF)[0], 1.0)

    def test_mirror_image_turns_right(self):
        pts = block(0.75, 0.95, -0.15, 0.6)
        psi, _ = choose_heading(pts, (15, 20, 30, 40, 50, 60), HALF, FRONT, 1.0)
        self.assertLess(psi, 0)

    def test_tie_goes_away_from_the_obstacle_mass(self):
        # a narrow post slightly right of centre: both sides clear at the same angle
        pts = block(0.75, 0.80, -0.10, 0.02)
        psi, _ = choose_heading(pts, (30, 40), HALF, FRONT, 1.0)
        self.assertGreater(psi, 0)
        psi, _ = choose_heading(pts * [1, -1], (30, 40), HALF, FRONT, 1.0)
        self.assertLess(psi, 0)

    def test_boxed_in_has_no_heading(self):
        pts = np.concatenate([block(0.6, 0.7, -1.5, 1.5), block(-0.3, 1.5, 0.55, 0.6), block(-0.3, 1.5, -0.6, -0.55)])
        psi, table = choose_heading(pts, (15, 30, 45, 60), HALF, FRONT, 1.0)
        self.assertIsNone(psi)
        self.assertEqual(len(table), 8)

    def test_wrap(self):
        self.assertAlmostEqual(wrap(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(wrap(-3 * math.pi / 2), math.pi / 2)


def num(v):
    return math.inf if v == 'inf' else v


def run_avoid(world, start=(0.0, 0.0, 0.0), settings=None, release_at=None, fov_deg=50.0, ticks=2000,
              step_in=False, phantom_in_escape=False, step_in_after_hop=False):
    """Drive the avoid state machine at 20 Hz against world obstacle points (N, 2), perfect odometry,
    perception limited to the radar's +-fov_deg. step_in: when the turn starts, an obstacle appears
    0.8-0.9 m along the new heading (someone stepping in). Returns (approach, trace of (state, x, y, yaw, v, w))."""
    a = Approach(stop_gap=0.60, start_gap=0.80, max_travel=2.0, avoid=True, **(settings or {}))
    x, y, yaw = start
    t, trace, stepped_in = 0.0, [], False
    for k in range(ticks):
        t += 0.05
        if step_in and a.state == TURNING and not stepped_in:
            stepped_in = True
            h = a._turn_target
            extra = [(x + d * math.cos(h) - c * math.sin(h), y + d * math.sin(h) + c * math.cos(h))
                     for d in np.arange(0.8, 0.91, 0.05) for c in np.arange(-0.3, 0.31, 0.05)]
            world = np.concatenate([world, np.array(extra)])
        if release_at is None or t < release_at:
            a.enable(t, t > 1.2)
        if step_in_after_hop and a.state == SETTLING and a._phase == 'recheck' and not stepped_in:
            stepped_in = True                                   # someone steps in after the first hop
            extra = [(x + d * math.cos(yaw) - c * math.sin(yaw), y + d * math.sin(yaw) + c * math.cos(yaw))
                     for d in np.arange(0.7, 0.81, 0.05) for c in np.arange(-0.2, 0.21, 0.05)]
            world = np.concatenate([world, np.array(extra)])
        c, s = math.cos(yaw), math.sin(yaw)
        rel = world - [x, y]
        local = np.stack([c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]], axis=1)
        seen = local[np.abs(np.degrees(np.arctan2(local[:, 1] - 0.07, local[:, 0] - 0.10))) <= fov_deg]
        if phantom_in_escape and a.state == ESCAPING:            # run 8: a band at the nearest visible distance
            seen = np.concatenate([seen, [(FRONT + 0.6, yy) for yy in np.arange(-0.14, 0.27, 0.04)]])
        gap = corridor_gap(seen, FRONT, HALF)[0]
        v, w = a.step(t, gap, 0.35, 0.02, (x, y, yaw), points=seen)
        trace.append((a.state, x, y, yaw, v, w))
        x, y, yaw = x + v * math.cos(yaw) * 0.05, y + v * math.sin(yaw) * 0.05, yaw + w * 0.05
        if a.state == STOPPED and t > 3:
            break
    return a, trace


def min_clearance(trace, world):
    """Smallest distance between the robot outline's corners/front and any world point."""
    worst = math.inf
    for _, x, y, yaw, _, _ in trace:
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in ((0.11, 0.16), (0.11, -0.16), (0.11, 0.0), (-0.20, 0.16), (-0.20, -0.16)):
            wx, wy = x + c * px - s * py, y + s * px + c * py
            worst = min(worst, float(np.min(np.hypot(world[:, 0] - wx, world[:, 1] - wy))))
    return worst


class AvoidSequenceTests(unittest.TestCase):
    def test_stops_turns_toward_free_side_and_drives_past(self):
        world = block(1.6, 1.8, -0.8, 0.15)                 # block ahead, extending to the right
        a, trace = run_avoid(world)
        states = [s for s, *_ in trace]
        for s in (DRIVING, SETTLING, TURNING, ESCAPING):
            self.assertIn(s, states)
        self.assertEqual(a.reason, 'avoided', a.summary)
        self.assertGreater(a.summary['plan']['chosen_deg'], 0)            # turned left
        self.assertAlmostEqual(a.summary['turned_deg'], a.summary['plan']['chosen_deg'], delta=4)
        self.assertGreater(num(a.summary['check_gap']), 1.0)
        self.assertGreater(min_clearance(trace, world), 0.20)   # passes the block with >= 0.2 m to spare
        x, y, yaw = trace[-1][1:4]
        self.assertGreater(y, 0.1)                          # moved out to the left of the start line
        # approach stopped about stop_gap from the block, before turning
        self.assertAlmostEqual(a.summary['approach']['gap_at_stop'], 0.6, delta=0.06)

    def test_boxed_in_never_escapes(self):
        world = np.concatenate([block(1.6, 1.7, -1.5, 1.5), block(0.2, 1.7, 0.6, 0.65), block(0.2, 1.7, -0.65, -0.6)])
        a, trace = run_avoid(world, fov_deg=180)              # it can see the side walls: no plan at all
        self.assertEqual(a.reason, 'no_free_side')
        self.assertNotIn(TURNING, [s for s, *_ in trace])
        a, trace = run_avoid(world)                           # radar's +-50 deg: the walls show after turning
        self.assertIn(a.reason, ('no_free_side', 'blocked_after_turn'))
        self.assertNotIn(ESCAPING, [s for s, *_ in trace])
        self.assertGreater(min_clearance(trace, world), 0.25)

    def test_too_close_to_turn(self):
        # a post just right of where the robot stops (it stops with its centre at x ~0.88), outside the corridor
        world = np.concatenate([block(1.6, 1.8, -0.8, 0.15), block(1.12, 1.14, -0.31, -0.29)])
        a, trace = run_avoid(world, settings=dict(rotate_clearance=0.40), fov_deg=80)
        self.assertEqual(a.reason, 'too_close_to_turn', a.summary)
        self.assertNotIn(TURNING, [s for s, *_ in trace])

    def test_blocked_after_turn(self):
        world = block(1.6, 1.8, -0.8, 0.15)
        a, trace = run_avoid(world, step_in=True)             # someone steps into the new heading
        self.assertEqual(a.reason, 'blocked_after_turn', a.summary)
        self.assertNotIn(ESCAPING, [s for s, *_ in trace])

    def test_escape_hops_ignore_phantoms_while_moving(self):
        world = block(1.6, 1.8, -0.8, 0.15)
        a, trace = run_avoid(world, phantom_in_escape=True)
        self.assertEqual(a.reason, 'avoided', a.summary)
        self.assertGreaterEqual(a.summary['escaped'], 0.6 - 1e-6)
        self.assertEqual(len(a.summary['rechecks']), 1)         # 0.6 m in hops of 0.3 m: one recheck between
        self.assertIn(SETTLING, [s for s, *_ in trace[-200:]])

    def test_obstacle_stepping_in_mid_escape_is_caught_at_the_recheck(self):
        world = block(1.6, 1.8, -0.8, 0.15)
        a, trace = run_avoid(world, step_in_after_hop=True)
        self.assertEqual(a.reason, 'obstacle', a.summary)
        self.assertLess(a.summary.get('escaped', 0), 0.6)
        self.assertGreater(min_clearance(trace, world), 0.2)

    def test_releasing_the_enable_while_turning_stops(self):
        world = block(1.6, 1.8, -0.8, 0.15)
        a, trace = run_avoid(world)
        t_turn = next(k for k, (s, *_) in enumerate(trace) if s == TURNING) * 0.05 + 0.05
        a2, trace2 = run_avoid(world, release_at=t_turn + 0.5)
        self.assertEqual(a2.reason, 'enable_released')
        self.assertEqual(trace2[-1][5], 0.0)

    def test_avoid_from_here_skips_the_approach(self):
        world = block(1.6, 1.8, -0.8, 0.15)
        a, trace = run_avoid(world, start=(0.88, 0.0, 0.0))        # already 0.61 m from the block
        self.assertNotIn(DRIVING, [s for s, *_ in trace])
        self.assertEqual(a.summary['approach'], 'skipped: started within start_gap')
        self.assertEqual(a.reason, 'avoided', a.summary)
        self.assertGreater(min_clearance(trace, world), 0.2)
        plain = Approach(stop_gap=0.6, start_gap=0.8)              # without avoid it is still refused
        plain.step(1.0, 0.7, 0.3, 0.02, (0.0, 0.0))
        plain.enable(2.5, True)
        plain.step(2.5, 0.7, 0.3, 0.02, (0.0, 0.0))
        self.assertTrue(plain.reason.startswith('obstacle_within_start_gap'))

    def test_forced_right_turns_further_right(self):
        # obstacle mass to the right (run 10): auto goes left; forced right turns right, past the roll
        world = np.concatenate([block(1.6, 1.8, -0.35, 0.05), block(1.65, 1.95, -0.6, -0.3)])
        a, _ = run_avoid(world, start=(0.88, 0.0, 0.0))
        self.assertGreater(a.summary['plan']['chosen_deg'], 0)
        a, trace = run_avoid(world, start=(0.88, 0.0, 0.0), settings=dict(avoid_side='right'))
        self.assertLess(a.summary['plan']['chosen_deg'], 0, a.summary)
        self.assertEqual(a.reason, 'avoided', a.summary)
        self.assertTrue(all(c[0] < 0 for c in a.summary['plan']['candidates']))
        self.assertGreater(min_clearance(trace, world), 0.2)
        x, y, yaw = trace[-1][1:4]
        self.assertLess(y, -0.2)                              # went off to the right

    def test_avoid_settings_are_checked(self):
        for bad in (dict(turn_rate=0.5), dict(avoid_clear=0.3), dict(avoid_angles=()), dict(avoid_distance=0),
                    dict(avoid_side='up')):
            with self.assertRaises(ValueError, msg=bad):
                Approach(stop_gap=0.6, start_gap=0.8, avoid=True, **bad)


if __name__ == '__main__':
    unittest.main()
