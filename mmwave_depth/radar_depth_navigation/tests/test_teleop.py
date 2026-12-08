"""drive_teleop's key handling: parsing, hold-to-drive timing, stop keys, the base's caps. No ROS."""
import unittest

from radar_depth_navigation.drive_teleop import Hold, parse_keys


class ParseTests(unittest.TestCase):
    def test_letters_and_arrows(self):
        self.assertEqual(parse_keys('wW \x1b[A\x1b[D\x1b[C\x1bOA'), ['w', 'w', ' ', 'UP', 'LEFT', 'RIGHT', 'UP'])
        self.assertEqual(parse_keys(''), [])


class HoldTests(unittest.TestCase):
    def test_held_while_repeats_arrive(self):
        h = Hold(hold_s=0.6, speed=0.05, turn=0.2)
        self.assertEqual(h.command(0.0), (0.0, 0.0, False))
        h.press('w', 0.0)
        self.assertEqual(h.command(0.5), (0.05, 0.0, True))     # inside the first repeat delay
        h.press('w', 0.55)                                      # autorepeat
        self.assertEqual(h.command(1.1), (0.05, 0.0, True))
        self.assertEqual(h.command(1.2), (0.0, 0.0, False))     # released: no repeat for > 0.6 s

    def test_turns_arcs_and_stop(self):
        h = Hold(0.6, 0.05, 0.2)
        h.press('a', 0.0)
        self.assertEqual(h.command(0.1), (0.0, 0.2, True))       # left is positive
        h.press('RIGHT', 0.2)
        self.assertEqual(h.command(0.3), (0.0, -0.2, True))
        h.press('q', 0.4)
        self.assertEqual(h.command(0.5), (0.05, 0.1, True))
        h.press(' ', 0.6)                                       # stop at once
        self.assertEqual(h.command(0.61), (0.0, 0.0, False))
        h.press('x', 0.7)                                       # other keys do nothing
        self.assertEqual(h.command(0.71), (0.0, 0.0, False))

    def test_never_reverses_and_respects_caps(self):
        h = Hold(0.6, 0.05, 0.2)
        for key in ('w', 'a', 'd', 'q', 'e', 'UP', 'LEFT', 'RIGHT'):
            h.press(key, 0.0)
            self.assertGreaterEqual(h.command(0.0)[0], 0.0)
        for bad in (dict(hold_s=0.0), dict(hold_s=2.0), dict(speed=0.25), dict(turn=0.5)):
            with self.assertRaises(ValueError):
                Hold(**{**dict(hold_s=0.6, speed=0.05, turn=0.2), **bad})


if __name__ == '__main__':
    unittest.main()
