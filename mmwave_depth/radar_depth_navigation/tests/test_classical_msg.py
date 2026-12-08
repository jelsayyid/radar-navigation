"""radar/classical/points messages read back by both consumers: radar_node and depth_obstacles."""
import unittest

import numpy as np
from std_msgs.msg import Header

from radar_depth_navigation.node import CLASSICAL_FIELDS, unorganized_msg
from radar_depth_navigation.obstacle_node import cloud_xyz
from radar_navigation.cloud_input import decode_cloud


class ClassicalMessageTests(unittest.TestCase):
    def test_points_survive_both_readers(self):
        pts = np.array([[1.5, -0.1, -0.04, 0.0, 40.0], [3.0, 0.5, 0.2, -0.05, 20.0]], dtype=np.float32)
        msg = unorganized_msg(Header(frame_id='radar_link'), pts, CLASSICAL_FIELDS)
        self.assertEqual((msg.height, msg.width, msg.point_step), (1, 2, 20))
        np.testing.assert_allclose(cloud_xyz(msg).reshape(-1, 3), pts[:, :3])
        frame = decode_cloud(msg, 'radar_classical', 'radar_link', 0)
        # radar_node keeps TI axes internally: (x right = -y, y forward = x, z, doppler)
        np.testing.assert_allclose(np.array(frame.points), np.stack([-pts[:, 1], pts[:, 0], pts[:, 2], pts[:, 3]], 1),
                                   atol=1e-6)

    def test_an_empty_cloud_is_still_a_valid_message(self):
        msg = unorganized_msg(Header(frame_id='radar_link'), np.zeros((0, 5)), CLASSICAL_FIELDS)
        self.assertEqual((msg.height, msg.width, len(msg.data)), (1, 0, 0))
        self.assertEqual(cloud_xyz(msg).reshape(-1, 3).shape, (0, 3))
        self.assertEqual(decode_cloud(msg, 'radar_classical', 'radar_link', 0).points, [])


if __name__ == '__main__':
    unittest.main()
