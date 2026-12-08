"""Viewer data store and web API: depth maps paired with filter labels, grids. No ROS."""
import json
import unittest
import urllib.error
import urllib.request

import numpy as np

from radar_depth_navigation.viewer_server import LABEL_WAIT_S, LABELS_RECENT_S, LiveStore, serve

DEPTH = np.arange(6, dtype=np.float32).reshape(2, 3)
LABELS = np.array([[0, 1, 2], [1, 1, 5]], dtype=np.uint8)


class StoreTests(unittest.TestCase):
    def test_depth_alone_shows_at_once_when_no_filter_runs(self):
        s = LiveStore()
        s.add_depth(100, DEPTH, now=10.0)
        f = s.get_frame(-1)
        self.assertEqual((f['index'], f['labels'], f['count']), (0, None, 1))
        self.assertIsNone(s.get_frame(0))                       # nothing newer than index 0

    def test_depth_waits_for_its_labels_when_the_filter_runs(self):
        s = LiveStore()
        s.add_labels(100, LABELS, '0.10 1.00 8.0', now=10.0)    # labels may arrive first
        s.add_depth(100, DEPTH, now=10.01)
        f = s.get_frame(-1)
        self.assertEqual(f['labels'], LABELS.tobytes())
        self.assertEqual(f['filter'], '0.10 1.00 8.0')
        s.add_depth(200, DEPTH, now=10.2)                       # filter seen recently: wait
        self.assertIsNone(s.get_frame(0))
        s.add_labels(200, LABELS, None, now=10.21)
        self.assertEqual(s.get_frame(0)['index'], 1)

    def test_labels_that_never_come_and_stale_frames(self):
        s = LiveStore()
        s.add_labels(100, LABELS, None, now=10.0)
        s.add_depth(200, DEPTH, now=10.1)
        s.expire(now=10.1 + LABEL_WAIT_S / 2)
        self.assertIsNone(s.get_frame(-1))
        s.expire(now=10.1 + LABEL_WAIT_S)                       # gave up waiting: depth alone
        f = s.get_frame(-1)
        self.assertEqual((f['stamp_ns'], f['labels']), (200, None))
        s.add_depth(150, DEPTH, now=10.0 + LABELS_RECENT_S + 1)  # older than shown: ignored
        self.assertIsNone(s.get_frame(f['index']))

    def test_grid(self):
        s = LiveStore()
        self.assertIsNone(s.get_grid(-1))
        s.set_grid(3, 2, 0.1, (-10.0, -10.0), 'base_footprint', [-1, 0, 70, 100, -1, 65],
                   (0.15, 0.06, 0.0), (0.15, 0.06, 0.0), now=1.0)
        g = s.get_grid(-1)
        self.assertEqual(np.frombuffer(g['cells'], np.int8).tolist(), [-1, 0, 70, 100, -1, 65])
        self.assertIsNone(s.get_grid(g['index']))


class ApiTests(unittest.TestCase):
    def setUp(self):
        self.store = LiveStore()
        self.server = serve(self.store, b'<html>viewer</html>', '127.0.0.1', 0)
        self.url = 'http://127.0.0.1:%d' % self.server.server_address[1]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def get(self, path):
        try:
            with urllib.request.urlopen(self.url + path, timeout=5) as r:
                return r.status, dict(r.headers), r.read()
        except urllib.error.HTTPError as e:
            return e.code, dict(e.headers), b''

    def test_page_info_frame_and_grid(self):
        self.assertEqual(self.get('/')[2], b'<html>viewer</html>')
        self.assertEqual(self.get('/api/info')[0], 503)          # until radar/depth/info arrives
        self.store.set_info({'n_el': 2, 'n_az': 3})
        self.assertEqual(json.loads(self.get('/api/info')[2]), {'n_el': 2, 'n_az': 3})
        self.assertEqual(self.get('/api/frame?after=-1')[0], 204)
        self.store.add_labels(100, LABELS, '0.10 1.00 8.0', now=1.0)
        self.store.add_depth(100, DEPTH, now=1.0)
        code, headers, body = self.get('/api/frame?after=-1')
        self.assertEqual((code, headers['X-Labels'], headers['X-Filter']), (200, '1', '0.10 1.00 8.0'))
        np.testing.assert_array_equal(np.frombuffer(body[:24], '<f4'), DEPTH.ravel())
        self.assertEqual(body[24:], LABELS.tobytes())
        self.assertEqual(self.get('/api/frame?after=0')[0], 204)
        self.store.set_grid(3, 2, 0.1, (-10.0, -10.0), 'base_footprint', [0] * 6,
                            (0.15, 0.06, 0.0), None, now=1.0)
        code, headers, body = self.get('/api/grid?after=-1')
        self.assertEqual((code, headers['X-Width'], headers['X-Frame'], len(body)),
                         (200, '3', 'base_footprint', 6))
        self.assertEqual([float(v) for v in headers['X-Radar'].split()], [0.15, 0.06, 0.0])
        self.assertNotIn('X-Mount', headers)
        self.assertEqual(self.get('/api/frame?after=x')[0], 400)
        self.assertEqual(self.get('/nothing')[0], 404)


if __name__ == '__main__':
    unittest.main()
