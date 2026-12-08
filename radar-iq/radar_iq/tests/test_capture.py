"""Offline checks of the capture layer: profile parsing, I/Q word order and UDP frame reassembly."""
import socket
import struct
import threading
import unittest

import numpy as np

from radar_iq.capture import DEFAULT_CFG, RadarConfig, RawFrame
from radar_iq.capture.dca1000 import DATA_PORT, DCA1000, to_iq


class ProfileTests(unittest.TestCase):
    def test_default_profile(self):
        cfg = RadarConfig(str(DEFAULT_CFG))
        self.assertTrue(cfg.raw_lvds)
        self.assertTrue(cfg.q_first)                  # adcbufCfg SampleSwap=1
        self.assertEqual((cfg.n_chirps, cfg.n_rx, cfg.n_samples), (48, 4, 256))
        self.assertEqual(cfg.chirp_tx_masks, [1, 4, 2])
        self.assertEqual(cfg.frame_bytes, 196608)


class WordOrderTests(unittest.TestCase):
    def test_raw_frame_matches_reference_conversion(self):
        cfg = RadarConfig(str(DEFAULT_CFG))
        raw = np.random.default_rng(1).integers(-32768, 32767, cfg.frame_bytes // 2,
                                                dtype=np.int16).tobytes()
        for q_first in (True, False):
            cfg.q_first = q_first
            frame = RawFrame(0, raw, 0, 0.0, cfg)
            expected = to_iq(raw, cfg.n_chirps, cfg.n_rx, cfg.n_samples, q_first)
            np.testing.assert_array_equal(frame.iq(), expected)
            pairs = frame.iq_pairs()
            np.testing.assert_array_equal(pairs[:, 0] + 1j * pairs[:, 1], expected.reshape(-1))

    def test_q_first_layout(self):
        cfg = RadarConfig(str(DEFAULT_CFG))
        words = np.tile(np.array([10, 11, 20, 21], np.int16), cfg.frame_bytes // 8)  # Q0 Q1 I0 I1
        iq = RawFrame(0, words.tobytes(), 0, 0.0, cfg).iq().reshape(-1)
        self.assertEqual(iq[0], 20 + 10j)
        self.assertEqual(iq[1], 21 + 11j)


class ReassemblyTests(unittest.TestCase):
    """Fake DCA1000 data packets over loopback: (seq uint32, byte count uint48, payload)."""

    def run_stream(self, packets, frame_bytes, n_frames):
        dca = DCA1000(host_ip='127.0.0.1', dca_ip='127.0.0.1')
        frames = []

        def receive():
            try:
                for f in dca.frames(frame_bytes, timeout=0.5, first_timeout=2.0):
                    frames.append(f)
                    if len(frames) == n_frames:
                        return
            except TimeoutError:
                pass
        thread = threading.Thread(target=receive)
        thread.start()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            for seq, count, payload in packets:
                tx.sendto(struct.pack('<I', seq) + count.to_bytes(6, 'little') + payload,
                          ('127.0.0.1', DATA_PORT))
        thread.join(timeout=5)
        stats = (dca.packets, dca.lost_packets)
        dca.close()
        return frames, stats

    def test_lost_packet_is_zero_filled_and_counted(self):
        size, frame_bytes = 1000, 3000
        stream = bytes(np.arange(9 * size, dtype=np.uint32).astype(np.uint8))   # 3 frames
        packets = [(k + 1, k * size, stream[k * size:(k + 1) * size]) for k in range(9) if k != 4]
        frames, (packets_seen, lost_packets) = self.run_stream(packets, frame_bytes, 3)
        self.assertEqual([f.index for f in frames], [0, 1, 2])
        self.assertEqual([f.lost_bytes for f in frames], [0, 1000, 0])
        self.assertEqual(bytes(frames[0].data), stream[:3000])
        expected = bytearray(stream[3000:6000])
        expected[1000:2000] = bytes(1000)            # packet 4 = bytes 4000..5000 never arrived
        self.assertEqual(bytes(frames[1].data), bytes(expected))
        self.assertEqual(bytes(frames[2].data), stream[6000:9000])
        self.assertEqual((packets_seen, lost_packets), (8, 1))

    def test_stream_joined_mid_frame_starts_at_next_boundary(self):
        size, frame_bytes = 1000, 3000
        stream = bytes(range(256)) * 36
        # First packet arrives two-thirds into frame 0 (byte count 2000; a count equal to the
        # packet size would be ambiguous, which is why real captures arm the DCA1000 first).
        packets = [(k + 1, k * size, stream[k * size:(k + 1) * size]) for k in range(2, 9)]
        frames, _ = self.run_stream(packets, frame_bytes, 3)
        self.assertEqual([(f.index, f.lost_bytes) for f in frames], [(0, 2000), (1, 0), (2, 0)])
        self.assertEqual(bytes(frames[1].data), stream[3000:6000])


if __name__ == '__main__':
    unittest.main()
