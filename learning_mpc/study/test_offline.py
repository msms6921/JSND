"""Checks independent of recorded bags and vehicle hardware."""

import unittest
import numpy as np
from .offline import lap_splits, near_events, MUX, CORE, PAD_NS
from .gp_controller import BlendedGP


class OfflineChecks(unittest.TestCase):
    def test_split_and_pad(self):
        ns = 1_000_000_000
        markers = [(i * ns, None, i, 1.0) for i in range(1, 32)]
        stamps = np.arange(0, 31 * ns, ns // 10, dtype=np.int64)
        lap, train, test = lap_splits(stamps, markers)
        self.assertFalse((train & test).any())
        self.assertTrue((lap[train] <= 24).all())
        self.assertTrue(((lap[test] >= 25) & (lap[test] <= 30)).all())
        self.assertGreater(stamps[test].min() - stamps[train].max(), 2 * PAD_NS)
        with self.assertRaises(ValueError):
            lap_splits(stamps, markers[:12] + markers[13:])

    def test_event_at_native_rate(self):
        t = 2_000_000_000
        streams = {
            MUX: [(t - 20_000_000, 0, 1.0), (t, 0, 0.0), (t + 20_000_000, 0, 1.0)],
            CORE: [(0, 0, 0, -50)],
        }
        np.testing.assert_array_equal(
            near_events(np.array([0, PAD_NS, PAD_NS + 1, t - 1, t + PAD_NS + 1]), streams),
            [True, True, False, True, False],
        )

    def test_low_speed_blend(self):
        gp = BlendedGP.__new__(BlendedGP)
        gp.meta = {'config': {'vehicle': {'high': 0.7}}}
        x = np.array([0.0, 0.7, 1.05, 1.4, 1.7])[:, None]
        w, d = gp.blend(x)
        np.testing.assert_allclose(w.ravel(), [0, 0, 0.5, 1, 1])
        np.testing.assert_allclose(d.ravel(), [0, 0, 1.5 / 0.7, 0, 0])
