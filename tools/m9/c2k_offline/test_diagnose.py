"""Small deterministic checks for the time/ordering calculations. No ROS."""
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from diagnose import DRIFTS, exchange, occupancy, segment_bounds


def example(origin, rtt, front, clock_shift):
    remote = origin+front+clock_shift
    obs = -((2*remote-2*origin-rtt)//2)
    return exchange(origin+rtt+2, remote, obs, -clock_shift, rtt, 2)


class BoundChecks(unittest.TestCase):
    def test_drift_and_rounding(self):
        # Use both odd/even durations. The true forward time must be bracketed.
        g = random.Random(20261224)
        for ppm in DRIFTS:
            xs, wanted = [], []
            for i in range(80):
                origin = 10000000+i*1000000+g.randrange(1000)
                rtt = g.randint(800, 16000)
                front = g.randint(0, rtt)
                shift = 1700000000000000+(origin+front)*ppm//1000000
                x = example(origin, rtt, front, shift)
                self.assertEqual((x['t0'], x['t3']), (origin, origin+rtt))
                xs.append(x)
                wanted.append(front)
            for i, actual in enumerate(wanted):
                low, high = segment_bounds(xs, i, ppm)
                self.assertLessEqual(low, actual)
                self.assertGreaterEqual(high, actual)

    def test_no_bound_on_clock_discontinuity(self):
        a = example(10000000, 1000, 500, 1700000000000000)
        b = example(11000000, 1000, 500, 1700000000010000)
        self.assertIsNone(segment_bounds([a, b], 0, 500))
        self.assertIsNone(segment_bounds([a], 0, 500))

    def test_direction_is_not_hardcoded(self):
        far = 1700000000000000
        middle = example(11000000, 12000, 200, far)
        xs = [example(10000000, 1000, 500, far), middle, example(12000000, 900, 400, far)]
        lo, hi = segment_bounds(xs, 1, 50)
        self.assertLess(hi, 1000)
        self.assertEqual(lo, 0)

    def test_size_floor_sensitivity(self):
        xs = [dict(pub_fc=10000, payload_bytes=40), dict(pub_fc=9500, payload_bytes=216)]
        self.assertLessEqual(occupancy(xs, 10010, False), occupancy(xs, 10010, True))
        self.assertEqual(occupancy(xs, 10010, True, 3000), 0)
        self.assertEqual(occupancy([], 10000, True), 0)

    def test_do_not_accept_non_dds(self):
        with self.assertRaises(ValueError):
            exchange(13000000, 1700000000000000, -1699999988000000, -1699999988000000, 1000, 1)


if __name__ == '__main__':
    unittest.main()
