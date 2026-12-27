"""Offline regression tests. No ROS, network, serial ports, hardware or recordings."""
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from c2k_audit import decode, px4_exchange, schema
from c2k_format import HEADER, START, TICK, END, isolation, read_events
from c2k_oracle import LIMIT, Oracle, Sync

BASE = 1_700_000_000_000_000


def sample(t, **changes):
    return Sync(BASE+t, t, BASE+t-1000, BASE+t-1600, -BASE+200, -BASE, 1500, 2)._replace(**changes)


def pair():
    m = Oracle()
    assert m.sync(sample(1_000_000)) == 'first'
    assert m.sync(sample(2_000_000)) == 'trusted'
    return m


def inject(m, i, t, age=1000):
    return m.admit(i, BASE+t-age, BASE+t-age, BASE+t, t*1000, True)


class ClockTest(unittest.TestCase):
    def test_rtt_boundary_clears_inputs_and_reanchors(self):
        for rtt in (9999, 10000, 10304):
            m = pair()
            for i in range(8):
                self.assertEqual(inject(m, i, 2_999_900), 'accepted')
            why = m.sync(sample(3_000_000, rtt=rtt))
            if rtt < 10000:
                self.assertEqual(why, 'trusted')
                self.assertTrue(m.ready)
                continue
            self.assertEqual(why, 'rtt')
            self.assertFalse(m.ready)
            self.assertTrue(all(c.stamp == 0 for c in m.channels))
            self.assertEqual(m.tick(BASE+3_014_000, 3_014_000_000), (0, 254))
            self.assertEqual(m.sync(sample(3_014_692, rtt=7978)), 'first')
            self.assertEqual(inject(m, 3, 3_020_000), 'untrusted')
            self.assertEqual(m.sync(sample(3_999_001, rtt=1493)), 'trusted')
            self.assertEqual(m.tick(BASE+4_000_000, 4_000_000_000), (0, 62))

    def test_queued_sample_cannot_seed_reacquired_epoch(self):
        m = pair()
        m.sync(sample(2_100_000, protocol=1))
        self.assertFalse(m.ready)
        m.sync(sample(2_200_000))
        m.sync(sample(2_300_000))
        self.assertEqual(inject(m, 3, 2_300_001, 300000), 'pre_epoch')
        self.assertEqual(m.channels[3].stamp, 0)
        self.assertEqual(inject(m, 3, 2_300_002), 'accepted')

    def test_clock_and_exchange_limits(self):
        for gap, reason in ((99999, 'progress'), (100000, 'trusted'), (2500000, 'trusted'),
                            (2500001, 'sync_timeout')):
            self.assertEqual(pair().sync(sample(2000000+gap)), reason)
        for field in ('remote', 'stamp'):
            x = sample(2_100_000)
            self.assertEqual(pair().sync(x._replace(**{field: getattr(x, field)-1})), 'progress')
        for offset, why in ((5000, 'trusted'), (5001, 'residual')):
            self.assertEqual(pair().sync(sample(3_000_000, observed=-BASE+offset)), why)
        self.assertEqual(pair().clock(BASE+2_105_000, 2_100_000), '')
        self.assertEqual(pair().clock(BASE+2_105_001, 2_100_000), 'clock_step')
        self.assertEqual(pair().clock(BASE+1_999_999, 2_000_000), 'clock_backwards')

    def test_unattended_tick_expires_sync(self):
        m = pair()
        self.assertFalse(m.tick(BASE+4_500_000, 4_500_000_000)[1] & 64)
        self.assertTrue(m.tick(BASE+4_500_001, 4_500_001_000)[1] & 64)
        self.assertFalse(m.ready)

    def test_source_budget_for_all_channels(self):
        for i, limit in enumerate(LIMIT):
            m = pair()
            self.assertEqual(inject(m, i, 2_000_000, limit), 'accepted')
            self.assertTrue(m.tick(BASE+2_000_000, 2_000_000_000)[0] & 1 << i)
            self.assertFalse(m.tick(BASE+2_000_001, 2_000_001_000)[0] & 1 << i)
            self.assertEqual(inject(pair(), i, 2_000_000, limit+1), 'age')

    def test_duplicate_does_not_extend_budget(self):
        m = pair()
        self.assertEqual(inject(m, 2, 2_000_000, 199999), 'accepted')
        self.assertEqual(inject(m, 2, 2_000_001, 200000), 'duplicate')
        self.assertFalse(m.tick(BASE+2_000_001, 2_000_002_000)[0] & 4)

    def test_px4_offset_inversion_at_odd_and_even_rtt(self):
        for rtt in (1, 1493, 7978, 10304):
            origin = 13_392_519_942
            remote = BASE + 15
            # Truncate the negative half toward zero, as in the PX4 int64_t expression.
            offset = -((2*remote-2*origin-rtt)//2)
            self.assertEqual(px4_exchange(sample(origin, observed=offset, remote=remote, rtt=rtt)),
                             (origin, origin+rtt))
        with self.assertRaises(ValueError):
            px4_exchange(sample(3_000_000, protocol=1))


class RecordTest(unittest.TestCase):
    def test_reader_rejects_missing_reordered_or_incomplete_events(self):
        def pack(n, i, data=b''):
            return HEADER.pack(n, n, n, 0, 0, 0, 0, bytes(24), i, len(data))+data

        a, b, c = pack(1, START), pack(2, TICK), pack(3, END)
        with TemporaryDirectory() as d:
            p = Path(d)/'events.bin'
            p.write_bytes(a+b+c)
            self.assertEqual([e.channel for e in read_events(p)], [START, TICK, END])
            for data in (a+c, a+b, b+a+c, a+b+c+c, a+b+c[:-1], a+pack(2, 8, b'1234')[:-1],
                         a+pack(2, 8)+c, a+pack(2, 19)+c, a+pack(2, START)+c):
                p.write_bytes(data)
                with self.assertRaises(ValueError):
                    list(read_events(p))

    def test_cdr_alignment_signed_values_and_trailing_bytes(self):
        with TemporaryDirectory() as d:
            p = Path(d)/'sample.msg'
            p.write_text('uint8 PROTOCOL=2\nuint8 kind # DDS\nint64 estimate\nstring reason\n')
            fields = schema(p)
            payload = b'\0\1\0\0'+struct.pack('<B7xqI4s', 2, -BASE, 4, b'dds\0')
            m = decode(fields, payload)
            self.assertEqual((m.kind, m.estimate, m.reason), (2, -BASE, 'dds'))
            for bad in (b'\0\0'+payload[2:], payload[:-1], payload+bytes(4)):
                with self.assertRaises(ValueError):
                    decode(fields, bad)

    def test_domain_95_is_never_for_offline_work(self):
        with patch.dict(os.environ, dict(ROS_DOMAIN_ID='95', PARENT_NET='-', PARENT_IPC='-',
                                         PARENT_SHM='-'), clear=True):
            with self.assertRaises(ValueError):
                isolation()


if __name__ == '__main__':
    unittest.main()
