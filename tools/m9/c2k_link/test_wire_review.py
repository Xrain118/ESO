"""Timing QA against deliberately artificial inputs. Does not access devices."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wire_review as review
from test_link import wrap, text_time, read_csv
import wire


def fixture(folder, seconds, mode='normal'):
    """Known FC queue, UART lengths, turnaround and FC receive times in microseconds.

    This fixture has a deliberately separate analyzer epoch and 100 ppm drift.
    The simulation clock does not wait in real time.
    """
    patterns = [(50,100,50), (7400,100,50), (50,8500,50), (50,100,10500)]
    byte_ns = 10851
    sync, uart = folder/'sync.csv', folder/'uart.csv'
    truth = []
    def clock(t):
        return t+t//10000+13_000_000_000
    with sync.open('x', newline='') as sf, uart.open('x', newline='') as uf:
        obs, bus = csv.writer(sf), csv.writer(uf)
        obs.writerow('order mono_ns wall_ns protocol stamp remote observed estimated rtt'.split())
        bus.writerow(wire.COLUMNS)
        def packet(direction, raw, begin):
            for v in raw:
                end = begin+byte_ns
                bus.writerow((direction,clock(begin),clock(end),f'{v:02x}',0))
                begin = end
            return begin
        def business(start):
            frame = wrap(bytes.fromhex('81010000070104007d7e1111'))
            return packet('F2A',frame,start)
        business(1_000_000)
        for i in range(seconds):
            pre, turn, post = patterns[i%4]
            t0 = (i+3)*1000000
            remote = 1_700_000_000_000_000+t0+pre+255+turn-10
            stamp = text_time(t0)
            q = wrap(bytes.fromhex('810000000e010800')+stamp)
            a = wrap(bytes.fromhex('810000000f011800')+
                     text_time(remote)+text_time(remote-8)+stamp,0)
            start = (t0+pre)*1000
            business(start-400000)
            if mode=='corrupt' and i==1:
                q=q[:-1]+bytes([q[-1]^4])
            qend=packet('F2A',q,start)
            end=qend+turn*1000+len(a)*byte_ns
            if i!=1 or mode!='lost_reply':
                packet('A2F',a,qend+turn*1000)
            finish=end+post*1000
            rtt=finish//1000-t0
            offset=t0+(rtt+1)//2-remote
            rec=[i+1,finish+3000000,remote*1000+post*1000+3000000,2,remote+post,
                 remote,offset,offset,rtt]
            if i!=1 or mode!='lost_sync':
                obs.writerow(rec)
            if i==1 and mode=='duplicate_sync':
                obs.writerow(rec)
            truth.append((pre,turn,post))
    return uart, sync, truth


class ReviewTest(unittest.TestCase):
    def test_artificial_checks_and_three_separate_exports(self):
        for label,seconds in review.WINDOWS.items():
            with self.subTest(label=label), tempfile.TemporaryDirectory() as temp:
                folder=Path(temp)
                uart,sync,truth=fixture(folder,seconds)
                output=folder/'out'
                stats=review.analyze(uart,sync,output,label,120,300)
                self.assertEqual(stats['matched'],seconds)
                self.assertEqual(stats['prior_coverage'],seconds)
                self.assertFalse(stats['window_coverage_verified'])
                self.assertEqual(stats['dds_origin_reversals'],0)
                self.assertEqual(stats['reply_origin_reversals'],0)
                self.assertEqual(stats['fc_origin_span_ns'],(seconds-1)*10**9)
                self.assertEqual(stats['threshold_orders'],list(range(4,seconds+1,4)))
                for i,(row,known) in enumerate(zip(read_csv(output/'exchanges.csv'),truth,strict=True)):
                    for name,us in zip(('fc_before','turn','fc_after'),known,strict=True):
                        self.assertLessEqual(int(row[name+'_min_ns']),us*1000)
                        self.assertGreaterEqual(int(row[name+'_max_ns']),us*1000)
                    if i%4:
                        self.assertEqual(row['dominant'],['','fc_before','turn','fc_after'][i%4])
                        self.assertTrue(row['paired_fast_order'])
                with self.assertRaises(ValueError):
                    review.analyze(uart,sync,output,label,120,300)

    def test_no_clock_means_no_endpoint_decomposition(self):
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            uart,sync,_=fixture(folder,4)
            review.analyze(uart,sync,folder/'out','check')
            for row in read_csv(folder/'out/exchanges.csv'):
                self.assertIn('turn_ns',row)
                self.assertNotIn('fc_before_min_ns',row)
                self.assertEqual(row['dominant'],'unresolved')
            with self.assertRaises(ValueError):
                review.analyze(uart,sync,folder/'bad','check',500,None)

    def test_no_attribution_for_damaged_captures(self):
        for mode in ('lost_reply','lost_sync','duplicate_sync','corrupt'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as temp:
                folder=Path(temp)
                uart,sync,_=fixture(folder,4,mode)
                with self.assertRaises(ValueError):
                    review.analyze(uart,sync,folder/'out','check',120,300)
                self.assertFalse((folder/'out').exists())

    def test_window_name_is_never_duration_evidence(self):
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            uart,sync,_=fixture(folder,4)
            meta=review.analyze(uart,sync,folder/'out','w1')
            self.assertEqual(meta['planned_duration_s'],30)
            self.assertFalse(meta['window_coverage_verified'])
            self.assertEqual(meta['fc_origin_span_ns'],3_000_000_000)
            self.assertFalse(meta['clock_limits_supplied'])

    def test_bad_time_units_or_channel(self):
        for mode in ('nonzero_flag','wrong_direction','wrong_time_unit'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as temp:
                folder=Path(temp)
                uart,sync,_=fixture(folder,4)
                rows=read_csv(uart)
                if mode=='nonzero_flag':
                    rows[0]['error']='1'
                elif mode=='wrong_direction':
                    for r in rows:
                        r['direction']='A2F' if r['direction']=='F2A' else 'F2A'
                else:
                    rows[0]['end_ns']=str(int(rows[0]['start_ns'])+11)
                review.write_rows(folder/'incorrect.csv',rows)
                with self.assertRaises(ValueError):
                    review.analyze(folder/'incorrect.csv',sync,folder/'out','check')
                self.assertFalse((folder/'out').exists())

    def test_pairing_and_percentiles(self):
        rows=[dict(order=i,t0_ns=i*1000000,rtt_us=t) for i,t in enumerate((3000,6000,10000))]
        review.annotate(rows)
        self.assertEqual([r['group'] for r in rows],['middle','slow','slow'])
        self.assertTrue(all(r['paired_fast_order'] is None for r in rows))
        self.assertEqual(review.summarize(list(range(1,101)))['p99'],99)
        self.assertEqual(review.summarize([3,1,2,5])['median'],2.5)

if __name__=='__main__':
    unittest.main(verbosity=2)
