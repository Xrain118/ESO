"""No device access. Run with a bundle path for the full memory-only fixture."""
import csv
import json
import random
from pathlib import Path
import struct
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze
import wire

# Known frames from the matched client's in-memory test, not UART measurements.
Q = bytes.fromhex('7e01001000810000000e010800f3460000f0c16f292ab6')
A = bytes.fromhex('7e00012000810000000f01180092592b6bc8fec00492592b6b60bcc004f3460000f0c16f29d3c9')
BYTE_NS = 10851
BUNDLE = None


def decoded(direction, data):
    f = wire.Direction(direction)
    for i, v in enumerate(data):
        f.feed(i*BYTE_NS, (i+1)*BYTE_NS, v)
    f.finish()
    return f


def text_time(us):
    return struct.pack('<iI', us//1000000, us%1000000*1000)


def wrap(data, addr=1):
    body = bytes([addr, 1-addr])+len(data).to_bytes(2,'little')+data+wire.crc16(data).to_bytes(2,'little')
    return bytes([0x7e])+body.replace(b'\x7d', b'\x7d\x5d').replace(b'\x7e', b'\x7d\x5e')


class SchedulerTest(unittest.TestCase):
    def test_incomplete_edge_ignored(self):
        task = analyze.Runs([(11, True, 1, 0), (15, False, 2, 0), (39, True, 2, 0),
                             (50, False, 0, 0)])
        self.assertEqual((task.leading,task.trailing),(1,1))
        self.assertIsNone(task.inside(39))
        self.assertIsNone(task.inside(16,2))
        self.assertEqual(task.inside(25,2),0)
        self.assertEqual(task.hits(15,39),[15])

    def test_non_alternating_fails(self):
        with self.assertRaises(ValueError):
            analyze.Runs([(1,False,0,0),(2,False,1,0)])
        with self.assertRaises(ValueError):
            analyze.Runs([(1,False,0,0),(2,True,1,0)])

    def test_bounds_allow_read_uncertainty(self):
        m = object.__new__(analyze.Meter)
        m.detail = True
        m.tables = {'rx': ([1,10,20,30,40,50],[2,11,21,31,41,51],[100,210,220,225,230,241])}
        self.assertEqual(m.change('rx',9,42), (20,141))
        self.assertEqual(m.change('rx',9,42,2), (5,141))
        self.assertEqual(m.change('rx',18,19), (0,10))


class UartTest(unittest.TestCase):
    def test_known_vectors(self):
        a, = decoded('F2A',Q).frames.values()
        b, = decoded('A2F',A).frames.values()
        self.assertEqual((a.count,b.count),(23,39))
        self.assertEqual(a.origin,b.origin)
        self.assertEqual(b.transmit-b.receive,17000)
        self.assertEqual(b.transmit,1798003090079757000)
        self.assertEqual(wire.crc16(b'123456789'),0xbb3d)

    def test_stuffed_and_mixed(self):
        t = 126000000
        x = wrap(bytes.fromhex('810000000e010800')+text_time(t))
        self.assertIn(b'\x7d\x5e',x)
        business = wrap(bytes.fromhex('81010000070104007d7e1111'))
        short = decoded('F2A', b'\x10\x11'+business+x)
        self.assertIsNone(short.frames[t*1000].prior_8ms_ns)
        d = wire.Direction('F2A')
        for j,block in enumerate((business,business,x)):
            start = [0, 9000000, 9500000][j]
            for i,val in enumerate(block):
                d.feed(start+i*BYTE_NS,start+(i+1)*BYTE_NS,val)
        d.finish()
        self.assertEqual(d.frames[t*1000].prior_8ms_ns,len(business)*BYTE_NS)
        self.assertEqual(short.stats['leading_partial_bytes'],2)
        self.assertEqual(d.stats['frames'],3)

    def test_detect_damage(self):
        for data in (Q[:-1], Q+Q, Q[:5]+Q, Q[:-1]+bytes([Q[-1]^2]), b'\x7e\x7d\xff'):
            with self.assertRaises(ValueError):
                decoded('F2A',data)
        with self.assertRaises(ValueError):
            decoded('A2F',Q)
        with self.assertRaises(ValueError):
            wire.Direction('F2A').feed(0,5,0x7e)

    def test_interleaved_replies_by_origin(self):
        t, r = 123456000, 1700000000000000
        q = b''
        a = b''
        for i in range(2):
            stamp = text_time(t+10000*i)
            q += wrap(bytes.fromhex('810000000e010800')+stamp)
            a = wrap(bytes.fromhex('810000000f011800')+text_time(r+i)+text_time(r+i-5)+stamp,0)+a
        queries = decoded('F2A',q)
        replies = decoded('A2F',a)
        self.assertNotEqual(list(queries.frames),list(replies.frames))
        for i,key in enumerate(queries.frames):
            self.assertEqual(replies.frames[key].transmit,(r+i)*1000)

    def test_interval_survives_mid_frame_stall(self):
        # A 3 ms stall occurs once the request is already on the line.
        d = wire.Direction('F2A')
        business = wrap(bytes.fromhex('81010000070104007d7e1111'))
        for start in (0, 2200000, 9400000):
            for i,v in enumerate(business):
                a = start+i*BYTE_NS
                d.feed(a,a+BYTE_NS,v)
        for i,v in enumerate(Q):
            a = 10000000+i*BYTE_NS + (3000000 if i>4 else 0)
            d.feed(a,a+BYTE_NS,v)
        d.finish()
        x, = d.frames.values()
        self.assertEqual(x.prior_8ms_ns,2*len(business)*BYTE_NS)
        self.assertEqual(x.end-x.start,len(Q)*BYTE_NS+3000000)

    def test_reversed_replies_keep_dds_order(self):
        # 1 ms between requests. The second response is processed first.
        # The DDS and wire streams both report this reversal.
        first, remote = 123456000, 1700000000000000
        points = [(first,remote+3000,4000), (first+1000,remote+2000,2000)]
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            with (d/'uart.csv').open('w',newline='') as f:
                w = csv.writer(f)
                w.writerow(wire.COLUMNS)
                for side,items in [('F2A',points),('A2F',points[::-1])]:
                    for u,r,_ in items:
                        if side == 'F2A':
                            frame = wrap(bytes.fromhex('810000000e010800')+text_time(u))
                            start = (u-first+100)*1000
                        else:
                            frame = wrap(bytes.fromhex('810000000f011800')+text_time(r)+
                                         text_time(r-5)+text_time(u),0)
                            start = (r-remote+100)*1000
                        for v in frame:
                            w.writerow((side,start,start+BYTE_NS,f'{v:02x}',0))
                            start += BYTE_NS
            with (d/'sync.csv').open('w',newline='') as f:
                w = csv.writer(f)
                w.writerow('order wall_ns mono_ns stamp remote observed estimated rtt protocol'.split())
                for i,(u,r,rtt) in enumerate(points[::-1],1):
                    observed = u+rtt//2-r
                    w.writerow((i,(r+2000)*1000,i*1000000,r+1100,r,observed,observed,rtt,2))
            meta = wire.analyze(d/'uart.csv',d/'sync.csv',d/'out',500,500)
            self.assertEqual((meta['dds_origin_reversals'],meta['reply_origin_reversals']),(1,1))
            rows = read_csv(d/'out/wire_pairs.csv')
            self.assertEqual([int(x['t0_ns']) for x in rows],[(first+1000)*1000,first*1000])
            self.assertEqual([x['order'] for x in rows],['1','2'])

    def test_random_clocks(self):
        rng = random.Random(3109)
        checked = 0
        for drift in (-499, -125, 0, 125, 499):
            for trial in range(25):
                vals, truth = [], []
                for i in range(12):
                    start = i*1000000000+1273
                    before,after,turn = (rng.randrange(0,8000000) for _ in range(3))
                    wire_ns = 697500+turn
                    end = start+before+wire_ns+after
                    def shifted(t):
                        return 775124556+t+t*drift//1000000+rng.randint(-499,499)
                    vals.append(dict(t0_ns=start,t3_floor_ns=end//1000*1000,
                                     req_start_ns=shifted(start+before),rep_end_ns=shifted(end-after)))
                    vals[-1]['on_wire_span_ns']=vals[-1]['rep_end_ns']-vals[-1]['req_start_ns']
                    truth.append((before,after))
                for x,(a,b) in zip(wire.constrain(vals),truth):
                    for k,v in (('fc_before',a),('fc_after',b),('residual',a+b)):
                        self.assertLessEqual(x[k+'_min_ns'],v)
                        self.assertGreaterEqual(x[k+'_max_ns'],v)
                    checked+=1
        self.assertEqual(checked,1500)

    def test_clock_jump_fails(self):
        data = [dict(t0_ns=t,t3_floor_ns=t+1000000,req_start_ns=t+d,
                     rep_end_ns=t+d+800000,on_wire_span_ns=800000)
                for t,d in [(0, 1000),(1000000000,200000000)]]
        with self.assertRaises(ValueError):
            wire.constrain(data)


def read_csv(file):
    with file.open(newline='') as f:
        return list(csv.DictReader(f))


def simulate(root, temp):
    """Inject known analyzer times into in-memory frames only.

    This intentionally assigns artificial line placement independent of Agent
    system time. It validates parsing and bounds, never physical timing.
    """
    ref = read_csv(root/'analysis/exchanges.csv')
    frames = read_csv(root/'client/transport.csv')
    wire.check(len(ref) == len(frames) == 151,'fixture size')
    cases = {}
    for name in analyze.LABELS:
        fake = temp/(name+'-simulated.csv')
        sync = root/('replay-'+name)/'sync.csv'
        output = temp/(name+'-test')
        truth = []
        with fake.open('x', newline='') as f:
            w = csv.writer(f)
            w.writerow(wire.COLUMNS)
            for index,(z,packet) in enumerate(zip(ref,frames,strict=True)):
                if z['window']!=name:
                    continue
                wire.check(int(packet['index'])==index,'fixture order')
                q,a = [bytes.fromhex(packet[k]) for k in ('synthetic_query_hex','synthetic_reply_hex')]
                origin = int(z['t0'])*1000
                turn = 95000+index*35
                spare = int(z['rtt'])*1000-(len(q)+len(a))*BYTE_NS-turn
                wire.check(spare>0, 'artificial span')
                early = spare*(index%9)//8
                truth.append((early, spare-early, turn))
                first = origin-8000000000000+early
                for direction,packet,at in (('F2A',q,first),('A2F',a,first+len(q)*BYTE_NS+turn)):
                    for byte in packet:
                        w.writerow((direction,at,at+BYTE_NS,f'{byte:02x}','0'))
                        at+=BYTE_NS
        meta = wire.analyze(fake,sync,output,500,500)
        cases[name]=meta['exchanges']
        for row, (u,v,t) in zip(read_csv(output/'wire_pairs.csv'),truth,strict=True):
            wire.check(int(row['turn_ns'])==t,'turn')
            for key,val in (('fc_before',u),('fc_after',v),('residual',u+v)):
                wire.check(int(row[key+'_min_ns'])<=val<=int(row[key+'_max_ns']),key)
        if name == 'a1':
            for error in ('missing','repeated','wrong_remote'):
                bad = temp/(error+'.csv')
                rows = read_csv(sync)
                if error=='missing':
                    rows.pop(4)
                elif error=='repeated':
                    rows.insert(4,rows[4])
                else:
                    rows[4]['remote']=str(int(rows[4]['remote'])+1)
                    rows[4]['observed']=str(int(rows[4]['observed'])-1)
                with bad.open('x',newline='') as f:
                    w = csv.DictWriter(f, fieldnames=rows[0].keys())
                    w.writeheader()
                    w.writerows(rows)
                try:
                    wire.analyze(fake,bad,temp/error,500,500)
                except ValueError:
                    pass
                else:
                    raise ValueError('incorrect pairing accepted '+error)
    return cases


if __name__ == '__main__':
    if len(sys.argv)>1 and not sys.argv[1].startswith('-'):
        BUNDLE = Path(sys.argv.pop(1)).resolve()
    outcome = unittest.main(exit=False,verbosity=2)
    if not outcome.result.wasSuccessful():
        sys.exit(1)
    if BUNDLE:
        with tempfile.TemporaryDirectory(prefix='serial-mock-') as d:
            print('Synthetic line pairs only',json.dumps(simulate(BUNDLE,Path(d))))

