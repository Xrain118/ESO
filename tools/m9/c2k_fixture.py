"""Publish only synthetic inputs and diagnostics in a private loopback namespace."""
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

from c2k_format import check, isolation, read_events, TICK, START, END


def main(recorder):
    isolation()  # Must precede importing/initializing ROS.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict

    def field_hash(message):
        # Fast CDR alignment bytes are unspecified. Compare every typed field, including NaNs.
        fields = json.dumps(message_to_ordereddict(message), separators=(',', ':'))
        return hashlib.sha256(fields.encode()).hexdigest()

    from eso_interfaces.msg import SafetyEvent
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from check_px4_dds_inputs import INPUTS, STATUS, PregmeStatus, px
    rclpy.init(args=[])
    node = rclpy.create_node('pregme_control', enable_rosout=False, start_parameter_services=False)
    paths = ['/fmu/out/'+k for k in INPUTS] + ['/fmu/out/timesync_status', STATUS,
                                              '/eso/pregme/safety_event']
    messages = [x[0]() for x in INPUTS.values()] + [px.TimesyncStatus(), PregmeStatus(), SafetyEvent()]
    pubs = [node.create_publisher(type(m), name, qos_profile_sensor_data if i < 9 else 10)
            for i, (m, name) in enumerate(zip(messages, paths))]
    messages[0].xy_valid = messages[0].z_valid = True
    messages[0].v_xy_valid = messages[0].v_z_valid = True
    messages[1].q[0] = 1.
    messages[3].arming_state = px.VehicleStatus.ARMING_STATE_DISARMED
    messages[4].torque_setpoint_achieved = messages[4].thrust_setpoint_achieved = True
    messages[5].yaw = float('nan')
    sync = messages[8]
    sync.estimated_offset = -1700000000000000
    sync.observed_offset = sync.estimated_offset + 350
    sync.round_trip_time = 800
    sent = defaultdict(list)
    child = subprocess.Popen([recorder, 'fixture', '6'])
    try:
        deadline = time.monotonic() + 1.7
        while not Path('fixture.now').exists() or not all(p.get_subscription_count() == 1 for p in pubs):
            check(child.poll() is None and time.monotonic() < deadline, 'recorder discovery')
            time.sleep(.01)
        start = time.monotonic()
        # Stop sync long enough for a timeout, then recover, change source and reacquire.
        stop = int(Path('fixture.now').read_text().split()[0])*1e-9 + 5.92
        for step in range(int((stop-start)/.02)):
            time.sleep(max(0., start + step*.02 - time.monotonic()))
            for i, (p, m) in enumerate(zip(pubs, messages)):
                if i == 8 and step not in (4, 20, 155, 170, 185, 200, 215, 240):
                    continue
                if i == 10 and step != 12:
                    continue
                if i == 3 and step % 10:
                    continue
                if i == 4 and 49 <= step < 70:
                    continue
                stamp = time.time_ns()//1000 - 3000
                m.timestamp = stamp
                if hasattr(m, 'timestamp_sample'):
                    m.timestamp_sample = stamp - 1300
                if i == 8:
                    m.remote_timestamp = stamp - 200
                    m.source_protocol = 1 if step == 185 else 2
                if i == 2 and step == 31:
                    m.timestamp_sample -= 300000
                if i == 6 and step == 33:
                    m.timestamp_sample = stamp+5
                if i == 7 and step == 35:
                    m.timestamp = stamp+500000
                if i == 1 and step == 37:
                    m.timestamp_sample = 0
                if i == 0 and step == 39:
                    m.timestamp_sample = last_pos
                if i == 0:
                    last_pos = m.timestamp_sample
                if i == 1 and step == 42:
                    m.timestamp_sample -= 40000
                if i == 3 and step == 50:
                    m.timestamp -= 280000
                if i == 3 and step == 220:
                    m.timestamp -= 500000
                if i == 10:
                    m.reason = 'K1 synthetic fixture only'
                    m.event_sequence = 41
                sent[i].append(field_hash(m))
                p.publish(m)
        check(child.wait(4) == 0, 'recorder failed')
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(5)
        node.destroy_node()
        rclpy.shutdown()

    data = Path('fixture/events.bin')
    seen, sources = defaultdict(list), defaultdict(set)
    counts = Counter()
    prev = 0
    for e in read_events(data):
        check(e.mono >= prev and abs(e.wall-time.time_ns()) < 15*10**9, 'clock units or order')
        prev = e.mono
        counts[e.channel] += 1
        if e.channel < TICK:
            seen[e.channel].append(field_hash(deserialize_message(
                e.payload, type(messages[e.channel]))))
            sources[e.channel].add(e.gid)
    Path('sent.json').write_text(json.dumps(sent))
    check(seen == sent, ('CDR or delivery mismatch', counts))
    check(counts[TICK] >= 298 and counts[START] == counts[END] == 1, counts)
    check(all(len(s) == 1 and bytes(24) not in s for s in sources.values()), 'GIDs')
    check(all(int(line.split()[3]) == 0 for line in Path('fixture/meta.txt').read_text().splitlines()
              if line.startswith('count ')), 'RMW losses')
    report = dict(counts=counts, exact_field_matches=sum(map(len, seen.values())), sha256=hashlib.sha256(
        data.read_bytes()).hexdigest(), domain=93, synthetic=True)
    Path('verified.json').write_text(json.dumps(report, indent=2))
    print(report)


if __name__ == '__main__':
    main(sys.argv[1])
