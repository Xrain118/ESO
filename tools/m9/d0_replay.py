"""Private loopback ROS integration. Only run through run_d0.sh."""
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

from c2k_format import isolation

if __name__ != '__main__' or not __debug__:
    raise RuntimeError('Use run_d0.sh without Python optimization')
isolation()
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from profile_hash import hardware_digest
from check_px4_dds_inputs import INPUTS, OUTPUTS, STATUS, PregmeStatus
from px4_msgs.msg import TimesyncStatus
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically

install = Path(sys.argv[1])
build = install.parent / 'build/pregme_control'
hw = install / 'pregme_control/lib/pregme_control/pregme_hardware_shadow'
trace = sys.argv[3] if len(sys.argv) == 4 else None
assert trace in (None, 'normal', 'faults', 'disabled')
exe = build / ('d41_synthetic_only' if trace and trace != 'disabled' else 'd0_synthetic_only')
template = install / 'eso_bringup/share/eso_bringup/config/px4_v118_shadow.yaml'
assert list(template.parent.glob('*.yaml')) == [template]
assert not any(install.rglob('d0_synthetic_only'))
old, = json.loads(Path(sys.argv[2]).read_bytes())['anomalies']
assert old['topic'] == 'control_allocator_status' and old['step_us'] == 18334
age = round(old['reader_age_ns']/1000)
audit = Path('publishers.log').resolve()
env = dict(os.environ, LD_PRELOAD=str(build/'libd0_audit.so'), D0_AUDIT=str(audit))
assert Path(env['LD_PRELOAD']).is_file()
config = yaml.safe_load(template.read_text())['pregme_control']['ros__parameters']
profile = config['hardware']
profile.update(identity='synthetic_test_only', source='D0 host test', accuracy='synthetic only',
               version='test-1', mass_kg=1.7, diagonal_m=.45, cg_frd_m=[.001, -.002, .003],
               inertia_cg_frd_kg_m2=[.012, .001, 0., .001, .014, 0., 0., 0., .022],
               thrust_n_per_unit=34., torque_nm_per_unit=[1., 1., .4],
               position_alpha=[1.]*3, attitude_alpha=[1.]*3, position_epsilon=[.5]*3,
               attitude_epsilon=[.4]*3, w=.5, d=2.)


def fixture(name, **updates):
    h = dict(profile, **updates)
    h['parameter_set_sha256'] = hardware_digest(h)
    p = Path(name + '.yaml')
    p.write_text(yaml.safe_dump({'pregme_control': {'ros__parameters': dict(config, hardware=h)}}))
    return p


def command(binary, cfg, *options):
    return [binary, '--ros-args', '--params-file', cfg, *options]


synthetic = fixture('synthetic')
rejections = []
def reject(binary, cfg, *options):
    bad = subprocess.run(command(binary, cfg, *options), env=env, capture_output=True,
                         text=True, timeout=4)
    assert bad.returncode == 2 and 'D0 rejected:' in bad.stderr, (options, bad)
    rejections.append([binary.name, cfg.name, *options, bad.stderr.strip()])
    Path('reject.json').write_text(json.dumps(rejections, indent=2))


for arg in ('mode:=1', 'mode:=2', 'mode:=3', 'mode:=-1', 'enable_control_output:=true',
            'use_sim_time:=true', 'allow_placeholder_in_sitl:=true', 'bounded.enabled:=true',
            'full_control.enabled:=true'):
    reject(hw, template, '-p', arg)
reject(hw, template, '-r', '/eso/pregme/status:=/fmu/in/forbidden')
reject(hw, template, '-p', 'hardware.mass_kg:=1.7')
reject(hw, synthetic)
reject(hw, synthetic, '-p', 'hardware.identity:=measured_frd')
reject(exe, synthetic, '-p', 'hardware.mass_kg:=1.8')
assert 'SHA-256' in rejections[-1][-1]
for k, v in [('diagonal_m', 0.), ('mass_kg', -1.), ('source', 'unset'), ('accuracy', ''),
             ('version', 'unset'), ('w', 0.), ('thrust_n_per_unit', 0.),
             ('torque_nm_per_unit', [1., 0., .4]), ('position_epsilon', [1.]*3),
             ('cg_frd_m', [0., 0.]), ('input_timeout_us', 200001), ('min_dt_us', 60000),
             ('match_tolerance_us', 150001), ('inertia_cg_frd_kg_m2', [0.]*9),
             ('inertia_cg_frd_kg_m2', [.01, .001, 0., 0., .01, 0., 0., 0., .01]),
             ('inertia_cg_frd_kg_m2', [.01, 0., 0., 0., .01, 0., 0., 0., .04])]:
    reject(exe, fixture('bad'+str(len(rejections)), **{k: v}))
assert not audit.exists() or not audit.read_text(), 'publisher created before config rejection'

rclpy.init(args=[])
node = rclpy.create_node('d0_inject')
frames, commands, checks, cases, sent = [], [], [], [], [set() for _ in INPUTS]
node.create_subscription(PregmeStatus, STATUS, frames.append, 100)
for name, cls in OUTPUTS.items():
    node.create_subscription(cls, '/fmu/in/'+name, commands.append, qos_profile_sensor_data)
pubs = [node.create_publisher(cls, '/fmu/out/'+name, qos_profile_sensor_data)
        for name, (cls, _, _) in INPUTS.items()]
data = [cls() for cls, _, _ in INPUTS.values()]
pos, att, gyro, status, alloc, ref, thrust, torque = data
pos.xy_valid = pos.z_valid = pos.v_xy_valid = pos.v_z_valid = True
att.q = [1., 0., 0., 0.]
status.arming_state = status.ARMING_STATE_DISARMED
alloc.thrust_setpoint_achieved = alloc.torque_setpoint_achieved = True
thrust.xyz = [0., 0., -.5]
torque.xyz = [.1, 0., 0.]
sync_pub = node.create_publisher(TimesyncStatus, '/fmu/out/timesync_status', qos_profile_sensor_data)
client = node.create_client(SetParametersAtomically, '/pregme_control/set_parameters_atomically')
injections = open('injections.csv', 'w')
print('wall_us,stream,stamp,publication,regular', file=injections)
next_sync = 0
us = lambda: time.time_ns()//1000


def graph():
    writers = [k for k, _ in node.get_topic_names_and_types()
               if k.startswith('/fmu/in/') and node.count_publishers(k)]
    checks.append([us(), writers, len(commands)])
    assert not writers and not commands


def change(expected, **values):
    req = SetParametersAtomically.Request(parameters=[
        Parameter(k, value=v).to_parameter_msg() for k, v in values.items()])
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    assert future.done() and future.result().result.successful == expected, values


def sync(rtt=1000):
    global next_sync
    m = TimesyncStatus()
    m.source_protocol = m.SOURCE_PROTOCOL_DDS
    m.estimated_offset = m.observed_offset = -1_700_000_000_000_000
    m.round_trip_time = rtt
    m.remote_timestamp = us()-1500
    m.timestamp = m.remote_timestamp+500
    sync_pub.publish(m)
    next_sync = time.monotonic()+.25


def send(i, stamp, publication=None, good=True):
    m = data[i]
    m.timestamp = publication or stamp
    if hasattr(m, 'timestamp_sample'):
        m.timestamp_sample = stamp
    if good:
        sent[i].add(stamp)
    print(us(), i, stamp, m.timestamp, int(good), sep=',', file=injections)
    pubs[i].publish(m)


def pump(label, seconds, skip=(), witness=True, repeat=None):
    start = len(frames)
    due = time.monotonic()
    end = due + seconds
    tick = 0
    while time.monotonic() < end:
        now = time.monotonic()
        if now >= due:
            if witness and now >= next_sync:
                sync()
            stamp = us()-1000
            for i in [3, 4, 5, 1, 6, 7, 0, 2]:
                if i not in skip and not tick % (2, 2, 1, 50, 2, 2, 1, 1)[i]:
                    send(i, stamp)
            if repeat:
                send(*repeat, good=False)
            if tick % 5 == 0:
                graph()
            tick += 1
            due = max(due+.01, now+.002)
        rclpy.spin_once(node, timeout_sec=max(0., min(end, due)-time.monotonic()))
    rows = frames[start:]
    assert proc.poll() is None and rows, (label, proc.poll())
    m = rows[-1]
    cases.append(dict(case=label, frames=len(rows), valid=sum(x.input_valid for x in rows),
                      end_fault=m.fault_flags, mask=m.validity_flags, count=m.eso_update_count,
                      pos=m.position_eso_timestamp_sample, att=m.attitude_eso_timestamp_sample))
    Path('cases.json').write_text(json.dumps(cases, indent=2))
    return rows


def healthy(label, seconds=.28):
    rows = pump(label, seconds)
    for m in rows[-4:]:
        assert m.active_mode == 1 and m.input_valid and m.validity_flags == 255, cases[-1]
        assert m.position_eso_status == m.attitude_eso_status == 1, cases[-1]
        assert m.position_eso_dt_s > 0 and m.attitude_eso_dt_s > 0
    return rows[-1]


def invalid(rows, flag):
    for m in rows[-3:]:
        assert not m.input_valid and m.fault_flags & flag, cases[-1]
        assert not m.position_eso_timestamp_sample and not m.attitude_eso_timestamp_sample
    assert rows[-1].eso_update_count == rows[-3].eso_update_count, cases[-1]


def initialization(label):
    # Restore complete gate coverage, then emit exactly one new measurement per
    # channel after the new wrench/orientation histories have been populated.
    pump(label+'_prime', .05, (0, 2))
    before = frames[-1].eso_update_count
    stamp = us()-1000
    send(0, stamp)
    send(2, stamp)
    m = pump(label+'_first', .04, (0, 2))[-1]
    assert m.position_eso_timestamp_sample == m.attitude_eso_timestamp_sample == stamp, cases[-1]
    assert m.position_eso_status == m.attitude_eso_status == 0, cases[-1]
    assert m.eso_update_count == before and m.position_eso_dt_s == m.attitude_eso_dt_s == 0


def exercise():
    assert client.wait_for_service(timeout_sec=5)
    for v in (2, 3, -1):
        change(False, mode=v)
    change(False, enable_control_output=True)
    change(False, mode=1, enable_control_output=True)
    change(False, **{'hardware.mass_kg': 1.8})
    change(False, use_sim_time=True)
    native = pump('default_native', 1.2)
    assert all(x.active_mode == 0 and not x.eso_update_count for x in native)
    assert native[-1].input_valid
    assert all(p.get_subscription_count() == 1 for p in pubs + [sync_pub])
    change(True, mode=1)
    m = healthy('disarmed_2Hz', 1.65)
    assert all(x.input_valid for x in frames[-60:])
    assert abs(m.position_eso_h_v_ned_m_s[2]) > 1e-5 and abs(m.attitude_eso_h_omega_frd_rad_s[1]) > 1e-5
    change(True, mode=0)
    native = pump('back_native', .18)
    assert not native[-1].position_eso_timestamp_sample and not native[-1].attitude_eso_timestamp_sample
    change(True, mode=1)
    invalid(pump('no_previous_torque', .18, (7,)), 8192)
    initialization('switch')
    healthy('new_session')
    for i in range(8):
        future = us()+7000000
        invalid(pump('future_'+str(i), .14, (i,), repeat=(i, future)), 64)
        assert getattr(frames[-1], list(INPUTS.values())[i][1]) != future
        healthy('after_future_'+str(i))
    invalid(pump('old_allocator', .16, (4,), repeat=(4, us()-age)), 64)
    healthy('after_old')
    invalid(pump('old_sample_new_publish', .16, (6,), repeat=(6, us()-age, us())), 64)
    healthy('after_old_thrust')
    invalid(pump('regression', .12, (7,), repeat=(7, torque.timestamp_sample-5000)), 64)
    healthy('after_regression')
    invalid(pump('duplicate_timeout', .31, (2,), repeat=(2, gyro.timestamp_sample)), 8)
    healthy('after_duplicate')
    invalid(pump('status_timeout', .91, (3,)), 16)
    healthy('after_status')
    invalid(pump('torque_gap', .31, (7,)), 8192)
    initialization('gap')
    healthy('after_gap')
    for obj, name, bad, flag in [(att, 'q', [0.]*4, 4), (alloc, 'motor_stop_mask', 1, 32),
                                 (alloc, 'torque_setpoint_achieved', False, 32),
                                 (alloc, 'actuator_group_preflight_check_active', True, 32),
                                 (status, 'failsafe', True, 524288),
                                 (thrust, 'xyz', [0., 0., float('nan')], 4096)]:
        original = getattr(obj, name)
        setattr(obj, name, bad)
        invalid(pump(name, .15), flag)
        setattr(obj, name, original)
        healthy('recover_'+name)
    att.quat_reset_counter += 1
    assert any(m.fault_flags & 128 for m in pump('ekf_reset', .13))
    healthy('after_reset')
    invalid(pump('lost_sync', 2.76, witness=False), 64)
    sync()
    invalid(pump('one_witness', .18, witness=False), 64)
    sync()
    invalid(pump('pre_epoch_status', .14, (3,), repeat=(3, us()-450000)), 64)
    healthy('reacquired')
    sync(10304)
    invalid(pump('K1_high_rtt', .18, witness=False), 64)
    healthy('after_bad_rtt', .85)
    send(3, status.timestamp-5000, good=False)
    invalid(pump('commander_regression', .16, witness=False), 64)
    healthy('after_epoch', .86)


def trace_exercise():
    if trace == 'faults':
        exercise()
        # Pair candidates are fresh but the preceding measurement is over 50 ms old.
        pump('dt_gap', .075, (0, 2))
        recovery = pump('dt_recovery', .4)
        assert any(m.fault_flags & 134217728 for m in recovery)
        healthy('after_dt')
        # A current torque replaces the last held torque. No gyro refresh until
        # the held input expires, while the latest gyro itself is still fresh.
        pump('lag_torque', .045, (7,))
        held = pump('held_expires', .125, (2,))
        assert any(m.fault_flags & 134217728 for m in held)
        healthy('after_held')
    else:
        assert client.wait_for_service(timeout_sec=5)
        pump('cold_native', 1.2)
        change(True, mode=1)
        pos.vx, pos.vy, pos.vz = .23, -.1, .13
        gyro.xyz = [.06, -.04, .03]
        att.q = [.996, .045, -.06, .018]
        torque.xyz = [.04, -.07, .08]
        healthy('normal', 5.)
    # End with a timer sample spanning the last update, not an inferred endpoint.
    pump('drain', .055, (0, 2))


if trace:
    env.update(LD_PRELOAD=str(build/'libd41_lifecycle.so'),
               D41_LIFE=str(Path('life.csv').resolve()), D41_FILE=str(Path('events.bin').resolve()))
graph()
with open('node.log', 'w') as log:
    proc = subprocess.Popen(command(exe, synthetic), env=env, stdout=log, stderr=log)
    try:
        trace_exercise() if trace else exercise()
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        graph()
        injections.close()
        node.destroy_node()
        rclpy.shutdown()
assert proc.returncode == 0
Path('graph.json').write_text(json.dumps(checks))
lines = audit.read_text().splitlines()
assert [x for x in lines if x.startswith('create ')] == ['create '+STATUS]
for line in lines[1:]:
    action, topic, stamp, active, requested, *fields = line.split()
    assert action == 'publish' and topic == STATUS
    assert active == requested and active in ('0', '1') and not any(map(float, fields[:8]))
    valid, count, faults, p, f, q, a, tau = map(int, fields[8:])
    if active == '0' or not valid or faults:
        assert not any((p, f, q, a, tau))
    for i, sample, measurement in [(0, p, p), (1, q, p), (6, f, p), (2, a, a), (7, tau, a)]:
        if measurement:
            assert sample in sent[i] and 0 <= measurement - sample <= 60000
            assert 0 <= int(stamp) - sample <= 150000
assert len(lines)-1 >= len(frames)
for m in frames:
    assert m.has_placeholder and m.fixture_id == 'synthetic_test_only'
    assert m.parameter_set_sha256 == hardware_digest(profile)
    assert all(map(math.isfinite, (*m.position_eso_h_v_ned_m_s, *m.attitude_eso_h_omega_frd_rad_s)))
result = dict(scope='offline synthetic only', stages=len(cases), startup_rejected=len(rejections),
              runtime_rejected=7 if trace in (None, 'faults') else 0, graph_checks=len(checks), status_sent=len(lines)-1,
              status_received=len(frames), commands=len(commands), control_publishers=0,
              position_integrated=len({x.position_eso_timestamp_sample for x in frames if x.position_eso_dt_s}),
              attitude_integrated=len({x.attitude_eso_timestamp_sample for x in frames if x.attitude_eso_dt_s}),
              updates=frames[-1].eso_update_count, profile_sha256=hardware_digest(profile),
              sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (exe, hw, audit)})
assert min(result['position_integrated'], result['attitude_integrated']) > 50
Path('summary.json').write_text(json.dumps(result, indent=2)+'\n')
print(json.dumps(result))
