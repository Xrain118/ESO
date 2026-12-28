#!/usr/bin/env python3
"""Replay C2-I or validate C2-J only via run_c2i_offline.sh in private namespaces."""
import csv
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def isolation():
    net = os.readlink("/proc/self/ns/net")
    shm = str(os.stat("/dev/shm").st_dev)
    interfaces = [name for _, name in socket.if_nameindex()]
    check(os.environ.get("ROS_DOMAIN_ID") == "93" and os.environ.get("ROS_LOCALHOST_ONLY") == "1"
          and os.environ.get("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp"
          and interfaces == ["lo"] and net != os.environ["PARENT_NET"]
          and shm != os.environ["PARENT_SHM"] and os.geteuid() == 0,
          "Missing isolated environment. Use the wrapper.")
    return dict(interfaces=interfaces, domain=93, network=net, shm=shm,
                parent_network=os.environ["PARENT_NET"], parent_shm=os.environ["PARENT_SHM"])


if __name__ != "__main__":
    raise ImportError("Run using run_c2i_offline.sh")
scope = isolation()
guarded = os.environ.get("C2J_MODE") == "--c2j"
if guarded:
    import c2j_cases
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from eso_interfaces.msg import SafetyEvent
import px4_msgs.msg as px

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "tools"))
from check_px4_dds_inputs import INPUTS, OUTPUTS, STATUS, PregmeStatus

prefix = Path(sys.argv[1])
exe = prefix / "pregme_control/lib/pregme_control/pregme_control_node"
cfg = root / "config/px4_v118_readonly.yaml"
check(hashlib.sha256(cfg.read_bytes()).hexdigest() ==
      "2d381ccc2d8e4c16806836497b0fb7e678280d972c6b92d2dd7ba523ca40e4d1", "Unreviewed YAML")
check(px.VehicleStatus.MESSAGE_VERSION == 4 and px.VehicleLocalPosition.MESSAGE_VERSION == 1
      and b"PX4 v1.18 C1 read-only, control publishers disabled" in exe.read_bytes(), "Wrong build")
scope["exe_sha256"] = hashlib.sha256(exe.read_bytes()).hexdigest()
scope["source_guard"] = guarded
check(guarded == (b"dds_time_untrusted" in exe.read_bytes()), "Use --c2j only with guarded binary")
old, = json.loads(Path(sys.argv[2]).read_bytes())["anomalies"]
check(old["topic"] == "control_allocator_status" and old["run"] == "client"
      and 6e9 < old["gap_ns"] < 8e9 and old["step_us"] == 18334, "Wrong fixture")
names = list(INPUTS)
echo = [x[1] for x in INPUTS.values()]
frames, events, injections, cases, graphs, commands = [], [], [], [], [], []
phase = "start"
clock = time.monotonic_ns
start = clock()
us = lambda: time.time_ns() // 1000


def status(m):
    row = [phase, clock(), m.timestamp, m.requested_mode, m.active_mode, int(m.output_enabled),
           int(m.offboard_preparing), int(m.input_valid), m.validity_flags, m.fault_flags,
           m.reset_count, m.reset_reason_flags, *(getattr(m, k) for k in echo),
           *m.thrust_setpoint_frd, *m.torque_setpoint_frd]
    frames.append(row)
    check(not any(row[3:7] + row[20:]), "Unexpected mode, preparation or output")


def event(m):
    events.append([phase, clock(), m.timestamp, m.event_sequence, m.source, m.fault_flags,
                   m.reset_count, m.reset_reason_flags, m.requested_mode, m.active_mode])
    check(m.active_mode == m.requested_mode == 0, "Unsafe event")


def graph():
    ctrl = [k for k, _ in node.get_topic_names_and_types()
            if k.startswith("/fmu/in/") and node.count_publishers(k)]
    graphs.append([clock(), phase, node.count_publishers(STATUS),
                   node.get_node_names().count("pregme_control"), ctrl])
    check(not ctrl and not commands and graphs[-1][2:4] == [1, 1], "Unexpected ROS graph")


sync_rows = []
next_sync = 0


def send_sync(mode):
    global next_sync
    m = px.TimesyncStatus()
    m.source_protocol = m.SOURCE_PROTOCOL_MAVLINK if mode == "mavlink" else m.SOURCE_PROTOCOL_DDS
    m.remote_timestamp = us() - 1500 - (7000000 if mode == "stale_sync" else 0)
    m.timestamp = m.remote_timestamp + 500
    m.round_trip_time = 12000 if mode == "bad_rtt" else 1000
    m.estimated_offset = -1_700_000_000_000_000
    m.observed_offset = m.estimated_offset + (12000 if mode == "bad_offset" else 0)
    sync_rows.append([phase, clock(), mode, m.source_protocol, m.timestamp, m.remote_timestamp,
                      m.round_trip_time, m.estimated_offset, m.observed_offset])
    sync_pub.publish(m)
    next_sync = clock() + 1_000_000_000


def send(j, stamp, new_publication=False):
    m = msgs[j]
    m.timestamp = stamp
    if hasattr(m, "timestamp_sample"):
        m.timestamp_sample = stamp
        if new_publication:
            m.timestamp = us()
    injections.append([phase, clock(), us(), j, stamp, int(alloc.torque_setpoint_achieved)])
    if guarded:
        injections[-1].append(m.timestamp)
    pubs[j].publish(m)


def run(label, duration, skip=(), special=None, offset_us=0, sync="periodic", new_publication=False):
    """Use live elapsed time, including timeout tests. Never publish to a control topic."""
    global phase
    phase = label
    start_i = len(frames)
    t = clock()
    stop = t + round(duration * 1e9)
    due = t
    tick = 0
    while clock() < stop:
        now = clock()
        if now >= due:
            if guarded and sync != "off" and (
                    now >= next_sync if sync == "periodic" else tick == 0):
                send_sync(sync)
            for j in range(8):
                if j not in skip and tick % (2, 2, 1, 50, 2, 2, 1, 1)[j] == 0:
                    send(j, us() + offset_us, new_publication)
            if special:
                j, value, repeated = special
                if not tick or repeated:
                    send(j, value)
            due = max(due + 10_000_000, now + 1_000_000)
            tick += 1
            if tick % 25 == 0:
                graph()
        rclpy.spin_once(node, timeout_sec=max(0., (min(stop, due)-clock())/1e9))
    graph()
    rows = frames[start_i:]
    check(proc.poll() is None and rows and (clock()-rows[-1][1]) < 200_000_000, "Lost ESO")
    cases.append(dict(case=label, frames=len(rows), input_valid=sum(r[7] for r in rows),
                      faults=sorted({r[9] for r in rows}), end_fault=rows[-1][9],
                      end_validity=rows[-1][8], resets=rows[-1][10],
                      observed_ms=round((clock()-t)/1e6, 3)))
    return rows


def healthy(label, duration=.32):
    rows = run(label, duration)
    check(all(r[7:10] == [1, 255, 0] for r in rows[-4:]), "No healthy recovery " + label)
    return rows[-1]


def exercise():
    # All sources are valid but already old on first contact. No connection to a vehicle.
    cold = run("cold_all_stale", .36, offset_us=-round(old["reader_age_ns"]/1000))
    cases[-1]["all_old_accepted"] = sum(r[7] and min(r[2]-s for s in r[12:20]) > 6_000_000
                                         for r in cold)
    if guarded:
        check(len(cold) >= 10 and all(not r[7] and not r[8] and not any(r[12:20]) for r in cold)
              and cold[-1][9] & 64, "Cold stale sample admitted")
    prev = healthy("healthy", .6)
    for label, value, fault in (("duplicate", prev[16], 32), ("zero", 0, 64),
                                ("regression", None, 64)):
        target = prev[16]-10000 if value is None else value
        rows = run(label, .39, skip=(4,), special=(4, target, label == "duplicate"))
        check(rows[-1][16] == prev[16] and not rows[-1][7] and rows[-1][9] & fault
              and rows[-1][9] & 32, label + " did not expire")
        if label == "duplicate":
            check(not any(r[9] & 64 for r in rows), "Duplicate treated as regression")
        prev = healthy("recover_" + label)
    rows = run("status_regression", .18, skip=tuple(range(8)),
               special=(3, prev[15]-50000, False))
    check(any(r[9] & 64 and r[11] & 32 and r[10] == prev[10]+1 and r[8] == 8 and not r[7]
              for r in rows), "Missing PX4 epoch handling")
    healthy("recover_epoch")
    for j in range(5):
        rows = run("timeout_" + names[j], INPUTS[names[j]][2] + .14, skip=(j,))
        check(rows[-1][9] == (2 << j) and not rows[-1][7], names[j] + " timeout not seen")
        healthy("recover_" + names[j])
    # Keep the other seven channels fresh. Only the allocator has a real ~6.95 s gap.
    # Rebase the two source stamps together, preserving the exact recorded increment.
    payload = old["payload"]
    for label in ("H_invalid", "H_toggle_only", "valid_zero_residual_a", "valid_zero_residual_b"):
        healthy("before_" + label, .29)
        # Stop the normal allocator first to ensure the last fresh stamp precedes this one.
        run("settle_" + label, .06, skip=(4,))
        first = us() - round(old["previous_age_ns"]/1000)
        stall = run("gap_" + label, old["gap_ns"]/1e9, skip=(4,), special=(4, first, False))
        check(stall[-1][16] == first and stall[-1][9] == 32, "Incomplete gap " + label)
        alloc.torque_setpoint_achieved = label != "H_invalid"
        alloc.thrust_setpoint_achieved = bool(payload[1])
        alloc.handled_motor_failure_mask, alloc.motor_stop_mask = payload[2:4]
        alloc.actuator_group_preflight_check_active = bool(payload[4])
        alloc.unallocated_thrust = payload[5:8] if label.startswith("H_") else [0.0]*3
        alloc.unallocated_torque = payload[8:11] if label.startswith("H_") else [0.0]*3
        sample = first + old["step_us"]
        rows = run(label, .42, skip=(4,), special=(4, sample, False))
        shot, = [r for r in injections if r[0] == label and r[3] == 4]
        matched = [r for r in rows if r[16] == sample]
        valid = [r for r in matched if r[7]]
        if guarded:
            # A rejected packet must leave the *previous* echo untouched. Also
            # require an explicit timestamp fault so silent loss cannot pass.
            check(len(rows) >= 15 and not matched and all(
                r[16] == first and not r[7] and not (r[8] & 16) and (r[9] & 32) for r in rows)
                and all(r[9] & 64 for r in rows[-8:]), "Old allocation not rejected: " + label)
        else:
            check(len(matched) > 5 and rows[-1][9] & 32 and not rows[-1][7], "No echo/timeout")
        cases[-1].update(stamp=sample, stamp_step_us=sample-first,
                         injected_age_ms=(shot[2]-sample)/1000, matched=len(matched),
                         accepted=len(valid),
                         first_valid_ms=(valid[0][1]-shot[1])/1e6 if valid else None,
                         last_valid_ms=(valid[-1][1]-shot[1])/1e6 if valid else None,
                         first_allocator_fault_ms=next(((r[1]-shot[1])/1e6 for r in matched if r[9] & 32), None),
                         time_fault=sum(bool(r[9] & 64) for r in rows))
        print(json.dumps(cases[-1]), flush=True)
        if label == "H_invalid":
            check(not valid and not any(r[8] & 16 for r in matched), "Invalid allocation accepted")
        alloc.torque_setpoint_achieved = True
        alloc.unallocated_torque = alloc.unallocated_thrust = [0.0]*3
    healthy("final")


def table(name, header, rows):
    with Path(name + ".csv").open("x", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


rclpy.init(args=[])
node = rclpy.create_node("c2i_private_inputs", enable_rosout=False, start_parameter_services=False)
node.create_subscription(PregmeStatus, STATUS, status, 50)
node.create_subscription(SafetyEvent, "/eso/pregme/safety_event", event, 50)
for key, cls in OUTPUTS.items():
    node.create_subscription(cls, "/fmu/in/"+key, lambda m: commands.append(type(m).__name__), qos)
pubs = [node.create_publisher(cls, "/fmu/out/"+k, qos) for k, (cls, _, _) in INPUTS.items()]
if guarded:
    sync_pub = node.create_publisher(px.TimesyncStatus, "/fmu/out/timesync_status", qos)
msgs = [cls() for cls, _, _ in INPUTS.values()]
pos, att, gyro, vehicle, alloc, ref, thrust, torque = msgs
pos.xy_valid = pos.z_valid = pos.v_xy_valid = pos.v_z_valid = True
att.q = [1., 0., 0., 0.]
vehicle.arming_state = vehicle.ARMING_STATE_DISARMED
alloc.thrust_setpoint_achieved = alloc.torque_setpoint_achieved = True
with open("node.log", "x") as log:
    proc = subprocess.Popen([str(exe), "--ros-args", "--params-file", str(cfg)],
                            stdout=log, stderr=subprocess.STDOUT)
    try:
        expected = ["pregme_control"]
        if os.environ.get("C2I_SECOND_PROBE") == "1":
            expected.insert(0, "c2i_writer_probe")
        scope["expected_subscribers"] = expected
        until = clock() + 6_000_000_000
        while clock() < until:
            rclpy.spin_once(node, timeout_sec=.02)
            clock_ready = not guarded or sync_pub.get_subscription_count() == 1
            if len(frames) >= 10 and clock_ready and all(
                sorted(s.node_name for s in node.get_subscriptions_info_by_topic("/fmu/out/"+k))
                == expected for k in names):
                break
        else:
            raise RuntimeError("Missing isolated subscriptions")
        graph()
        if guarded:
            c2j_cases.establish(run, check)
        exercise()
        if guarded:
            c2j_cases.exercise(names, run, healthy, check, us)
            control, = [c for c in cases if c["case"] == "healthy_control"]
            check(control["input_valid"] == control["frames"] >= 90,
                  "Fresh control not continuously valid")
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        table("frames", "case take_ns status_us requested active output preparing input_valid validity fault resets reason".split()
              + echo + "thx thy thz tqx tqy tqz".split(), frames)
        table("events", "case take_ns status_us sequence source fault resets reason requested active".split(), events)
        header = "case send_ns wall_us index stamp_us torque_ok".split()
        if guarded:
            header.append("publication_us")
            table("sync", "case send_ns mode protocol stamp remote rtt estimated observed".split(), sync_rows)
        table("injections", header, injections)
        table("graph", "take_ns case writers nodes control_writers".split(), graphs)
check(proc.returncode == 0 and not commands, "Nonzero return or command")
report = dict(scope=scope, frames=len(frames), events=len(events), graph_checks=len(graphs),
              commands=commands, cases=cases, status_period_max_ms=max(
                  (b[1]-a[1])/1e6 for a,b in zip(frames, frames[1:])))
report["stale_protection"] = ("FAIL" if any(
    c.get("accepted") or c.get("all_old_accepted") for c in cases) else "NO_FALSE_VALID_OBSERVED")
with open("summary.json", "x") as f:
    json.dump(report, f, indent=2, allow_nan=False)
    f.write("\n")
print(report["stale_protection"], len(frames), "Mode 0 statuses")
check(not guarded or report["stale_protection"] != "FAIL", "Stale input protection failed")
