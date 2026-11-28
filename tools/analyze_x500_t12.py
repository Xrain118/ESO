"""Replay one x500 T12 flight. All joins use PX4 simulation/sample time."""
import argparse
from bisect import bisect_right
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import sqlite3

from x500_recovery import native_sample, recovery

import numpy as np
import yaml
from eso_interfaces.msg import PregmeStatus
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

IN = "/fmu/in/"
OUT = "/fmu/out/"
STATUS = "/eso/pregme/status"


def read_bag(path):
    stream = defaultdict(list)
    with sqlite3.connect(f"file:{path}?mode=ro", uri=True) as db:
        topics = {i: (name, get_message(typ)) for i, name, typ in db.execute(
            "select id,name,type from topics")}
        for tid, blob in db.execute("select topic_id,data from messages order by timestamp,id"):
            name, typ = topics[tid]
            if name != "/clock":
                stream[name].append(deserialize_message(blob, typ))
    return stream


def matrix_from_rotors(params):
    # PX4 vertical multirotor effectiveness, then its pseudoinverse column scaling.
    rows = []
    for i in range(4):
        x, y, km, ct = (params[f"CA_ROTOR{i}_{key}"] for key in ("PX", "PY", "KM", "CT"))
        rows.append(np.array([-y, x, km, -1.0]) * ct)
    mix = np.linalg.inv(np.array(rows).T)
    rp = max(np.linalg.norm(col) / np.sqrt(np.count_nonzero(abs(col) > .001) / 2)
             for col in mix[:, :2].T)
    mix /= [rp, rp, np.max(mix[:, 2]), np.mean(abs(mix[:, 3]))]
    mix[abs(mix) < .001] = 0
    return mix


def verify_ownership(graph, fault):
    for phase in ("before_takeover", "active"):
        rows = graph[phase]
        for topic in ("offboard_control_mode", "vehicle_thrust_setpoint", "vehicle_torque_setpoint"):
            expected = "pregme_sitl_probe" if ((fault == "drop_thrust" and topic == "vehicle_thrust_setpoint") or (fault == "drop_torque" and topic == "vehicle_torque_setpoint")) else "pregme_control"
            assert [e["node"] for e in rows[topic]] == [expected]
            assert rows[topic] == graph["before_takeover"][topic]
        if fault in ("drop_thrust", "drop_torque"):
            assert [e["node"] for e in rows["intended_" + fault.removeprefix("drop_")]] == ["pregme_control"]
        assert not any(rows[t] for t in ("actuator_motors", "actuator_servos", "pregme_correction"))


def check_output(pairs, by_sample, cfg, demand_rows=None):
    # Order the vector as [roll, pitch, yaw, positive collective] for this calculation.
    scales = np.array([*cfg["torque_nm_per_unit"], cfg["thrust_n_per_unit"]])
    limits = np.array([*cfg["torque_limit"], cfg["thrust_limit"]])
    rates = np.array([*cfg["torque_rate_per_s"], cfg["thrust_rate_per_s"]])
    previous = np.zeros(4)
    old_stamp = None
    peak, peak_rate = previous.copy(), previous.copy()
    error = 0.
    matched = ramp = capped = 0
    clipped_axes = np.zeros(4, dtype=int)
    for stamp, thrust, torque in pairs:
        v = np.array([*torque.xyz, -thrust.xyz[2]], dtype=float)
        assert np.isfinite(v).all() and thrust.xyz[0] == thrust.xyz[1] == 0
        assert 0 <= v[3] and np.all(abs(v) <= limits + 1e-6)
        assert sum(abs(v[:3])) <= min(v[3],1.-v[3]) + 1e-6
        dt = cfg.get("minimum_period_s", .001) if old_stamp is None else (stamp-old_stamp)*1e-6
        assert dt > 0
        peak = np.maximum(peak,abs(v))
        peak_rate = np.maximum(peak_rate,abs(v-previous)/dt)
        if stamp in by_sample:
            row = by_sample[stamp]
            np.testing.assert_array_equal(row.torque_setpoint_frd, torque.xyz)
            np.testing.assert_array_equal(row.thrust_setpoint_frd, thrust.xyz)
            assert row.reference_timestamp == stamp
            assert min(row.position_envelope_margin_m) > 0 and min(row.attitude_envelope_margin) > 0
        if demand_rows is not None or stamp in by_sample:
            if demand_rows is not None:
                row = demand_rows[stamp]
                demand = np.array([*row.torque_frd_nm, np.linalg.norm(row.force_ned_n)]) / scales
            else:
                row = by_sample[stamp]
                demand = np.array([*row.torque_demand_frd_nm, np.linalg.norm(
                    np.asarray(row.thrust_demand_ned_n, dtype=float))]) / scales
            assert np.isfinite(demand).all()
            target = np.clip(demand, -limits, limits)
            s = sum(abs(target[:3]))
            if s > min(target[3], 1.-target[3]):
                target[:3] *= min(target[3], 1.-target[3])/s
            seconds = max(abs(target-previous)/rates)
            fraction = min(1.,dt/seconds) if seconds > 0 else 1.
            error = max(error, float(max(abs(previous+fraction*(target-previous)-v))))
            clipped_axes += abs(demand) > limits
            capped += int(np.any(abs(demand) > limits))
            ramp += int(fraction < 1)
            matched += 1
        previous, old_stamp = v, stamp
    assert matched >= .98 * len(pairs) and error < 2e-6 and ramp > 10, (matched,error,ramp)
    assert np.all(peak_rate < rates + 1e-4), peak_rate
    return dict(formula_samples=matched, max_normalization_error=error,
                demand_clipped_samples=capped, clipped_by_axis=clipped_axes.tolist(), slew_limited_samples=ramp,
                peak_torque_xyz_collective=peak.tolist(), peak_rate_per_s=peak_rate.tolist())


def check_limit_diagnostics(rows, pairs, cfg, expect_stop):
    """Independently reconstruct every limiter, using only recorded physical demands and sent history."""
    stamps = [r.timestamp_sample for r in rows]
    assert rows and stamps == sorted(set(stamps))
    sent = {stamp: [*torque.xyz, -thrust.xyz[2]] for stamp, thrust, torque in pairs}
    assert [r.timestamp_sample for r in rows if r.sent] == list(sent)
    scale = np.array([*cfg["torque_nm_per_unit"], cfg["thrust_n_per_unit"]])
    limit = np.array([*cfg["torque_limit"], cfg["thrust_limit"]])
    rates = np.array([*cfg["torque_rate_per_s"], cfg["thrust_rate_per_s"]])
    threshold = cfg["clip_duration_ms"] * 1000
    since = [None] * 5
    previous = np.zeros(4)
    last_stamp = None
    rejected = []
    longest = [0] * 5
    for row in rows:
        stamp = row.timestamp_sample
        raw = np.array([*row.torque_frd_nm, np.linalg.norm(row.force_ned_n)]) / scale
        np.testing.assert_allclose(row.raw, raw, atol=1e-12, rtol=1e-12)
        target = np.clip(raw, -limit, limit)
        headroom = min(target[3], 1-target[3])
        total = sum(abs(target[:3]))
        flags = sum(1 << i for i in range(4) if abs(raw[i]) > limit[i])
        if total > headroom:
            flags |= row.HEADROOM
            target[:3] *= headroom / total
        dt = cfg.get("minimum_period_s", .001) if last_stamp is None else (stamp-last_stamp)*1e-6
        needed = max(abs(target-previous) / rates)
        if needed > dt:
            flags |= row.SLEW
            target = previous + dt/needed * (target-previous)
        assert flags == row.flags
        np.testing.assert_allclose(row.candidate, target, atol=1e-7, rtol=0)
        sustained = 0
        for i in range(5):
            if flags & (1 << i):
                if since[i] is None:
                    since[i] = stamp
                age = stamp - since[i]
                longest[i] = max(longest[i], age)
                if age >= threshold:
                    sustained |= 1 << i
            else:
                since[i] = None
        assert row.sustained == sustained and row.sent == (sustained == 0)
        if row.sent:
            np.testing.assert_array_equal(row.candidate, sent[stamp])
            previous = np.array(sent[stamp])
        else:
            rejected.append(stamp)
        last_stamp = stamp
    assert rejected == ([rows[-1].timestamp_sample] if expect_stop else [])
    return dict(limit_samples=len(rows), longest_clip_us=longest, rejected_samples=rejected,
                sustained_mask=rows[-1].sustained)


def replay(directory, require_recovery=False):
    flight = json.loads((directory/"flight.json").read_text())
    fault, phases = flight["fault"], flight["phases_us"]
    verify_ownership(flight["publishers"], fault)
    raw_profile = yaml.safe_load((directory/"profile.yaml").read_text())["pregme_control"]["ros__parameters"]
    cfg = raw_profile["full_control"]
    expected_profile_hash = None
    if isinstance(raw_profile.get("fixture"), dict) and raw_profile["fixture"].get("parameter_set_sha256", "none") != "none":
        from profile_hash import compute_profile_hash
        expected_profile_hash = compute_profile_hash(raw_profile)
        assert expected_profile_hash == (
            raw_profile["fixture"]["parameter_set_sha256"],
            raw_profile["fixture"]["watermark"],
        ), "T12 profile.yaml fixture hash or watermark mismatch"
    params = {k:float(v) for k,v in (line.split() for line in (directory/"px4_params.txt").read_text().splitlines())}
    assert [params[k] for k in ("SYS_AUTOSTART","CA_AIRFRAME","CA_ROTOR_COUNT","CA_METHOD","CA_PGM_PAIR")] == [4001,0,4,2,1]
    assert params["COM_OBL_RC_ACT"] == 4 and params["COM_OF_LOSS_T"] == .5
    bag = next((directory/"dds").glob("*.db3"))
    data = read_bag(bag)
    wire = {x.timestamp_sample:x for x in data[IN+"vehicle_thrust_setpoint"]}
    thrust_source = "/pregme_test/intended_thrust" if fault == "drop_thrust" else IN+"vehicle_thrust_setpoint"
    thrust = {x.timestamp_sample:x for x in data[thrust_source]}
    assert len(thrust) == len(data[thrust_source])
    wire_torque = {x.timestamp_sample:x for x in data[IN+"vehicle_torque_setpoint"]}
    torques = data["/pregme_test/intended_torque" if fault == "drop_torque" else IN+"vehicle_torque_setpoint"]
    keys = [x.timestamp_sample for x in torques]
    assert keys and sorted(thrust) == keys and len(set(keys)) == len(keys)
    # The wall timer can revisit the same angular sample; only new PX4 samples drive a command.
    tight = fault == "sustained_clipping"
    if not tight:
        assert keys[-1] - keys[0] >= 18_900_000
    assert max(np.diff(keys)) <= cfg["maximum_period_s"] * 1e6
    pairs = [(stamp, thrust[stamp], torque) for stamp,torque in zip(keys,torques)]
    assert all(t.timestamp == q.timestamp for _,t,q in pairs)
    assert all(q.timestamp_sample <= q.timestamp + 16000 for q in torques)
    status = [s for s in data[STATUS] if s.active_mode == 3 and s.output_enabled]
    if expected_profile_hash is not None:
        assert data[STATUS] and all(
            (s.parameter_set_sha256, s.fixture_watermark) == expected_profile_hash
            for s in data[STATUS]
        ), "PregmeStatus parameter_set_sha256 did not match profile.yaml"
    by_sample = {s.angular_velocity_timestamp_sample:s for s in status}
    timing_contract = "input_match_tolerance_us" in cfg or bool(data["/eso/pregme/full_pairing"])
    if timing_contract:
        # Per-control demand telemetry is independent of the status publication rate.
        by_limits = {m.timestamp_sample:m for m in data["/eso/pregme/full_limits"] if m.sent}
        output = check_output(pairs, by_sample, cfg, by_limits)
        from analyze_x500_pairing import check_pairing
        output.update(check_pairing(data, keys, cfg.get("input_match_tolerance_us", 60000),
                                    minimum_integrations=0 if tight else 100))
    else:
        output = check_output(pairs, by_sample, cfg)
    if data.get("/eso/pregme/full_trace_v2"):
        from analyze_full_trace import verify_full_trace_v2
        output.update(verify_full_trace_v2(data["/eso/pregme/full_trace_v2"], cfg, expected_mode=3, sent_keys=keys))
        assert status and all(
            s.position_eso_timestamp_sample > 0 and s.attitude_eso_timestamp_sample > 0
            for s in status
        ), "Active mode-3 PregmeStatus missing ESO sample timestamps"
    if "clip_duration_ms" in cfg:
        output.update(check_limit_diagnostics(data["/eso/pregme/full_limits"], pairs, cfg, tight))
    if cfg["thrust_limit"] == .734 and not tight:
        assert output["clipped_by_axis"][3] > 0 and sum(output["clipped_by_axis"][:3]) > 0
    first, last = torques[0].timestamp, torques[-1].timestamp
    heartbeat = data[IN+"offboard_control_mode"]
    assert all(m.thrust_and_torque and not any([m.position,m.velocity,m.acceleration,m.attitude,
                                               m.body_rate,m.direct_actuator]) for m in heartbeat)
    assert first - heartbeat[0].timestamp > 1_000_000
    # Correlate the live ROS graph with the command, the firmware's two setpoint mirrors,
    # the actual allocation input and actuator output. DDS output mirrors are rate-limited.
    commands = {s: q for s,_,q in pairs}
    flags = data[OUT+"vehicle_control_mode"]
    times = [f.timestamp for f in flags]
    for q in torques:
        ix = bisect_right(times, q.timestamp) - 1
        assert ix >= 0
        f = flags[ix]
        assert f.flag_control_allocation_enabled and f.flag_control_offboard_enabled
        assert not any([f.flag_control_position_enabled,f.flag_control_velocity_enabled,
                        f.flag_control_attitude_enabled,f.flag_control_rates_enabled])
    def during(messages, end=last):
        return [m for m in messages if first <= m.timestamp <= end]

    good = during(data[OUT+"pregme_allocation"], phases["stopped"]-1)
    good = [m for m in good if m.timestamp_sample >= keys[0]]
    assert all(m.timestamp_sample in wire and m.timestamp_sample in commands for m in good)
    assert len(good) >= .85 * min(len(wire), len(wire_torque))
    motors = {m.timestamp_sample:m for m in during(data[OUT+"actuator_motors"],phases["stopped"]-1)}
    mix = matrix_from_rotors(params)
    motor_errors, outputs = [], []
    for a in good:
        s = a.timestamp_sample
        assert not a.accepting and a.blend == 0
        assert list(a.final_torque) == list(commands[s].xyz) == list(a.native_torque)
        assert a.final_thrust_z == wire[s].xyz[2] == a.native_thrust_z
        if s in motors:
            motor = np.asarray(motors[s].control, dtype=float)
            assert np.isfinite(motor[:4]).all() and np.isnan(motor[4:]).all()
            assert np.all((0 <= motor[:4]) & (motor[:4] <= 1))
            outputs.append(motor[:4])
            if fault not in ("actuator_limit", "held_thrust_authority") or a.timestamp < phases["injection"]:
                expect = mix @ np.array([*a.final_torque, a.final_thrust_z])
                motor_errors.append(float(max(abs(motor[:4]-expect))))
    assert len(outputs) >= .9 * len(good) and max(motor_errors) < 3e-5, (len(outputs), max(motor_errors))
    for topic,source in (("vehicle_torque_setpoint",wire_torque),("vehicle_thrust_setpoint",wire)):
        mirror = during(data[OUT+topic],last)
        selected = [m for m in mirror if m.timestamp_sample >= keys[0]]
        assert len(selected) >= .85 * len(source)
        assert all(m.timestamp_sample in source and list(m.xyz) == list(source[m.timestamp_sample].xyz) for m in selected)

    raw = data[OUT+"control_allocator_status"]
    def residual(m):
        return float(max(abs(v) for v in (*m.unallocated_thrust,*m.unallocated_torque)))
    healthy_until = phases["stopped"] if tight else phases["injection"] - 1
    nominal = [residual(m) for m in during(raw,healthy_until)]
    assert len(nominal) > (1 if tight else 500) and max(nominal) < .005
    expected_flag = {"drop_position":2,"reset_position":128,"saturation":32,"envelope":2097152,
                     "drop_thrust":32,"drop_torque":32,"actuator_limit":32,"held_thrust_authority":32,"sustained_clipping":PregmeStatus.FAULT_SUSTAINED_CONTROL_CLIPPING}[fault]
    if timing_contract and fault in ("drop_thrust", "drop_torque", "drop_position"):
        expected_flag = PregmeStatus.FAULT_OBSERVER_TIMING
    events = data["/eso/pregme/safety_event"]
    stopped = next(e for e in events if e.timestamp >= phases.get("injection", first)-16000 and
                   e.requested_mode == 3 and e.fault_flags & expected_flag and e.fault_flags & 1048576)
    if "clip_duration_ms" in cfg:
        boundary = next(s for s in data[STATUS] if s.timestamp == stopped.timestamp and
                        s.fault_flags == stopped.fault_flags)
        if tight:
            assert boundary.angular_velocity_timestamp_sample == output["rejected_samples"][0]
            assert boundary.fault_flags == boundary.FAULT_SUSTAINED_CONTROL_CLIPPING | boundary.FAULT_REENTRY_REQUIRED
            age = boundary.angular_velocity_timestamp_sample - boundary.local_position_timestamp_sample
            assert abs(age) <= 50_000 and boundary.validity_flags & 0x1f == 0x1f
            output["trigger_position_age_us"] = age
        if fault in ("actuator_limit", "held_thrust_authority"):
            assert boundary.fault_flags & boundary.FAULT_SUSTAINED_ALLOCATION_RESIDUAL
            assert not boundary.fault_flags & boundary.FAULT_SUSTAINED_CONTROL_CLIPPING
    assert last <= stopped.timestamp and heartbeat[-1].timestamp <= stopped.timestamp
    assert all(s.active_mode != 3 and not s.output_enabled for s in data[STATUS] if s.timestamp >= stopped.timestamp)
    vehicles = data[OUT+"vehicle_status_v1"]
    landing = next(m for m in vehicles if m.timestamp >= stopped.timestamp and m.nav_state == m.NAVIGATION_STATE_AUTO_LAND)
    assert any(m.timestamp >= landing.timestamp and m.arming_state != m.ARMING_STATE_ARMED for m in vehicles)
    assert 0 < landing.timestamp-last < 1_500_000
    if fault in ("drop_thrust", "drop_torque"):
        broken = wire if fault == "drop_thrust" else wire_torque
        if timing_contract:
            assert len(keys) > len(broken) and keys[-1] > max(broken)
            assert not any(m.timestamp_sample > max(broken) for m in good)
        else:
            assert len(keys)-len(broken) >= 15 and keys[-1]-max(broken) > 250000
    duration = 0.
    if fault in ("saturation","actuator_limit","held_thrust_authority"):
        feed = data["/pregme_test/allocator"] if fault == "saturation" else raw
        begin = None
        for m in during(feed,stopped.timestamp):
            if m.timestamp >= phases["injection"]-16000 and residual(m) > .05:
                if begin is None:
                    begin = m.timestamp
                duration = max(duration,(m.timestamp-begin)*1e-6)
            else:
                begin = None
        assert duration >= .24, duration  # last DDS observation before the 250 ms control tick
    before = [s for s in status if s.timestamp <= phases.get("injection", healthy_until)][-1]
    fault_start = (output["rejected_samples"][0] - max(output["longest_clip_us"]) if tight
                   else phases.get("load", phases["injection"]))
    if tight:
        output["clip_start_sample_us"] = fault_start
        output["stop_status_us"] = stopped.timestamp
        output["last_sent_thrust_z"] = float(before.thrust_setpoint_frd[2])
    else:
        output["hover_thrust_z"] = float(before.thrust_setpoint_frd[2])
    if require_recovery or flight.get("recovery_contract") or fault == "held_thrust_authority":
        from x500_t13_scenario import digest
        metadata = json.loads((directory / "ulog_params.json").read_text())
        if metadata["source_ulg_sha256"] != digest(directory / "px4.ulg"):
            raise ValueError("ULog digest mismatch")
        if fault == "held_thrust_authority":
            delay = phases["restore"] - phases["load"]
            if not (1_350_000 <= delay <= 1_380_000 and phases["stopped"] < phases["restore"]):
                raise ValueError("Missing fixed-duration post-latch fault")
            for i in range(4):
                changes = [(t, v) for t, name, v in metadata["changes"] if name == f"CA_R{i}_SLEW"]
                prior_limits = [v for t, v in changes if t <= phases["load"]]
                if not prior_limits or prior_limits[-1] != 30 or not any(
                        v == 0 and phases["restore"] <= t < phases["disarmed"] for t, v in changes):
                    raise ValueError(f"Missing motor {i} limit and release evidence")
        disarm = next(m.timestamp for m in vehicles if m.timestamp >= landing.timestamp
                      and m.arming_state != m.ARMING_STATE_ARMED)
        with np.load(directory / "truth.npz") as truth:
            result = recovery(truth, phases["active"], fault_start, disarm)
        result["first_native_us"] = native_sample(data, stopped.timestamp)
        result["lock_us"] = stopped.timestamp
        result["last_command_us"] = last
        result["last_heartbeat_us"] = heartbeat[-1].timestamp
        result["disarmed_us"] = disarm
        result["last_research_allocation_us"] = good[-1].timestamp
        result["auto_land_us"] = landing.timestamp
        if "denied_airborne" in phases:
            for label in ("missing", "stale", "airborne"):
                end = phases["denied_" + label]
                samples = [s for s in data[STATUS] if end - 220000 <= s.timestamp < end]
                if not samples or samples[-1].timestamp - samples[0].timestamp < 180000 or any(s.offboard_preparing or s.output_enabled or
                        not s.fault_flags & s.FAULT_GROUND_ADMISSION for s in samples):
                    raise ValueError(f"Missing ground admission rejection for {label}")
            if min(first, heartbeat[0].timestamp) < phases["denied_airborne"]:
                raise ValueError("Premature research heartbeat or setpoint")
        injection = flight.get("handover_injection")
        if injection:
            intended = data["/pregme_test/land_request"]
            delivered = [m for m in data[IN + "vehicle_command"] if m.command == m.VEHICLE_CMD_NAV_LAND]
            if len(intended) != 1 or len(delivered) != int(injection == "late"):
                raise ValueError("Unexpected handover request count")
            if injection == "late" and phases["delayed_land_forwarded"] < landing.timestamp:
                raise ValueError("Late delivery preceded native landing")
            if injection == "reject" and not any(m.command == intended[0].command and
                    m.target_component == intended[0].source_component and
                    m.result == m.VEHICLE_CMD_RESULT_DENIED for m in data[OUT + "vehicle_command_ack"]):
                raise ValueError("Injected rejection missing from DDS")

        if result["first_native_us"] >= disarm or not all(result[k] for k in ("remained_upright", "upright_landing")):
            raise ValueError(f"Post-fault acceptance failed: {result}")
        output["recovery"] = result
    return dict(fault=fault, commands=len(pairs), wire_thrust=len(wire), allocation_samples=len(good),
                motor_samples=len(outputs), motor_reconstruction_max_error=max(motor_errors),
                residual_nominal_max=max(nominal), residual_raw_max=max(map(residual,during(raw,stopped.timestamp))),
                significant_residual_observed_s=duration, fault_reason=stopped.reason,
                fault_to_stop_ms=(stopped.timestamp-fault_start)*1e-3,
                last_command_to_land_mode_ms=(landing.timestamp-last)*1e-3,
                terminal_error_ned_m=(np.array(before.position_ned)-before.reference_position_ned).tolist(),
                envelope_min_m=float(min(min(s.position_envelope_margin_m) for s in status)),
                envelope_min_q=float(min(min(s.attitude_envelope_margin) for s in status)),
                bag_sha256=hashlib.sha256(bag.read_bytes()).hexdigest(), **output)


def plot_flight(directory, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    flight = json.loads((directory / "flight.json").read_text())
    phase = flight["phases_us"]
    origin = phase["active"]
    def seconds(rows):
        return [(m.timestamp - origin) * 1e-6 for m in rows]

    bag = read_bag(next((directory / "dds").glob("*.db3")))
    fig, ax = plt.subplots(5, 1, figsize=(9, 9), sharex=True, constrained_layout=True)
    status = [m for m in bag[STATUS] if m.active_mode == 3 and m.output_enabled]
    t = seconds(status)
    error = np.array([m.position_ned for m in status]) - [m.reference_position_ned for m in status]
    ax[0].plot(t, error)
    ax[0].set_ylabel("N/E/D error (m)")
    cfg = yaml.safe_load((directory/"profile.yaml").read_text())["pregme_control"]["ros__parameters"]["full_control"]
    ax[1].plot(t, [np.linalg.norm(m.thrust_demand_ned_n)/cfg["thrust_n_per_unit"] for m in status], label="Demand")
    ax[1].plot(t, [-m.thrust_setpoint_frd[2] for m in status], label="Sent")
    ax[1].axhline(cfg["thrust_limit"], lw=.7, ls=":", color="0.4")
    ax[1].set_ylabel("Collective (norm.)")
    ax[1].legend(loc="upper left", ncol=2)
    ax[2].plot(t,[m.torque_setpoint_frd for m in status])
    ax[2].set_ylabel("FRD torque (norm.)")
    for topic, style in ((OUT+"control_allocator_status","-"),("/pregme_test/allocator",":")):
        rows = bag[topic]
        ax[3].plot(seconds(rows),[max(abs(x) for x in (*m.unallocated_thrust,*m.unallocated_torque))
                                  for m in rows],style,label="PX4" if style=="-" else "Test relay")
    ax[3].axhline(.05,lw=.7,ls="--",color="0.4")
    ax[3].set_ylabel("Residual (norm.)")
    ax[3].legend(loc="upper left", ncol=2)
    motors = bag[OUT+"actuator_motors"]
    ax[4].plot(seconds(motors),[m.control[:4] for m in motors])
    ax[4].set_ylabel("Motors 1–4")
    ax[4].set_xlabel("PX4 simulation time from takeover (s)")
    for a in ax:
        for key, color in (("injection","#92491b"),("stopped","#a02020"),("land_mode","#27614f")):
            if key not in phase:
                continue
            a.axvline((phase[key]-origin)*1e-6,color=color,ls="--",lw=.8)
        a.grid(alpha=.2)
    sha = hashlib.sha256((directory/"profile.yaml").read_bytes()).hexdigest()[:12]
    fig.suptitle(f"gz_x500  |  mode 3  |  {directory.name}  |  PX4 54f0455ffc + T11/T12  |  profile {sha}"
                 "\nDashed event markers: fault (brown), output stop (red), Auto Land (green)", fontsize=11)
    fig.savefig(output, dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--plot", type=Path, help="write the command and fallback timeline")
    parser.add_argument("--require-recovery", action="store_true")
    args = parser.parse_args()
    metrics = replay(args.directory, args.require_recovery)
    if "recovery" not in metrics:
        import sys
        print("Historical T12 contract only: no post-fault acceptance evidence", file=sys.stderr)
    print(json.dumps(metrics, indent=2, allow_nan=False))
    if args.plot:
        plot_flight(args.directory, args.plot)
