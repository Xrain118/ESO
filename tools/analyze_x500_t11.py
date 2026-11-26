"""Replay the T11 DDS recording and check normalized allocation limits and fades."""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def replay(directory):
    metrics = json.loads((directory / "metrics.json").read_text())
    if "done" not in metrics["phases"]:
        raise ValueError("flight did not complete")
    accepted = 0
    peak = [0.] * 4
    rate = [0.] * 4
    ramp_in, ramp_out = [], []
    limits = (0.012, 0.012, 0.010, 0.035)
    rates = (0.024, 0.024, 0.020, 0.070)
    previous = None
    flags = None
    entered = released = None
    latencies = {case: {} for case in metrics["faults"]}
    def fault_window(t):
        for name in latencies:
            start = metrics["phases"][name]
            if 0 <= t - start < 5e6:
                # Adjacent injections can be less than five seconds apart.
                if not any(start < later <= t for later in metrics["phases"].values()):
                    return name, (t - start) * 1e-6
        return None, None
    requests = 0
    expected = defaultdict(list)
    recorded = []
    mass = 2.0643 * (1.05 if "mass_bias" in metrics else 1.0)
    errors = Counter()
    switches = metrics["switches"]
    idle_exact = 0
    saturation_peak = 0.0
    saturation_duration = 0.0
    residual_since = None
    motor_samples = 0
    with sqlite3.connect(next((directory / "dds").glob("*.db3"))) as db:
        topics = {i: (n,get_message(t)) for i,n,t in db.execute("select id,name,type from topics")}
        for topic, data in db.execute("select topic_id,data from messages order by timestamp,id"):
            name, typ = topics[topic]
            if name not in ("/eso/pregme/status", "/fmu/out/vehicle_control_mode", "/fmu/in/pregme_correction",
                            "/fmu/out/pregme_allocation", "/fmu/out/actuator_motors",
                            "/fmu/out/control_allocator_status"):
                continue
            msg = deserialize_message(data, typ)
            if name == "/eso/pregme/status":
                case, elapsed = fault_window(msg.timestamp)
                if case and msg.requested_mode == 2 and msg.fault_flags & msg.FAULT_REENTRY_REQUIRED:
                    latencies[case].setdefault("gate_latched_s", elapsed)
                if not (msg.requested_mode == 2 and msg.output_enabled):
                    continue
                w,x,y,z = map(float,msg.attitude_wxyz)
                norm2 = w*w+x*x+y*y+z*z
                body_z = (2*(x*z+w*y)/norm2, 2*(y*z-w*x)/norm2, 1-2*(x*x+y*y)/norm2)
                along = sum(v*float(a) for v,a in zip(body_z,msg.position_eso_disturbance_hat_ned_m_s2))
                angular = msg.attitude_eso_disturbance_hat_frd_rad_s2
                delta = [-.35*j*float(a)/scale for j,a,scale in zip(
                    (.0239,.0238,.044),angular,(5.5,5.5,.72))] + [-.35*mass*along/27.8]
                key = min(msg.position_eso_timestamp_sample,msg.attitude_eso_timestamp_sample)
                expected[key].append(tuple(max(-k,min(k,v)) for v,k in zip(delta,limits)))
            elif name.endswith("control_mode"):
                flags = (msg.flag_control_position_enabled and msg.flag_control_velocity_enabled
                         and msg.flag_control_attitude_enabled and msg.flag_control_rates_enabled
                         and msg.flag_control_allocation_enabled)
            elif name.endswith("correction"):
                requests += 1
                recorded.append((msg.timestamp_sample, (*msg.torque_delta,msg.thrust_z_delta)))
                assert all(abs(v) <= lim + 1e-7 for v,lim in zip((*msg.torque_delta,msg.thrust_z_delta),limits))
            elif name.endswith("actuator_motors"):
                if all(math.isfinite(float(x)) for x in msg.control[:4]):
                    assert all(math.isnan(float(x)) for x in msg.control[4:])
                    motor_samples += 1
            elif name.endswith("allocator_status"):
                if 0 <= msg.timestamp - metrics["phases"].get("actuator_limit", 10**18) < 8e6:
                    residual = max(abs(float(x)) for x in (*msg.unallocated_thrust,*msg.unallocated_torque))
                    saturation_peak = max(saturation_peak, residual)
                    if residual > .05:
                        if residual_since is None:
                            residual_since = msg.timestamp
                        saturation_duration = max(saturation_duration, (msg.timestamp-residual_since)*1e-6)
                    else:
                        residual_since = None
            else:
                d = tuple(float(a-b) for a,b in zip(msg.final_torque,msg.native_torque)) + (
                    msg.final_thrust_z-msg.native_thrust_z,)
                if msg.accepting:
                    accepted += 1
                    if not (msg.eligible and flags):
                        errors["native_loops"] += 1
                for i,v in enumerate(d):
                    peak[i] = max(peak[i],abs(v))
                if previous:
                    old, last = previous
                    dt = (msg.timestamp-old.timestamp)*1e-6
                    assert dt > 0
                    if old.eligible and msg.eligible:
                        for i in range(4):
                            rate[i] = max(rate[i], abs(d[i]-last[i])/dt)
                    if old.blend == 0 and msg.blend > 0:
                        entered = old.timestamp
                    if entered is not None and msg.blend == 1:
                        ramp_in.append((msg.timestamp-entered)*1e-6)
                        entered = None
                    if old.blend == 1 and msg.blend < 1:
                        released = old.timestamp
                    if released is not None and msg.blend == 0:
                        ramp_out.append((msg.timestamp-released)*1e-6)
                        released = None
                if msg.blend == 0 and not msg.accepting and max(map(abs,d)) == 0:
                    idle_exact += 1
                    case, elapsed = fault_window(msg.timestamp)
                    if case:
                        latencies[case].setdefault("px4_zero_s", elapsed)
                previous = msg, d
    formula_error = [min(max(abs(x-y) for x,y in zip(v,candidate)) for candidate in expected[t])
                     for t,v in recorded if t in expected]
    assert len(formula_error) > .95 * requests and max(formula_error) < 1e-6
    assert not errors and accepted > 100 and requests > 100 and motor_samples > 100 and idle_exact > 100
    assert all(v <= lim + 1e-6 for v,lim in zip(peak,limits)), peak
    assert all(v <= lim + 0.0001 for v,lim in zip(rate,rates)), rate
    assert len(ramp_in) >= len(switches) and len(ramp_out) >= len(switches)
    assert all(.94 <= t <= 1.08 for t in ramp_in + ramp_out), (ramp_in,ramp_out)
    if "stock_mode2" in metrics:
        for case in ("stock","half_i"):
            on,off = (metrics[f"{case}_mode{i}"] for i in (2,0))
            assert on["rms_m"] <= off["rms_m"] + .06 and on["peak_m"] <= off["peak_m"] + .10
        assert saturation_duration >= .25 and saturation_peak > .05
        assert all("gate_latched_s" in t and "px4_zero_s" in t for t in latencies.values())
        assert set(metrics["faults"]) == {"imu_delay","reset_position","lost_requests","actuator_limit"}
    return dict(formula_samples=len(formula_error), max_formula_error=float(max(formula_error)),
                requests=requests, accepted_samples=accepted, four_motor_samples=motor_samples,
                zero_delta_samples=idle_exact, max_abs_delta=peak, max_delta_per_s=rate,
                fade_in_s=ramp_in, fade_out_s=ramp_out, saturation_peak=saturation_peak,
                sustained_residual_s=saturation_duration, fault_elapsed_s=latencies)


def plot_switch(directory, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    metrics = json.loads((directory / "metrics.json").read_text())
    switch = metrics["phases"]["stock_mode2_switch"]
    series = {"pregme_allocation": [], "actuator_motors": []}
    with sqlite3.connect(next((directory / "dds").glob("*.db3"))) as db:
        for topic in series:
            tid, typename = db.execute("select id,type from topics where name=?",
                                       ("/fmu/out/"+topic,)).fetchone()
            kind = get_message(typename)
            for data, in db.execute("select data from messages where topic_id=? order by timestamp", (tid,)):
                msg = deserialize_message(data, kind)
                t = (msg.timestamp-switch)*1e-6
                if -1 <= t <= 2:
                    row = ((msg.blend, msg.native_thrust_z, msg.final_thrust_z)
                           if topic == "pregme_allocation" else tuple(msg.control[:4]))
                    series[topic].append((t,*row))
    fig, axes = plt.subplots(3, 1, figsize=(8, 6), sharex=True, constrained_layout=True)
    t, blend, native, total = zip(*series["pregme_allocation"])
    axes[0].plot(t, blend, color="#256375")
    axes[0].set_ylabel("Blend")
    axes[1].plot(t,native,label="Native")
    axes[1].plot(t,total,label="To allocator")
    axes[1].set_ylabel("FRD thrust Z")
    motors = list(zip(*series["actuator_motors"]))
    for i, motor in enumerate(motors[1:], 1):
        axes[2].plot(motors[0], motor, linewidth=1, label=f"Motor {i}")
    axes[2].set_ylabel("Motor command")
    axes[2].set_xlabel("Seconds from mode 0 request")
    for ax in axes:
        ax.axvline(0, color="0.3", linestyle="--", linewidth=1)
        ax.grid(alpha=.18)
    axes[1].legend(ncol=2)
    axes[2].legend(ncol=4)
    fig.suptitle("x500 SITL  |  Return to native control under load")
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--plot", type=Path, help="save nominal mode-0 switch figure")
    args = parser.parse_args()
    print(json.dumps(replay(args.directory), indent=2))
    if args.plot:
        plot_switch(args.directory, args.plot)
