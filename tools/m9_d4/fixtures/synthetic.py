"""Independent artificial two-channel recording. Never used as flight evidence."""

import yaml
from tools.calibration import logs
from ..contract import (
    A,
    CHANNELS,
    F,
    H,
    PRIMARY,
    Q,
    R,
    ROOT,
    S,
    T,
    V,
    VECTORS,
    W,
    Y,
    load,
    np,
    profile,
    save,
    sha,
    tab,
    write,
)

BASE = 1_000_000
ZERO = [0.0, 0.0, 0.0]
PARAM = load(ROOT / "tools/calibration/fixtures/test_only.json")
PARAM["parameter_set_sha256"] = profile.digest(PARAM)


def status(t=BASE, mode=1):
    h = PARAM
    r = dict(
        topic=H,
        timestamp=t,
        active_mode=mode,
        requested_mode=mode,
        output_enabled=0,
        offboard_preparing=0,
        thrust_setpoint_frd=ZERO,
        torque_setpoint_frd=ZERO,
        native_thrust_setpoint_frd=[0.0, 0.0, -0.5],
        native_torque_setpoint_frd=ZERO,
        input_valid=1,
        validity_flags=255,
        fault_flags=0,
        reset_count=0,
        reset_reason_flags=0,
        eso_update_count=0,
        eso_fault_count=0,
        shadow_status_interval_ns=20000000,
        fixture_id=h["identity"],
        parameter_set_sha256=h["parameter_set_sha256"],
        fixture_watermark="synthetic_test_only:test-1:" + h["parameter_set_sha256"][:12],
        has_placeholder=1,
        identity=h["identity"],
    )
    for ch in CHANNELS:
        pre = ch + "_eso_"
        r.update({pre + k: ZERO for k in VECTORS[ch]})
        r.update({pre + "timestamp_sample": 0, pre + "dt_s": 0.0, pre + "status": 7})
    for k in ("position_eso_thrust", "position_eso_attitude", "attitude_eso_torque"):
        r[k + "_timestamp_sample"] = 0
    return r


def sync(t, **kw):
    return (
        dict(
            topic=Y,
            timestamp=t,
            wall_us=t,
            steady_us=t,
            remote_timestamp=t,
            source_protocol=2,
            observed_offset=-500000,
            estimated_offset=-500000,
            round_trip_time=9999,
        )
        | kw
    )


def raw(k, t):
    r = dict(topic=k, timestamp=t, steady_us=t, wall_us=t)
    if k in PRIMARY:
        r["timestamp_sample"] = t
    if k in (R, V):
        r.update({j: 0.0 for j in ("x", "y", "z", "vx", "vy", "vz")})
    if k == V:
        r.update(
            xy_valid=1,
            z_valid=1,
            v_xy_valid=1,
            v_z_valid=1,
            xy_reset_counter=0,
            z_reset_counter=0,
            vxy_reset_counter=0,
            vz_reset_counter=0,
        )
    if k == Q:
        r.update(q=[1.0, 0.0, 0.0, 0.0], quat_reset_counter=0)
    if k in (W, T, F):
        r["xyz"] = [0.0, 0.0, -0.5] if k == F else ZERO
    if k == S:
        r.update(failsafe=0, arming_state=1)
    if k == A:
        r.update(
            torque_setpoint_achieved=1,
            thrust_setpoint_achieved=1,
            unallocated_thrust=ZERO,
            unallocated_torque=ZERO,
            motor_stop_mask=0,
            handled_motor_failure_mask=0,
            actuator_group_preflight_check_active=0,
        )
    if k == R:
        r.update(acceleration=ZERO, yaw=0.0, yawspeed=0.0)
    return r


def fixture(dst):
    dst.mkdir(parents=True)
    config = dict(mode=0, hardware=PARAM, use_sim_time=False, enable_control_output=False)
    write(dst / "P1.yaml", yaml.safe_dump({"pregme_control": {"ros__parameters": config}}))
    rows = []

    def add(r, decision, epoch=1, mode=1):
        t = r["timestamp"]
        rows.append(
            dict(
                r,
                seq=len(rows) + 1,
                decision=decision,
                epoch=epoch,
                session="fixture",
                mode=mode,
                wall_us=t,
                steady_us=t,
                identity="synthetic_test_only",
            )
        )

    add(sync(BASE), "pending", 0, 0)
    add(sync(BASE + 100000), "trusted", 1, 0)
    t = BASE + 110000
    add(dict(topic="mode", timestamp=t), "mode")
    for k in (V, Q, W, S, A, R, F, T):
        add(raw(k, t), "accepted")
    old = {}
    count = 0
    for i in range(112):
        u = t + 20000 * (i + 1)
        if i == 60:
            add(sync(u), "trusted")
        for k in (Q, F, T, S, A, R):
            add(raw(k, u), "accepted")
        stat = status(u)
        for ch, k in zip(CHANNELS, (V, W)):
            y = np.zeros(3)
            known = np.array([0.0, 0.0, 9.80665 - 17 / 1.7]) if k == V else y
            state, inn, dist = logs.step(PARAM, ch, old.get(k), u, y, known)
            count += int(i > 0)
            add(
                dict(
                    raw(k, u),
                    used_us=[u] * (2 if k == V else 1),
                    held_us=[u - 20000] * (3 if k == V else 2) if i else [],
                    dt_s=0.02 if i else 0.0,
                    integrated=int(i > 0),
                    known=known,
                    h_before=old[k][1] if i else [],
                    held_known=known if i else [],
                    h_after=state,
                    innovation=inn,
                    disturbance=dist,
                    update_count=count,
                    budget_us=([150000] * (3 if k == V else 2))
                    + ([130000] * (3 if k == V else 2) if i else []),
                ),
                "integrated" if i else "initialized",
            )
            old[k] = (u, state, y, known, None)
            pre = ch + "_eso_"
            for key, value in zip(VECTORS[ch], (state, inn, dist)):
                stat[pre + key] = value.astype("f").tolist()
            stat[pre + "timestamp_sample"] = u
            stat[pre + "dt_s"] = 0.02 if i else 0.0
            stat[pre + "status"] = int(i > 0)
        for k in ("position_eso_thrust", "position_eso_attitude", "attitude_eso_torque"):
            stat[k + "_timestamp_sample"] = u
        stat.update(eso_update_count=count, shadow_status_interval_ns=20000000 if i else 0)
        add(stat, "tick")
    tab(dst / "events.csv", rows)
    tab(dst / "status.csv", [r for r in rows if r["topic"] == H])
    save(
        dst / "evidence.json",
        dict(
            identity="synthetic_test_only",
            session="fixture",
            domain="agent_us",
            same_process=True,
            last_seq=len(rows),
            sha256={"events.csv": sha(dst / "events.csv")},
            process_start_us=BASE,
            process_end_us=u + 1,
            lifecycle_complete=True,
            publishers=[dict(publisher="eso", topic="/eso/pregme/status", event="create")],
        ),
    )
    tab(dst / "phases.csv", [dict(phase="人工静态", start_us=t, end_us=u + 1, domain="agent_us")])
    return rows
