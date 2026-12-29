"""Synthetic read-only measurements. Importing this module does not initialize DDS."""
import json
from math import cos, sin, nan, pi
from struct import pack

from tools.flight_recorder.topics import PX4, STATUS, EVENT, classes

TYPES = classes()
RATES = {"/fmu/out/" + k: v[1] for k, v in PX4.items()}
RATES.update({STATUS: 50, EVENT: 1, "/fmu/out/vehicle_gps_position": 10,
              "/fmu/out/sensor_combined": 200})
HZ = 200
DURATION = 32
T0 = 1_798_345_615_000_000  # synthetic Agent clock, us
BOOT = 63_000_000  # synthetic PX4 uptime at t=0, us


def state(t):
    """One cancelled arm and two sorties. All quantities are invented test signals."""
    s = (t-4) % 14 if t >= 4 else -1
    armed = 2 <= t < 3 or 0 <= s < 12
    flying = 1 <= s < 11
    h = max(0., min(2., s-1, 11-s))
    climb = 1. if 1 <= s < 3 else -1. if 9 <= s < 11 else 0.
    angle = min(2*pi, max(0., (s-5)*pi/2))
    moving = 5 <= s < 9
    w = pi/2 if moving else 0.
    x, y = 1.-cos(angle), .65*sin(angle)
    vx, vy = w*sin(angle), .65*w*cos(angle)
    if flying:
        h += .008*sin(4*t)
        climb += .032*cos(4*t)
    roll, pitch, yaw = -.1*sin(angle), .08*sin(2*angle), .2*sin(angle)
    cr, cp, cy = (cos(a/2) for a in (roll, pitch, yaw))
    sr, sp, sy = (sin(a/2) for a in (roll, pitch, yaw))
    q = [cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy]
    omega = [-.1*w*cos(angle), .16*w*cos(2*angle), .2*w*cos(angle)]
    thrust = .48+.03*climb+.01*sin(8*t) if flying else .05 if armed else 0.
    torque = [v*.08 for v in omega]
    return armed, flying, [x, y, -h], [vx, vy, -climb], q, omega, thrust, torque


def messages(i, wall_us, base_us=T0):
    """Yield a single 5 ms tick of real Humble message classes."""
    t = i/HZ
    stamp = wall_us-3000-int(150*sin(7*t))
    armed, air, pos, vel, q, omega, thrust, torque = state(t)
    valid = t >= 1.5
    achieved = t >= 1.25
    fault = (0 if valid else 2) | (0 if achieved else 32)
    for topic, cls in TYPES.items():
        if i % (HZ // RATES[topic]):
            continue
        name = topic.split("/")[-1]
        sample = stamp-1200
        fields = {}
        if name == "vehicle_local_position_v1":
            fields.update(x=pos[0], y=pos[1], z=pos[2], vx=vel[0], vy=vel[1], vz=vel[2],
                          xy_valid=valid, z_valid=valid, v_xy_valid=valid, v_z_valid=valid)
        elif name == "vehicle_attitude":
            fields.update(q=q)
        elif name == "vehicle_angular_velocity":
            fields.update(xyz=omega)
        elif name == "vehicle_status_v4":
            fields.update(arming_state=2 if armed else 1, pre_flight_checks_pass=valid,
                          system_id=1, component_id=1, system_type=2, nav_state=2)
        elif name == "control_allocator_status":
            fields.update(torque_setpoint_achieved=achieved, thrust_setpoint_achieved=True,
                          unallocated_torque=[0. if achieved else .025, 0., 0.])
        elif name == "vehicle_local_position_setpoint":
            fields.update(x=pos[0], y=pos[1], z=pos[2], vx=vel[0], vy=vel[1], vz=vel[2],
                          acceleration=[nan, nan, nan])
        elif name == "vehicle_thrust_setpoint":
            fields.update(xyz=[0., 0., -thrust])
        elif name == "vehicle_torque_setpoint":
            fields.update(xyz=torque)
        elif name == "timesync_status":
            # Same remote timestamp survives the bridge. Simulate 15 ppm clock drift.
            offset = BOOT-base_us+round(t*15)
            fields.update(source_protocol=2, remote_timestamp=stamp-1500, estimated_offset=offset,
                          observed_offset=offset+round(80*sin(t)), round_trip_time=3000+round(125*cos(t)))
        elif name == "manual_control_setpoint":
            fields.update(valid=True, data_source=1, roll=vel[1]*.3, pitch=-vel[0]*.3,
                          throttle=-vel[2]*.4 if air else -1., sticks_moving=air)
        elif name == "vehicle_land_detected":
            fields.update(landed=not air, ground_contact=not air, at_rest=not armed)
        elif name == "battery_status_v1":
            fields.update(connected=True, voltage_v=16.6-.02*t-.8*thrust,
                          current_a=.4+23*thrust, remaining=.98-.003*t, cell_count=4)
        elif name == "vehicle_control_mode":
            fields.update(flag_armed=armed, flag_control_manual_enabled=True,
                          flag_control_position_enabled=True)
        elif name == "vehicle_global_position":
            fields.update(lat=30.+pos[0]*1e-5, lon=120.+pos[1]*1e-5, alt=20.-pos[2],
                          lat_lon_valid=valid, alt_valid=valid)
        elif name == "vehicle_gps_position":
            fields.update(latitude_deg=30.+pos[0]*1e-5, longitude_deg=120.+pos[1]*1e-5,
                          altitude_msl_m=20.-pos[2], fix_type=3, satellites_used=14)
        elif name == "estimator_status_flags":
            fields.update(cs_tilt_align=valid, cs_in_air=air, cs_gnss_pos=valid)
        elif name == "failsafe_flags":
            fields.update(local_position_invalid=not valid)
        elif name == "sensor_combined":
            fields.update(gyro_rad=omega, accelerometer_m_s2=[.023*sin(45*t), .013*cos(45*t),
                          -9.81+.18*thrust*sin(2*pi*36*t)],
                          gyro_integral_dt=5000, accelerometer_integral_dt=5000)
        elif name == "input_rc":
            fields.update(channel_count=4, timestamp_last_signal=sample, rssi=80,
                          values=[1500, 1500, round(1000+thrust*1000), 1500]+[65535]*14)
        elif topic == STATUS:
            fields.update(fault_flags=fault, input_valid=not fault,
                          validity_flags=255 ^ ((0 if valid else 1) | (0 if achieved else 16)),
                          fixture_id="M9-E0-SYNTHETIC", reason="fixture",
                          position_ned=pos, velocity_ned=vel, attitude_wxyz=q,
                          angular_velocity_frd=omega, native_thrust_setpoint_frd=[0., 0., -thrust],
                          native_torque_setpoint_frd=torque)
        elif topic == EVENT:
            fields.update(event_sequence=i//HZ+1, fault_flags=fault,
                          level=1 if fault else 0, reason="synthetic test event")
        else:
            raise AssertionError(topic)
        if "timestamp_sample" in cls.get_fields_and_field_types():
            fields["timestamp_sample"] = sample
        yield topic, cls(timestamp=stamp, **fields)


def companions(out, base_us=T0):
    """A real binary ULog container with minimal schemas, not a PX4 recording."""
    def entry(tag, data):
        stream.write(pack("<Hc", len(data), tag) + data)

    with (out/"synthetic.ulg").open("xb") as stream:
        stream.write(b"ULog\x01\x12\x35\x01"+pack("<Q", BOOT-10000))
        entry(b"B", bytes(40))
        formats = {
            "timesync_status": "uint8_t source_protocol;uint64_t remote_timestamp;"
                               "int64_t observed_offset;int64_t estimated_offset;uint32_t round_trip_time;",
            "actuator_motors": "uint64_t timestamp_sample;uint16_t reversible_flags;float[12] control;",
            "vehicle_local_position": "float x;float y;float z;float vx;float vy;float vz;",
        }
        for name, fields in formats.items():
            entry(b"F", f"{name}:uint64_t timestamp;{fields}".encode())
        for n, name in enumerate(formats):
            entry(b"A", pack("<BH", 0, n)+name.encode())
        for i in range(0, DURATION*HZ, 2):
            t = i/HZ
            wall = base_us+i*5000
            when = BOOT+i*5000-3000-int(150*sin(7*t))+round(15*t)
            if i % HZ == 0:
                ts = dict(messages(i, wall, base_us))["/fmu/out/timesync_status"]
                assert ts.timestamp+ts.estimated_offset == when
                entry(b"D", pack("<HQBQqqI", 0, when, ts.source_protocol, ts.remote_timestamp,
                                 ts.observed_offset, ts.estimated_offset, ts.round_trip_time))
            armed, _, pos, vel, _, _, thrust, _ = state(t)
            controls = [thrust+.01*sin(t+k) if armed else nan for k in range(4)] + [nan]*8
            entry(b"D", pack("<HQQH12f", 1, when, when-1200, 0, *controls))
            if i % 4 == 0:
                entry(b"D", pack("<HQ6f", 2, when, *pos, *vel))

    (out/"synthetic.params").write_text("# Synthetic QGC fixture only\n1\t1\tMPC_THR_HOVER\t0.48\t9\n")
    notes = {"pilot": "合成样本，无真实飞手", "mass_kg": 1.5, "battery": "合成 4S",
             "weather": "不适用", "notes": "测试用虚构数据。一次仅解锁，两次离地，起始故障 34。"}
    (out/"synthetic.json").write_text(json.dumps(notes, ensure_ascii=False, indent=2)+"\n")
    from pyulog import ULog
    logs = ULog(str(out/"synthetic.ulg"))
    assert len(logs.get_dataset("timesync_status").data["timestamp"]) == DURATION
    assert len(logs.get_dataset("actuator_motors").data["control[0]"]) == DURATION*100
