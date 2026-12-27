#!/usr/bin/env python3
"""Read-only PX4 v1.18 C1 development probe. A PASS is not HIL qualification."""
import argparse
from collections import Counter
from functools import partial
import json
import math
from pathlib import Path
import statistics
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data, qos_check_compatible, QoSCompatibility
import px4_msgs.msg as px
from eso_interfaces.msg import PregmeStatus, PregmeCorrection

# Canonical topic, type, ESO echo field and maximum receive gap (seconds).
INPUTS = {
    'vehicle_local_position_v1': (px.VehicleLocalPosition, 'local_position_timestamp_sample', .2),
    'vehicle_attitude': (px.VehicleAttitude, 'attitude_timestamp_sample', .2),
    'vehicle_angular_velocity': (px.VehicleAngularVelocity, 'angular_velocity_timestamp_sample', .2),
    'vehicle_status_v4': (px.VehicleStatus, 'vehicle_status_timestamp', .75),
    'control_allocator_status': (px.ControlAllocatorStatus, 'allocator_timestamp', .25),
    'vehicle_local_position_setpoint': (px.VehicleLocalPositionSetpoint, 'reference_timestamp', .2),
    'vehicle_thrust_setpoint': (px.VehicleThrustSetpoint, 'native_thrust_timestamp_sample', .2),
    'vehicle_torque_setpoint': (px.VehicleTorqueSetpoint, 'native_torque_timestamp_sample', .2),
}
OUTPUTS = dict(vehicle_command=px.VehicleCommand, offboard_control_mode=px.OffboardControlMode,
               vehicle_thrust_setpoint=px.VehicleThrustSetpoint,
               vehicle_torque_setpoint=px.VehicleTorqueSetpoint, pregme_correction=PregmeCorrection)
STATUS = '/eso/pregme/status'


def valid(m):
    if isinstance(m, px.VehicleLocalPosition):
        return (m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid and
                all(map(math.isfinite, (m.x, m.y, m.z, m.vx, m.vy, m.vz))))
    if isinstance(m, px.VehicleAttitude):
        return .81 <= sum(float(x)**2 for x in m.q) <= 1.21
    if isinstance(m, px.VehicleStatus):
        return not m.failsafe and m.arming_state in (m.ARMING_STATE_ARMED, m.ARMING_STATE_DISARMED)
    if isinstance(m, px.ControlAllocatorStatus):
        return (not (m.handled_motor_failure_mask or m.motor_stop_mask or
                     m.actuator_group_preflight_check_active) and m.thrust_setpoint_achieved and
                m.torque_setpoint_achieved and
                all(map(math.isfinite, (*m.unallocated_thrust, *m.unallocated_torque))))
    if isinstance(m, px.VehicleLocalPositionSetpoint):
        return all(map(math.isfinite, (m.x, m.y, m.z, m.vx, m.vy, m.vz,
                                       *m.acceleration, m.yaw, m.yawspeed)))
    return all(map(math.isfinite, m.xyz))


class Monitor:
    def __init__(self, node):
        if (px.VehicleStatus.MESSAGE_VERSION, px.VehicleLocalPosition.MESSAGE_VERSION) != (4, 1):
            raise RuntimeError('Expected the isolated v1.18 px4_msgs workspace')
        self.node = node
        self.reset()
        for name, (cls, _, _) in INPUTS.items():
            node.create_subscription(cls, '/fmu/out/' + name, partial(self.receive, name),
                                     qos_profile_sensor_data)
        node.create_subscription(PregmeStatus, STATUS, self.echo, qos_profile_sensor_data)
        for name, cls in OUTPUTS.items():
            node.create_subscription(cls, '/fmu/in/' + name, partial(self.output, name),
                                     qos_profile_sensor_data)

    def reset(self):
        self.times = {k: [] for k in INPUTS}
        self.stamps = {k: {} for k in INPUTS}
        self.last = {}
        self.invalid = Counter()
        self.order = Counter()
        self.echoes = {k: set() for k in INPUTS}
        self.status_times = []
        self.unhealthy = 0
        self.outputs = Counter()
        self.start = time.monotonic()

    def output(self, name, _message):
        # Counts include third-party writers. Never infer their identity from the topic.
        self.outputs[name] += 1

    def receive(self, name, msg):
        self.times[name].append(time.monotonic())
        stamp = getattr(msg, 'timestamp_sample', msg.timestamp)
        if stamp <= self.last.get(name, 0):
            self.order[name] += 1
        self.last[name] = max(stamp, self.last.get(name, 0))
        if not msg.timestamp or not stamp or not valid(msg):
            self.invalid[name] += 1
        else:
            self.stamps[name][stamp] = self.times[name][-1]

    def echo(self, msg):
        self.status_times.append(time.monotonic())
        if (msg.requested_mode or msg.active_mode or msg.output_enabled or
                not msg.input_valid or msg.fault_flags or msg.validity_flags != 255):
            self.unhealthy += 1
        for k, (_, field, _) in INPUTS.items():
            self.echoes[k].add(getattr(msg, field))

    def report(self):
        end = time.monotonic()
        rows = {}
        for name, (cls, _, limit) in INPUTS.items():
            topic = '/fmu/out/' + name
            pubs = self.node.get_publishers_info_by_topic(topic)
            subs = [s for s in self.node.get_subscriptions_info_by_topic(topic)
                    if s.node_name == 'pregme_control']
            expected = 'px4_msgs/msg/' + cls.__name__
            reasons = []
            if not pubs:
                reasons.append('NO_PUBLISHER')
            elif len(pubs) != 1:
                reasons.append('MULTIPLE_PUBLISHERS')
            if len(subs) != 1:
                reasons.append('ESO_SUBSCRIPTION_COUNT')
            if any(e.topic_type != expected for e in pubs + subs):
                reasons.append('TYPE_MISMATCH')
            if any(qos_check_compatible(p.qos_profile, s.qos_profile)[0] ==
                   QoSCompatibility.ERROR for p in pubs for s in subs):
                reasons.append('QOS_MISMATCH')
            times = self.times[name]
            gaps = [b-a for a, b in zip(times, times[1:])]
            longest = max(gaps + [times[0]-self.start, end-times[-1]]) if times else end-self.start
            if not times:
                reasons.append('NO_SAMPLES')
            elif longest > limit:
                reasons.append('TIMEOUT')
            if self.order[name]:
                reasons.append('NON_MONOTONIC')
            if self.invalid[name]:
                reasons.append('INVALID_FOR_ESO')
            echoed = [t for stamp, t in self.stamps[name].items() if stamp in self.echoes[name]]
            echo_window = [self.start, *echoed, end]
            echo_gap = max(b-a for a, b in zip(echo_window, echo_window[1:]))
            if len(echoed) < 2:
                reasons.append('INSUFFICIENT_ESO_ECHO')
            elif echo_gap > limit + .04:  # allow two 50 Hz diagnostic periods
                reasons.append('ESO_ECHO_TIMEOUT')
            rows[name] = dict(type=expected, publishers=len(pubs), eso_subscribers=len(subs),
                              samples=len(times), matched_stamps=len(echoed), invalid=self.invalid[name],
                              max_echo_gap_ms=round(echo_gap*1000, 3),
                              non_monotonic=self.order[name], reasons=reasons,
                              hz=round(len(gaps)/sum(gaps), 2) if sum(gaps) else None,
                              max_gap_ms=round(longest*1000, 3), limit_ms=limit*1000,
                              jitter_ms=round(statistics.pstdev(gaps)*1000, 3) if gaps else None)
        eso_writers = [t for t, _ in self.node.get_topic_names_and_types()
                       if t.startswith('/fmu/in/') and any(
                           p.node_name == 'pregme_control' for p in self.node.get_publishers_info_by_topic(t))]
        status_pubs = self.node.get_publishers_info_by_topic(STATUS)
        status_times = [self.start, *self.status_times, end]
        status_ok = (len(status_pubs) == 1 and status_pubs[0].node_name == 'pregme_control'
                     and len(self.status_times) >= 2 and not self.unhealthy and
                     max(b-a for a, b in zip(status_times, status_times[1:])) <= .2)
        passed = sum(not row['reasons'] for row in rows.values())
        ok = passed == len(INPUTS) and status_ok and not eso_writers and not self.outputs
        return dict(result='PASS' if ok else 'FAIL', scope='C1 read-only development window',
                    duration_s=round(end-self.start, 3), passed_inputs=passed, inputs=rows,
                    status_samples=len(self.status_times), unhealthy_statuses=self.unhealthy,
                    status_ok=status_ok, eso_control_publishers=eso_writers,
                    observed_commands_all_sources=dict(self.outputs))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=10)
    parser.add_argument('--warmup', type=float, default=3)
    parser.add_argument('--json', type=Path)
    args = parser.parse_args()
    if not (2 <= args.seconds <= 3600 and 0 <= args.warmup <= 300):
        parser.error('Use a 2..3600 s window with 0..300 s warmup')
    rclpy.init(args=[])
    node = rclpy.create_node('check_px4_dds_inputs')
    try:
        probe = Monitor(node)
        for duration in (args.warmup, args.seconds):
            probe.reset()
            while time.monotonic() - probe.start < duration:
                rclpy.spin_once(node, timeout_sec=.02)
        data = probe.report()
        text = json.dumps(data, indent=2, allow_nan=False)
        print(text)
        if args.json:
            args.json.write_text(text + '\n')
        return 0 if data['result'] == 'PASS' else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
