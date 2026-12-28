"""Local ROS 2 integration with synthetic inputs only. Run via CTest."""
import json
import os
from pathlib import Path
import resource
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import TimesyncStatus

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
from check_px4_dds_inputs import Monitor, INPUTS, STATUS, PregmeStatus


def main(exe):
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_DOMAIN_ID', '94')
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    command = [exe, '--ros-args', '--params-file', str(ROOT/'config/px4_v118_readonly.yaml')]
    for override in ['mode:=1', 'mode:=2', 'mode:=3', 'enable_control_output:=true',
                     'allow_placeholder_in_sitl:=true', 'use_sim_time:=true',
                     'topics.vehicle_status:=/fmu/out/vehicle_status_v1',
                     'topics.local_position:=/fmu/out/vehicle_local_position']:
        bad = subprocess.run(command + ['-p', override], capture_output=True, text=True, timeout=3)
        assert bad.returncode and ('C1 requires' in bad.stderr or 'versions do not match' in bad.stderr), bad

    rclpy.init(args=[])
    node = rclpy.create_node('c1_injection')
    probe = Monitor(node)
    statuses = []
    node.create_subscription(PregmeStatus, STATUS, statuses.append, 10)
    pubs = {k: node.create_publisher(c, '/fmu/out/' + k, qos_profile_sensor_data)
            for k, (c, _, _) in INPUTS.items()}
    # The clock witness is separate from the eight measured data streams.
    sync_pub = node.create_publisher(TimesyncStatus, '/fmu/out/timesync_status', qos_profile_sensor_data)
    sync = TimesyncStatus()
    sync.source_protocol = TimesyncStatus.SOURCE_PROTOCOL_DDS
    sync.estimated_offset = sync.observed_offset = -1_700_000_000_000_000
    sync.round_trip_time = 1000
    data = {k: cls() for k, (cls, _, _) in INPUTS.items()}
    pos, att, gyro, status, allocator, ref, thrust, torque = data.values()
    pos.xy_valid = pos.z_valid = pos.v_xy_valid = pos.v_z_valid = True
    pos.x, pos.y, pos.z, pos.vx = 1.0, 2.0, -3.0, 0.25
    att.q = [1.0, 0.0, 0.0, 0.0]
    gyro.xyz = [0.5, 0.0, -0.5]
    status.arming_state = status.ARMING_STATE_DISARMED
    allocator.thrust_setpoint_achieved = allocator.torque_setpoint_achieved = True
    ref.x, ref.yaw = 2.5, 0.5
    thrust.xyz = [0.0, 0.0, -0.5]
    torque.xyz = [0.125, -0.125, 0.0]
    rates = [50, 50, 100, 2, 50, 50, 100, 100]
    tick = 0

    def pump(seconds, omit=None):
        nonlocal tick
        end = time.monotonic() + seconds
        due = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= due:
                if tick % 25 == 0:  # 4 Hz to cover acquisition during warmup
                    sync.remote_timestamp = time.time_ns() // 1000 - 1500
                    sync.timestamp = sync.remote_timestamp + 500
                    sync_pub.publish(sync)
                for (k, msg), rate in zip(data.items(), rates):
                    if k == omit or tick % (100 // rate):
                        continue
                    msg.timestamp = time.time_ns() // 1000
                    if hasattr(msg, 'timestamp_sample'):
                        msg.timestamp_sample = msg.timestamp - 500
                    pubs[k].publish(msg)
                tick += 1
                due += .01
            rclpy.spin_once(node, timeout_sec=max(0., due-time.monotonic()))

    process = subprocess.Popen(command)
    try:
        client = node.create_client(SetParametersAtomically, '/pregme_control/set_parameters_atomically')
        assert client.wait_for_service(timeout_sec=5)
        for name, value in [('mode', 1), ('mode', 2), ('mode', 3), ('enable_control_output', True)]:
            req = SetParametersAtomically.Request(parameters=[Parameter(name, value=value).to_parameter_msg()])
            result = client.call_async(req)
            rclpy.spin_until_future_complete(node, result, timeout_sec=2)
            assert result.done() and not result.result().result.successful
        pump(1.2)
        assert sync_pub.get_subscription_count() == 1
        probe.reset()
        pump(4)
        good = probe.report()
        print(json.dumps(good))
        assert good['result'] == 'PASS', good
        msg = statuses[-1]
        assert list(msg.position_ned) == [1., 2., -3.] and msg.velocity_ned[0] == .25
        assert list(msg.attitude_wxyz) == list(att.q)
        assert list(msg.angular_velocity_frd) == list(gyro.xyz)
        assert msg.reference_position_ned[0] == ref.x and msg.reference_yaw_ned == ref.yaw
        assert list(msg.native_thrust_setpoint_frd) == list(thrust.xyz)
        assert list(msg.native_torque_setpoint_frd) == list(torque.xyz)
        pump(.4, 'vehicle_angular_velocity')
        assert statuses[-1].fault_flags & PregmeStatus.FAULT_ANGULAR_VELOCITY
        dropout = probe.report()
        assert 'TIMEOUT' in dropout['inputs']['vehicle_angular_velocity']['reasons']
        pump(.9, 'vehicle_status_v4')
        assert statuses[-1].fault_flags & PregmeStatus.FAULT_VEHICLE_STATUS
        pump(.6)
        assert statuses[-1].input_valid
        for flag, value in [('motor_stop_mask', 1), ('actuator_group_preflight_check_active', True)]:
            setattr(allocator, flag, value)
            pump(.15)
            assert statuses[-1].fault_flags & PregmeStatus.FAULT_ALLOCATOR_STATUS
            setattr(allocator, flag, type(value)())
        ref.yaw = float('nan')
        pump(.15)
        assert not statuses[-1].validity_flags & PregmeStatus.VALID_REFERENCE
        assert 'INVALID_FOR_ESO' in probe.report()['inputs']['vehicle_local_position_setpoint']['reasons']
        ref.yaw = 0.5
        gyro.timestamp_sample -= 20000
        pubs['vehicle_angular_velocity'].publish(gyro)
        pump(.15)
        assert 'NON_MONOTONIC' in probe.report()['inputs']['vehicle_angular_velocity']['reasons']
        assert all(not (m.active_mode or m.requested_mode or m.output_enabled) for m in statuses)
        assert not probe.outputs and not probe.report()['eso_control_publishers']
        assert process.poll() is None
        evidence = dict(scope='offline synthetic ROS 2 inputs only', healthy=good,
                        rejected_startups=8, rejected_parameter_changes=4,
                        detected=['gyro_timeout', 'status_timeout', 'motor_stop_mask',
                                  'actuator_group_preflight_check_active', 'nonfinite_reference', 'gyro_regression'],
                        unexpected_commands=sum(probe.outputs.values()))
        Path('c1-injection.json').write_text(json.dumps(evidence, indent=2) + '\n')
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0


if __name__ == '__main__':
    main(sys.argv[1])
