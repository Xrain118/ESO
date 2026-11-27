"""Exercise PreGME against an isolated PX4 gz_x500 + XRCE-DDS + /clock session."""

import argparse
import json
from pathlib import Path
import math
import subprocess
import time

import rclpy
from eso_interfaces.msg import PregmeStatus, SafetyEvent
from px4_msgs.msg import (
    ActuatorMotors,
    ControlAllocatorStatus,
    OffboardControlMode,
    VehicleCommand,
    VehicleCommandAck,
    VehicleControlMode,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleThrustSetpoint,
    VehicleTorqueSetpoint,
)
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


class Probe(Node):
    def __init__(self, relay_thrust=False, relay_torque=False):
        super().__init__("pregme_sitl_probe")
        self.status = self.vehicle = self.mode = self.motors = self.ack = None
        self.clock_us = 0
        self.thrust_relay = None
        self.cleanup_load = None
        self.restore_at_us = None
        if relay_thrust:
            self.thrust_relay = self.create_publisher(VehicleThrustSetpoint, "/fmu/in/vehicle_thrust_setpoint", 1)
            self.observe(VehicleThrustSetpoint, "/pregme_test/intended_thrust", self.relay_thrust)
        self.torque_relay = None
        if relay_torque:
            self.torque_relay = self.create_publisher(VehicleTorqueSetpoint, "/fmu/in/vehicle_torque_setpoint", 1)
            self.observe(VehicleTorqueSetpoint, "/pregme_test/intended_torque", self.relay_torque)
        self.injection = "none"
        self.evidence = {"phases_us": {}, "publishers": {}}
        self.counts = dict(heartbeat=0, thrust=0, torque=0)
        self.physical_samples = []
        self.stop_event = None
        self.position_relay = self.create_publisher(
            VehicleLocalPosition, "/pregme_test/position", qos_profile_sensor_data
        )
        self.allocator_relay = self.create_publisher(
            ControlAllocatorStatus, "/pregme_test/allocator", qos_profile_sensor_data
        )
        self.create_subscription(SafetyEvent, "/eso/pregme/safety_event", self.save_stop_event, 10)
        self.observe(PregmeStatus, "/eso/pregme/status", self.save_status)
        self.observe(VehicleStatus, "/fmu/out/vehicle_status_v1", self.save("vehicle"))
        self.observe(VehicleCommandAck, "/fmu/out/vehicle_command_ack", self.save("ack"))
        self.observe(VehicleControlMode, "/fmu/out/vehicle_control_mode", self.save("mode"))
        self.observe(ActuatorMotors, "/fmu/out/actuator_motors", self.save("motors"))
        self.observe(Clock, "/clock", self.save_clock)
        self.observe(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.relay_position)
        self.observe(ControlAllocatorStatus, "/fmu/out/control_allocator_status", self.relay_allocator)
        self.observe(OffboardControlMode, "/fmu/in/offboard_control_mode", self.count("heartbeat"))
        self.observe(VehicleThrustSetpoint, "/fmu/in/vehicle_thrust_setpoint", self.count("thrust"))
        self.observe(VehicleTorqueSetpoint, "/fmu/in/vehicle_torque_setpoint", self.count("torque"))
        self.command_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.params = self.create_client(
            SetParametersAtomically, "/pregme_control/set_parameters_atomically"
        )

    def observe(self, message_type, topic, callback):
        self.create_subscription(message_type, topic, callback, qos_profile_sensor_data)

    def save(self, field):
        return lambda message: setattr(self, field, message)

    def count(self, field):
        def receive(_):
            self.counts[field] += 1
        return receive

    def save_clock(self, message):
        self.clock_us = 1000000 * message.clock.sec + message.clock.nanosec // 1000
        if self.restore_at_us is not None and self.clock_us >= self.restore_at_us:
            self.restore_at_us = None
            self.cleanup_load()

    def save_status(self, message):
        self.status = message
        if message.active_mode == 3:
            self.physical_samples.append(message)

    def save_stop_event(self, message):
        if (self.stop_event is None and message.requested_mode == 3 and
                message.fault_flags & PregmeStatus.FAULT_REENTRY_REQUIRED):
            self.stop_event = message

    def relay_torque(self, message):
        if self.injection != "drop_torque":
            self.torque_relay.publish(message)

    def relay_thrust(self, message):
        if self.injection != "drop_thrust":
            self.thrust_relay.publish(message)

    def apply_motor_limit(self, cli, held=False):
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_wrench_pb2 import EntityWrench
        from gz.transport13 import Node as GzNode

        def param(*args):
            return subprocess.check_output([str(cli), *args], text=True).strip()
        originals = {f"CA_R{i}_SLEW": param("show","-q",f"CA_R{i}_SLEW") for i in range(4)}
        gz = GzNode()
        load = gz.advertise("/world/default/wrench/persistent", EntityWrench)
        clear = gz.advertise("/world/default/wrench/clear", Entity)
        entity = Entity(type=Entity.MODEL, name="x500_0")
        def restore():
            self.mark("restore")
            assert clear.publish(entity)
            for n,v in originals.items():
                param("set",n,v)
            self.cleanup_load = None
        self.cleanup_load = restore
        for n in originals:
            param("set",n,"30")
        start = self.clock_us
        self.wait(lambda: self.clock_us-start >= (2_000_000 if held else 1_300_000), 4, "motor slew configuration")
        assert self.status.output_enabled
        msg = EntityWrench(entity=entity)
        msg.wrench.force.z = -4.0
        self.mark("load")
        assert load.publish(msg)
        if held:
            self.restore_at_us = self.clock_us + 1_350_000

    def relay_position(self, message):
        if self.injection == "drop_position":
            return
        if self.injection == "reset_position":
            message.xy_reset_counter = (message.xy_reset_counter + 1) % 256
        if self.injection == "envelope":
            message.x += 4.0
        self.position_relay.publish(message)

    def relay_allocator(self, message):
        if self.injection == "saturation":
            message.unallocated_torque[0] = 0.2
            message.torque_setpoint_achieved = False
        self.allocator_relay.publish(message)

    def wait(self, condition, seconds, description):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return
        reason = self.status.reason if self.status is not None else "no PreGME status"
        raise AssertionError(f"{description}: {reason}; PX4={self.vehicle}; ack={self.ack}")

    def set_control(self, mode, enabled):
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter("mode", value=mode).to_parameter_msg(),
            Parameter("enable_control_output", value=enabled).to_parameter_msg(),
        ]
        future = self.params.call_async(request)
        self.wait(future.done, 5, "set PreGME mode")
        result = future.result().result
        assert result.successful, result.reason

    def command(self, command, first, second=0.0):
        message = VehicleCommand()
        message.timestamp = self.clock_us
        message.command = command
        message.param1 = first
        message.param2 = second
        message.target_system = message.target_component = 1
        message.source_system = 1
        message.source_component = 191
        message.from_external = True
        self.command_pub.publish(message)

    def mark(self, label):
        self.evidence["phases_us"][label] = self.clock_us

    def audit_publishers(self, label):
        topics = ("offboard_control_mode", "vehicle_thrust_setpoint", "vehicle_torque_setpoint",
                  "actuator_motors", "actuator_servos", "pregme_correction")
        rows = {}
        for topic in topics:
            endpoints = self.get_publishers_info_by_topic("/fmu/in/" + topic)
            rows[topic] = [{"node": e.node_name, "gid": bytes(e.endpoint_gid).hex()} for e in endpoints]
        self.evidence["publishers"][label] = rows
        for topic in topics[:3]:
            owner = "pregme_sitl_probe" if ((self.thrust_relay and topic == "vehicle_thrust_setpoint") or (self.torque_relay and topic == "vehicle_torque_setpoint")) else "pregme_control"
            assert [e["node"] for e in rows[topic]] == [owner], rows
        if self.thrust_relay:
            intended = self.get_publishers_info_by_topic("/pregme_test/intended_thrust")
            assert [e.node_name for e in intended] == ["pregme_control"]
            rows["intended_thrust"] = [{"node": e.node_name, "gid": bytes(e.endpoint_gid).hex()} for e in intended]
        if self.torque_relay:
            intended = self.get_publishers_info_by_topic("/pregme_test/intended_torque")
            assert [e.node_name for e in intended] == ["pregme_control"]
            rows["intended_torque"] = [{"node": e.node_name, "gid": bytes(e.endpoint_gid).hex()} for e in intended]
        assert all(not rows[t] for t in topics[3:]), rows

    def wait_for_recorder(self):
        # DDS discovery can lag node startup. Require the recorder to see the PX4
        # streams, then wait for a new native mode report before requesting Offboard.
        topics = ["/eso/pregme/full_limits", "/eso/pregme/status", "/eso/pregme/safety_event"]
        topics += ["/fmu/in/" + name for name in
                   ("offboard_control_mode", "vehicle_torque_setpoint", "vehicle_thrust_setpoint")]
        topics += ["/fmu/out/" + name for name in
                   ("vehicle_control_mode", "vehicle_status_v1", "vehicle_local_position",
                    "pregme_allocation", "actuator_motors", "control_allocator_status",
                    "vehicle_torque_setpoint", "vehicle_thrust_setpoint")]
        if self.thrust_relay:
            topics.append("/pregme_test/intended_thrust")
        if self.torque_relay:
            topics.append("/pregme_test/intended_torque")
        topics.append("/eso/pregme/full_pairing")
        pending = set(topics)

        def connected():
            for topic in tuple(pending):
                if any(e.node_name == "rosbag2_recorder" for e in self.get_subscriptions_info_by_topic(topic)):
                    pending.remove(topic)
            return not pending

        self.wait(connected, 20, "rosbag2 recorder subscriptions")
        start = self.clock_us
        self.wait(lambda: self.mode and self.mode.timestamp > start, 3, "native mode recording preroll")

    def configure_admission_test(self, handover):
        self.land_input = None
        self.land_feed = "missing"
        self.test_land_pub = self.create_publisher(VehicleLandDetected, "/pregme_test/land", 10)
        self.observe(VehicleLandDetected, "/fmu/out/vehicle_land_detected", self.relay_land)
        if handover != "normal":
            self.observe(VehicleCommand, "/pregme_test/land_request", self.capture_land_request)
            self.test_handover = handover
            self.land_requests = []
            self.test_ack_pub = self.create_publisher(VehicleCommandAck, "/fmu/out/vehicle_command_ack", 10)

    def relay_land(self, msg):
        self.land_input = msg
        if self.land_feed == "live":
            self.test_land_pub.publish(msg)

    def capture_land_request(self, msg):
        assert msg.command == VehicleCommand.VEHICLE_CMD_NAV_LAND
        self.land_requests.append(msg)
        if self.test_handover == "reject":
            self.test_ack_pub.publish(VehicleCommandAck(timestamp=self.clock_us, command=msg.command,
                result=VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED, target_system=msg.source_system,
                target_component=msg.source_component))

    def test_ground_admission(self):
        self.set_control(3, True)
        for label in ("missing", "stale", "airborne"):
            if label != "missing":
                self.test_land_pub.publish(VehicleLandDetected(
                    timestamp=self.clock_us - (3_000_000 if label == "stale" else 0), landed=label == "stale"))
            start = self.clock_us
            self.wait(lambda: self.clock_us - start >= 250000, 3, label)
            assert self.status.fault_flags & PregmeStatus.FAULT_GROUND_ADMISSION
            assert not self.status.offboard_preparing and not any(self.counts.values()), self.counts
            self.mark("denied_" + label)
        self.set_control(0, False)
        self.land_feed = "live"
        self.wait(lambda: self.land_input is not None and self.land_input.landed, 4, "live ground report")

    def run(self, fault, audit=False, param_cli=None, wait_for_recorder=False):
        self.wait(
            lambda: self.params.service_is_ready() and self.status and self.vehicle
            and self.clock_us > 0 and self.status.simulation_context_valid
            and self.status.algorithm_ready and self.status.validity_flags & 0x1f == 0x1f,
            30, "PX4 and PreGME ready",
        )
        assert self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED
        if wait_for_recorder:
            self.wait_for_recorder()
        if hasattr(self, "land_feed"):
            self.test_ground_admission()
        if audit:
            self.audit_publishers("before_takeover")
        self.mark("request")
        self.set_control(3, True)
        self.wait(lambda: self.status.offboard_preparing, 8, "Offboard heartbeat")
        prepare_us = self.clock_us
        self.wait(lambda: self.clock_us - prepare_us >= 1_300_000, 6, "heartbeat warmup")
        assert self.counts["heartbeat"] > 2
        assert self.counts["thrust"] == self.counts["torque"] == 0
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.wait(
            lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and self.vehicle.pre_flight_checks_pass,
            6, "PX4 accepted Offboard and arming checks",
        )
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.wait(lambda: self.status.active_mode == 3, 8, "active PreGME output")
        self.mark("active")
        if fault == "sustained_clipping":
            if audit:
                self.audit_publishers("active")
            # The tight profile is present from the first command. Both input relays stay live.
            self.wait_for_fallback(fault)
            return
        start_us = self.clock_us
        tracking_us = 21_000_000 if fault == "held_thrust_authority" else 19_000_000
        while self.clock_us - start_us < tracking_us:
            previous_tick = self.clock_us
            self.wait(lambda: self.clock_us > previous_tick, 3, "SITL clock advance")
            assert self.status.active_mode == 3, self.status.reason
            assert self.mode.flag_control_allocation_enabled and self.mode.flag_control_offboard_enabled
            assert not any((
                self.mode.flag_control_position_enabled, self.mode.flag_control_velocity_enabled,
                self.mode.flag_control_attitude_enabled, self.mode.flag_control_rates_enabled,
            ))

        settled = self.physical_samples[-1]
        first = self.physical_samples[0]
        assert self.counts["thrust"] > 100 and self.counts["torque"] > 100
        assert self.motors and all(math.isfinite(x) for x in self.motors.control[:4])
        assert all(math.isnan(x) for x in self.motors.control[4:])
        assert abs(settled.thrust_setpoint_frd[2] + 0.728) < 0.06
        assert settled.position_ned[2] < first.position_ned[2] - 0.65
        assert settled.position_ned[0] > first.position_ned[0] + 0.18
        w, x, y, z = settled.attitude_wxyz
        actual_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        yaw_error = math.remainder(actual_yaw - settled.reference_yaw_ned, 2 * math.pi)
        yaw_request = math.remainder(settled.reference_yaw_ned - first.reference_yaw_ned, 2 * math.pi)
        assert abs(yaw_request) > 0.15 and abs(yaw_error) < 0.12, (yaw_request, yaw_error)
        error = [a - b for a, b in zip(settled.position_ned, settled.reference_position_ned)]
        assert max(abs(x) for x in error) < 0.22, error
        assert all(
            min(row.position_envelope_margin_m) > 0 and min(row.attitude_envelope_margin) > 0
            for row in self.physical_samples
        )
        print(
            f"flight samples={len(self.physical_samples)} error_ned_m={error} "
            f"yaw_error_rad={yaw_error:.3f} hover_thrust={settled.thrust_setpoint_frd[2]:.3f} "
            f"motors={list(self.motors.control[:4])} "
            f"max_torque_residual={max(abs(x) for row in self.physical_samples for x in row.unallocated_torque_frd):.4f}",
            flush=True,
        )
        if audit:
            self.audit_publishers("active")
        self.mark("injection")
        self.injection = fault
        if fault in ("actuator_limit", "held_thrust_authority"):
            self.apply_motor_limit(param_cli, fault == "held_thrust_authority")
        self.wait_for_fallback(fault)

    def wait_for_fallback(self, fault):
        self.wait(lambda: not self.status.output_enabled, 5, f"stop on {fault}")
        self.mark("stopped")
        self.wait(lambda: self.stop_event is not None, 2, "latched safety event")
        flags = self.stop_event.fault_flags
        self.evidence["stop_event"] = {"timestamp": self.stop_event.timestamp, "flags": flags,
                                       "reason": self.stop_event.reason}
        if fault == "sustained_clipping":
            assert flags == (PregmeStatus.FAULT_REENTRY_REQUIRED | PregmeStatus.FAULT_SUSTAINED_CONTROL_CLIPPING)
        if fault in ("actuator_limit", "held_thrust_authority"):
            assert flags & PregmeStatus.FAULT_SUSTAINED_ALLOCATION_RESIDUAL
            assert not flags & PregmeStatus.FAULT_SUSTAINED_CONTROL_CLIPPING
        if fault == "held_thrust_authority":
            self.wait(lambda: self.restore_at_us is None, 5, "fixed fault release")
        if self.cleanup_load:
            self.cleanup_load()
        self.wait(
            lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
            10, "PX4 Offboard loss landing",
        )
        self.mark("land_mode")
        if hasattr(self, "test_handover"):
            assert len(self.land_requests) == 1
            if self.test_handover == "late":
                land_report = self.vehicle.timestamp
                self.wait(lambda: self.clock_us >= land_report + 100000, 2, "deliver after native landing starts")
                self.command_pub.publish(self.land_requests[0])
                self.mark("delayed_land_forwarded")
            self.evidence["handover_injection"] = self.test_handover
        frozen = self.counts.copy()
        self.injection = "none"
        loss_us = self.clock_us
        self.wait(lambda: self.clock_us - loss_us >= 1_000_000, 5, "no automatic reentry")
        assert self.counts == frozen, (self.counts, frozen)
        assert self.status.fault_flags & PregmeStatus.FAULT_REENTRY_REQUIRED
        print(f"fault={fault} PX4 nav_state={self.vehicle.nav_state} outputs stopped and latched", flush=True)
        self.wait(
            lambda: self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED,
            20, "PX4 disarmed after landing",
        )
        self.mark("disarmed")
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 3.0)
        self.wait(
            lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_POSCTL,
            5, "return to native position mode for the next run",
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fault", choices=("drop_position", "reset_position", "saturation", "envelope", "drop_thrust", "drop_torque", "actuator_limit", "held_thrust_authority", "sustained_clipping"))
    parser.add_argument("--evidence", type=Path, help="audit external writers and save flight phases")
    parser.add_argument("--wait-for-recorder", action="store_true", help="wait for T12 rosbag subscriptions before flight")
    parser.add_argument("--param-cli", type=Path, help="isolated SITL px4-param for actuator_limit")
    parser.add_argument("--admission-test", action="store_true")
    parser.add_argument("--handover", choices=("normal", "drop", "reject", "late"), default="normal")
    args = parser.parse_args()
    if args.fault in ("actuator_limit", "held_thrust_authority") and not args.param_cli:
        parser.error("actuator_limit requires --param-cli")
    rclpy.init()
    probe = Probe(relay_thrust=args.fault == "drop_thrust", relay_torque=args.fault == "drop_torque")
    if args.admission_test:
        probe.configure_admission_test(args.handover)
    try:
        probe.run(args.fault, audit=args.evidence is not None, param_cli=args.param_cli,
                  wait_for_recorder=args.wait_for_recorder)
        if args.evidence:
            probe.evidence["recovery_contract"] = 1
            probe.evidence["fault"] = args.fault
            args.evidence.write_text(json.dumps(probe.evidence, indent=2) + "\n")
    finally:
        if probe.cleanup_load:
            probe.cleanup_load()
        if probe.params.service_is_ready():
            probe.set_control(0, False)
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
