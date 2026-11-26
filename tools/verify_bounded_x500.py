"""T11 closed-loop probe. Run only with the isolated x500 SITL allocator patch."""
import argparse
import json
import math
from collections import deque
from pathlib import Path
import statistics
import subprocess

import rclpy
from eso_interfaces.msg import PregmeAllocation, PregmeCorrection, PregmeStatus
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.transport13 import Node
from px4_msgs.msg import RateCtrlStatus, VehicleAngularVelocity, VehicleCommand, VehicleStatus
from rclpy.qos import qos_profile_sensor_data

from verify_shadow_x500 import ShadowProbe


class BoundedProbe(ShadowProbe):
    def __init__(self, output, param_cli):
        super().__init__(None)
        self.output = output
        self.param_cli = param_cli
        self.audit = {"phases": {}, "switches": [], "faults": {}}
        self.applied = self.integrator = None
        self.applied_rows = []
        self.delay = deque()
        self.block_requests = False
        self.request_count = 0
        self.rate_relay = self.create_publisher(
            VehicleAngularVelocity, "/pregme_test/rates", qos_profile_sensor_data)
        self.request_pub = self.create_publisher(PregmeCorrection, "/fmu/in/pregme_correction", 1)
        self.observe(VehicleAngularVelocity, "/fmu/out/vehicle_angular_velocity", self.relay_rates)
        self.observe(PregmeCorrection, "/pregme_test/request", self.relay_request)
        self.observe(PregmeAllocation, "/fmu/out/pregme_allocation", self.on_applied)
        self.observe(RateCtrlStatus, "/fmu/out/rate_ctrl_status", self.save("integrator"))
        self.gz = Node()
        self.wrench = self.gz.advertise("/world/default/wrench/persistent", EntityWrench)
        self.clear = self.gz.advertise("/world/default/wrench/clear", Entity)
        self.entity = Entity(type=Entity.MODEL, name="x500_0")

    def relay_rates(self, message):
        self.delay.append(message)
        age = 220000 if self.injection == "imu_delay" else 0
        while self.delay and self.delay[0].timestamp_sample <= message.timestamp_sample - age:
            self.rate_relay.publish(self.delay.popleft())

    def relay_request(self, message):
        self.request_count += 1
        if not self.block_requests:
            self.request_pub.publish(message)

    def on_applied(self, message):
        self.applied = message
        if self.phase:
            self.applied_rows.append(message)

    def period(self, seconds, label):
        start = self.clock_us
        self.wait(lambda: self.clock_us - start >= seconds * 1e6, 2 * seconds + 4, label)

    def mark(self, name):
        self.audit["phases"][name] = self.clock_us
        print(name, self.clock_us, flush=True)

    def enter(self):
        self.set_control(0, False)
        self.wait(lambda: self.status.requested_mode == 0 and self.applied.blend == 0, 5, "zero")
        self.period(0.15, "drain")
        self.set_control(2, True)
        self.wait(lambda: self.applied.accepting and self.status.output_enabled, 5, "accept")
        self.wait(lambda: self.applied.blend == 1, 4, "fade in")
        assert self.status.active_mode == 2

    @staticmethod
    def correction(row):
        return tuple(float(a - b) for a, b in zip(row.final_torque, row.native_torque)) + (
            row.final_thrust_z - row.native_thrust_z,)

    def load_wrench(self):
        msg = EntityWrench(entity=self.entity)
        msg.wrench.force.z = -0.8  # ENU, down
        msg.wrench.torque.y = 0.024
        msg.wrench.torque.x = -0.018
        msg.wrench.torque.z = -0.012
        assert self.wrench.publish(msg)

    def hover_trial(self, mode, label):
        self.set_control(0, False)
        self.period(3, "settle before load")
        if mode == 2:
            self.enter()
        self.mark(label)
        self.phase = label
        self.statuses, self.applied_rows = [], []
        self.load_wrench()
        try:
            self.period(12, label)
            assert len(self.statuses) > 250 and all(r.active_mode == mode for r in self.statuses)
            error = [math.dist(s.position_ned, self.target[0]) for s in self.statuses]
            i = self.integrator
            stats = dict(rms_m=math.sqrt(statistics.mean(e * e for e in error)),
                         peak_m=max(error), rate_integrals=[i.rollspeed_integ, i.pitchspeed_integ, i.yawspeed_integ],
                         final_delta=self.correction(self.applied), samples=len(error))
            self.audit[label] = stats
            if mode == 2:
                if label == "mass_bias":
                    assert stats["rms_m"] < 0.15 and stats["peak_m"] < 0.25, stats
                else:
                    assert self.applied.final_thrust_z < self.applied.native_thrust_z - 0.002, stats
                self.switch(label)
        finally:
            self.phase = ""
            self.clear.publish(self.entity)
        self.period(5, "force removed")

    def switch(self, label):
        self.mark(label + "_switch")
        entry = self.clock_us
        self.applied_rows, self.motor_rows = [self.applied], []
        self.set_control(0, False)
        self.wait(lambda: not self.applied.accepting and self.applied.blend == 0 and
                  max(map(abs, self.correction(self.applied))) < 1e-6, 3, "native recovered")
        self.period(0.12, "native settled")
        d = [self.correction(row) for row in self.applied_rows]
        totals = [(*row.final_torque, row.final_thrust_z) for row in self.applied_rows]
        def step(rows):
            return max(abs(float(a)-float(b)) for x,y in zip(rows, rows[1:]) for a,b in zip(x,y))
        first_zero = next(row.timestamp for row in self.applied_rows if row.blend == 0)
        ramp = [row.blend for row in self.applied_rows]
        assert len(ramp) > 40 and all(b <= a for a,b in zip(ramp, ramp[1:]))
        result = dict(case=label, seconds=(first_zero-entry)*1e-6,
                      delta_step=step(d), total_step=step(totals), motor_step=step(self.motor_rows))
        self.audit["switches"].append(result)
        assert 0.9 < result["seconds"] < 1.5 and result["total_step"] < 0.05 and result["motor_step"] < 0.08, result

    def check_fallback(self, name, flag):
        self.wait(lambda: self.status.fault_flags & flag and not self.status.output_enabled,
                  5, name + " gate")
        reason = self.status.reason
        self.wait(lambda: not self.applied.accepting and self.applied.blend == 0,
                  3, name + " PX4 fallback")
        self.block_requests = False
        self.injection = "none"
        self.period(0.8, "no automatic reentry")
        assert self.status.fault_flags & PregmeStatus.FAULT_REENTRY_REQUIRED
        assert not self.applied.accepting and max(map(abs, self.correction(self.applied))) < 1e-6
        assert self.mode.flag_control_position_enabled and self.mode.flag_control_rates_enabled
        self.audit["faults"][name] = reason

    def param(self, *args):
        result = subprocess.run([str(self.param_cli), *args], check=True, text=True, capture_output=True)
        return result.stdout.strip()

    def slew_fault(self):
        # A real PX4 rate-limited allocation, using all four stock motor slew parameters.
        self.enter()
        self.mark("actuator_limit")
        names = [f"CA_R{i}_SLEW" for i in range(4)]
        originals = [self.param("show", "-q", n) for n in names]
        try:
            for n in names:
                self.param("set", n, "30")
            self.period(1.3, "allocator parameter update")
            hover, yaw = self.target
            self.target = (hover[0], hover[1], hover[2]-0.7), yaw
            self.wait(lambda: self.status.fault_flags & PregmeStatus.FAULT_ALLOCATOR_STATUS,
                      3, "real allocator residual")
        finally:
            for n, val in zip(names, originals):
                self.param("set", n, val)
            self.target = self.hover
        self.check_fallback("actuator_limit", PregmeStatus.FAULT_REENTRY_REQUIRED)

    def run(self, bias_only):
        self.wait(lambda: self.params.service_is_ready() and self.applied and self.status and
                  self.vehicle and self.clock_us and self.status.simulation_context_valid and
                  self.status.validity_flags & 15 == 15, 30, "SITL DDS")
        self.set_control(0, False)
        origin = tuple(map(float, self.status.position_ned))
        yaw = self.yaw_of(self.status)
        self.target = origin, yaw
        self.period(1.5, "native heartbeat")
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1., 6.)
        self.wait(lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                  and self.vehicle.pre_flight_checks_pass, 8, "Offboard")
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.)
        self.wait(lambda: self.vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED, 8, "arm")
        self.hover = ((origin[0], origin[1], origin[2]-1.5), yaw)
        self.target = self.hover
        self.wait(lambda: self.status.position_ned[2] < origin[2]-1.3, 20, "takeoff")
        self.period(4, "settled")
        if bias_only:
            self.hover_trial(2, "mass_bias")
        else:
            for gains in ("stock", "half_i"):
                names = ("MC_ROLLRATE_I", "MC_PITCHRATE_I", "MC_YAWRATE_I", "MPC_Z_VEL_I_ACC")
                values = {n: float(self.param("show", "-q", n)) for n in names}
                self.audit[gains + "_gains"] = values
                try:
                    if gains == "half_i":
                        for n, v in values.items():
                            self.param("set", n, str(v * 0.5))
                        self.audit[gains + "_gains"] = {n:float(self.param("show", "-q", n)) for n in names}
                    for mode in (0,2):
                        self.hover_trial(mode, f"{gains}_mode{mode}")
                finally:
                    if gains == "half_i":
                        for n, v in values.items():
                            self.param("set", n, str(v))
            for fault, flag in (("imu_delay", PregmeStatus.FAULT_CONTROL_COMPUTATION),
                                ("reset_position", PregmeStatus.FAULT_ESTIMATOR_RESET),
                                ("lost_requests", PregmeStatus.FAULT_CONTROL_COMPUTATION)):
                self.enter()
                self.mark(fault)
                self.injection = fault
                self.block_requests = fault == "lost_requests"
                self.check_fallback(fault, flag)
            self.slew_fault()
        assert self.counts["thrust"] == self.counts["torque"] == self.unexpected_heartbeats == 0
        self.audit["external_wrench_setpoints"] = self.counts["thrust"] + self.counts["torque"]
        self.audit["requests"] = self.request_count
        self.mark("done")

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--param-cli", type=Path, required=True)
    parser.add_argument("--bias-only", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    probe = BoundedProbe(args.output, args.param_cli)
    try:
        probe.run(args.bias_only)
    finally:
        probe.clear.publish(probe.entity)
        try:
            probe.set_control(0, False)
            probe.land()
        finally:
            args.output.write_text(json.dumps(probe.audit, indent=2) + "\n")
            probe.destroy_node()
            rclpy.shutdown()

if __name__ == "__main__":
    main()
