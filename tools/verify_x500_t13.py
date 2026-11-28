"""Execute one paired x500 SITL flight. The plant input uses Gazebo world ENU axes."""

import argparse
import json
import math
import os
import subprocess
import time
from pathlib import Path

import rclpy
from eso_interfaces.msg import PregmeAllocation
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.transport13 import Node as Gazebo
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus

from verify_sitl_x500 import Probe
from probe_process import run_pumped
from x500_t13_scenario import AUTHORITY, CASES, FAULT_S, LOADS, reference


class Trial(Probe):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.which = args.mode
        self.fault = CASES[args.seed]
        self.t0 = 0
        self.origin = None
        self.drive = False
        self.applied = self.delayed = None
        self.resource = []
        self.last_resource = 0
        self.gazebo = Gazebo()
        self.wrench = self.gazebo.advertise("/world/default/wrench/persistent", EntityWrench)
        self.clear = self.gazebo.advertise("/world/default/wrench/clear", Entity)
        self.entity = Entity(type=Entity.MODEL, name="x500_0")
        self.reference_pub = self.create_publisher(TrajectorySetpoint, "/pregme_test/reference", 10)
        if self.which != 3:
            self.heartbeat_pub = self.create_publisher(
                OffboardControlMode, "/fmu/in/offboard_control_mode", 10
            )
            self.setpoint_pub = self.create_publisher(
                TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10
            )
        self.observe(PregmeAllocation, "/fmu/out/pregme_allocation", self.save("applied"))
        self.timer = self.create_timer(0.02, self.tick)

    def relay_position(self, message):
        # One recorded DDS position sample of delay on the companion branch, for all modes.
        previous, self.delayed = self.delayed, message
        if previous is not None:
            super().relay_position(previous)

    def tick(self):
        if self.origin is None:
            return
        t = self.elapsed()
        p, v, a, yaw, rate = reference(t, self.origin)
        msg = TrajectorySetpoint(
            timestamp=self.clock_us,
            position=p,
            velocity=v,
            acceleration=a,
            jerk=[math.nan] * 3,
            yaw=yaw,
            yawspeed=rate,
        )
        self.reference_pub.publish(msg)
        if self.drive:
            self.heartbeat_pub.publish(OffboardControlMode(timestamp=self.clock_us, position=True))
            self.setpoint_pub.publish(msg)
        if self.t0 and self.clock_us - self.last_resource >= 250000:
            proc = Path(f"/proc/{self.args.pid}")
            stat = (proc / "stat").read_text().rsplit(") ", 1)[1].split()
            self.resource.append(
                [
                    self.clock_us,
                    time.monotonic(),
                    (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK"),
                    int(stat[21]) * os.sysconf("SC_PAGE_SIZE") / 1048576,
                ]
            )
            self.last_resource = self.clock_us

    def elapsed(self):
        return (self.clock_us - self.t0) * 1e-6 if self.t0 else 0.0

    def at(self, t):
        self.wait(lambda: self.elapsed() >= t, max(4, 3 * (t - self.elapsed()) + 4), f"phase {t}")

    def load(self, force, torque):
        if force is None:
            assert self.clear.publish(self.entity)
            return
        msg = EntityWrench(entity=self.entity)
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = torque
        assert self.wrench.publish(msg)

    def mark(self, name):
        super().mark(name)
        print(name, self.clock_us, flush=True)

    def motor_parameter(self, name, value):
        requested = time.monotonic_ns()
        # Four sequential CLI writes used to block the one-sample position relay
        # long enough to trip the 60 ms causal-input guard before the fault load.
        run_pumped([self.args.param_cli, "set", name, str(value)],
                   lambda: rclpy.spin_once(self, timeout_sec=0.001))
        self.evidence.setdefault("parameter_writes", []).append(dict(name=name, value=value,
            request_monotonic_ns=requested, return_monotonic_ns=time.monotonic_ns(),
            last_observed_px4_us=self.clock_us))

    def run_trial(self):
        self.wait(
            lambda: self.params.service_is_ready()
            and self.status
            and self.vehicle
            and self.applied
            and self.status.simulation_context_valid
            and self.status.validity_flags & 31 == 31
            and self.clock_us >= 14_000_000
            and self.vehicle.pre_flight_checks_pass,
            90,
            "fresh x500 ready",
        )
        self.set_control(0, False)  # acknowledge ground EKF initialization resets
        tick = self.clock_us
        self.wait(lambda: self.clock_us - tick >= 300000, 3, "native reset acknowledgement")
        s = self.status
        w, x, y, z = s.attitude_wxyz
        self.evidence["initial"] = list(map(float, s.position_ned)) + [
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        ]
        if self.which == 3:
            self.set_control(3, True)
            self.wait(lambda: self.status.offboard_preparing, 6, "full heartbeat")
        else:
            self.origin = json.loads(self.args.origin.read_text())["origin"]
            self.set_control(1 if self.which == 1 else 0, False)
            self.drive = True
        warm = self.clock_us
        self.wait(lambda: self.clock_us - warm >= 1_500_000, 8, "heartbeat warmup")
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.wait(
            lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD, 8, "offboard"
        )
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        if self.which == 3:
            self.wait(lambda: self.physical_samples, 8, "full control starts")
            first = self.physical_samples[0]
            self.origin = list(map(float, first.reference_position_ned)) + [
                float(first.reference_yaw_ned)
            ]
            self.t0 = first.reference_timestamp
        else:
            self.wait(lambda: self.vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED, 8, "armed")
            self.t0 = self.clock_us
        self.evidence.pop("publishers", None)
        self.evidence.update(
            origin=self.origin, t0=self.t0, mode=self.which, seed=self.args.seed, fault=self.fault
        )
        self.at(8)
        if self.args.airborne_request:
            self.mark("airborne_request")
            assert self.status.position_ned[2] < self.origin[2] - .65
            self.set_control(3, True)
            self.at(8.5)
            assert self.status.requested_mode == 3 and self.status.fault_flags & self.status.FAULT_GROUND_ADMISSION
            assert not self.status.offboard_preparing and not self.status.output_enabled
            assert self.counts["thrust"] == self.counts["torque"] == 0
            self.set_control(0, False)
            self.mark("airborne_request_end")
        if self.which == 2:
            self.set_control(2, True)
            self.wait(
                lambda: self.status.active_mode == 2
                and self.applied.accepting
                and self.applied.blend == 1,
                5,
                "compensation engaged",
            )
        for i, (t, force, torque) in enumerate(LOADS):
            self.at(t)
            assert self.status.active_mode == self.which, self.status.reason
            self.load(force, torque)
            self.mark("load_" + str(i))
        self.at(21)
        assert self.status.active_mode == self.which, self.status.reason
        challenge = AUTHORITY.get(self.fault)
        if challenge:
            motors, slew_s, force, torque = challenge
            names = [f"CA_R{i}_SLEW" for i in motors]
            for name in names:
                self.motor_parameter(name, slew_s)
        self.at(FAULT_S)
        self.mark("fault")
        if challenge:
            self.load(force, torque)
        else:
            self.injection = self.fault
        self.at(FAULT_S + 1.35)
        self.mark("restore")
        self.load(None, None)
        self.injection = "none"
        if challenge:
            for name in (reversed(names) if self.args.reverse_release else names):
                self.motor_parameter(name, 0)
        self.at(FAULT_S + 3.0)
        self.mark("mission_loss")
        # Native missions lose their external position source here. Mode 3 must have
        # stopped on an actual gate violation; for a subthreshold load, explicitly end it.
        self.evidence["terminal_mode"] = int(self.status.active_mode)
        self.evidence["terminal_reason"] = self.status.reason
        if self.which == 3 and self.status.output_enabled:
            self.set_control(0, False)
        self.drive = False
        self.wait(
            lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
            10,
            "Offboard loss landing",
        )
        self.mark("land_observed")
        self.wait(
            lambda: self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED, 25, "land and disarm"
        )
        self.mark("disarmed")
        self.evidence["resource"] = self.resource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", type=int, choices=range(4))
    parser.add_argument("seed", type=int, choices=CASES)
    parser.add_argument("directory", type=Path)
    parser.add_argument("origin", type=Path)
    parser.add_argument("pid", type=int)
    parser.add_argument("param_cli")
    parser.add_argument("--reverse-release", action="store_true")
    parser.add_argument("--airborne-request", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    trial = Trial(args)
    try:
        trial.run_trial()
        (args.directory / "flight.json").write_text(json.dumps(trial.evidence, indent=2) + "\n")
    finally:
        trial.clear.publish(trial.entity)
        trial.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
