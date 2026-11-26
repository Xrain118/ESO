"""Run a read-only shadow comparison and resource checks against PX4 gz_x500."""

import argparse
import math
import os
from pathlib import Path
import statistics
import time

import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus
from rclpy.serialization import serialize_message

from verify_sitl_x500 import Probe


class ShadowProbe(Probe):
    def __init__(self, node_pid):
        super().__init__()
        self.node_pid = node_pid
        self.target = None
        self.phase = ""
        self.statuses = []
        self.motor_rows = []
        self.native_heartbeats = 0
        self.unexpected_heartbeats = 0
        self.position_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10
        )
        self.native_mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10
        )
        self.observe(OffboardControlMode, "/fmu/in/offboard_control_mode", self.check_heartbeat)
        self.timer = self.create_timer(0.05, self.drive_native)

    def save(self, field):
        def receive(message):
            setattr(self, field, message)
            if field == "motors" and self.phase:
                motors = tuple(float(x) for x in message.control[:4])
                if all(math.isfinite(x) for x in motors):
                    self.motor_rows.append(motors)
        return receive

    def save_status(self, message):
        self.status = message
        if self.phase:
            self.statuses.append(message)

    def check_heartbeat(self, message):
        self.native_heartbeats += 1
        if not message.position or message.thrust_and_torque or message.direct_actuator:
            self.unexpected_heartbeats += 1

    def drive_native(self):
        if self.target is None:
            return
        mode = OffboardControlMode(timestamp=self.clock_us, position=True)
        self.native_mode_pub.publish(mode)
        position, yaw = self.target
        unset = [float("nan")] * 3
        trajectory = TrajectorySetpoint(
            timestamp=self.clock_us, position=list(position), velocity=unset,
            acceleration=unset, jerk=unset, yaw=yaw, yawspeed=float("nan"),
        )
        self.position_pub.publish(trajectory)

    def capture(self, phase, wall_seconds):
        self.phase = phase
        self.statuses = []
        self.motor_rows = []
        start = time.monotonic()
        self.wait(lambda: time.monotonic() - start >= wall_seconds, wall_seconds + 2, phase)
        self.phase = ""
        return self.statuses, self.motor_rows

    def cpu_seconds(self):
        stat = Path(f"/proc/{self.node_pid}/stat").read_text().rsplit(") ", 1)[1].split()
        return (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK")

    @staticmethod
    def yaw_of(status):
        w, x, y, z = status.attitude_wxyz
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    @staticmethod
    def usable(rows):
        return [
            row for row in rows if row.active_mode == 1 and row.position_eso_status == 1
            and row.attitude_eso_status == 1
        ]

    @staticmethod
    def summarize(label, rows):
        usable = ShadowProbe.usable(rows)
        assert len(usable) > len(rows) * 0.8 and len(usable) > 100, (
            label, len(usable), len(rows), rows[-1].reason if rows else "no status",
        )
        position_z = statistics.mean(float(row.position_eso_disturbance_hat_ned_m_s2[2])
                                     for row in usable)
        angular = max(abs(float(x)) for row in usable
                      for x in row.attitude_eso_disturbance_hat_frd_rad_s2)
        assert math.isfinite(position_z) and math.isfinite(angular)
        print(f"{label} valid={len(usable)}/{len(rows)} mean_delta_z_m_s2={position_z:.4f} "
              f"max_abs_delta_omega_rad_s2={angular:.4f}", flush=True)

    def run_shadow(self):
        self.wait(lambda: self.params.service_is_ready() and self.status and self.vehicle
                  and self.clock_us > 0 and self.status.validity_flags & 0x1f == 0x1f,
                  30, "native DDS ready")
        assert self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED
        self.set_control(1, True)
        self.wait(lambda: self.status.eso_update_count > 50, 10, "static estimates")
        self.summarize("static", self.capture("static", 6)[0])
        assert self.counts == dict(heartbeat=0, thrust=0, torque=0)
        self.set_control(0, False)
        origin = tuple(map(float, self.status.position_ned))
        yaw = self.yaw_of(self.status)
        hover = (origin[0], origin[1], origin[2] - 1.0)
        # Enter native position Offboard on the ground with a stationary target.
        self.target = origin, yaw
        warmup = self.clock_us
        self.wait(lambda: self.clock_us - warmup > 1_500_000, 8, "native position heartbeat")
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.wait(lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                  and self.vehicle.pre_flight_checks_pass, 8, "native Offboard")
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.wait(lambda: self.vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED,
                  8, "native arming")
        self.target = hover, yaw
        self.wait(lambda: self.status.position_ned[2] < origin[2] - 0.85,
                  15, "native takeoff")
        settled_at = self.clock_us
        self.wait(lambda: self.clock_us - settled_at > 4_000_000, 10, "native hover settled")
        _, motors0 = self.capture("mode0", 10)
        self.set_control(1, True)
        self.wait(lambda: self.status.position_eso_status == 1
                  and self.status.attitude_eso_status == 1, 8, "shadow hover estimates")
        start_cpu = self.cpu_seconds()
        start_wall = time.monotonic()
        rows, motors1 = self.capture("mode1", 60)
        cpu = (self.cpu_seconds() - start_cpu) / (time.monotonic() - start_wall) * 100
        self.summarize("hover", rows)
        assert len(motors0) > 100 and len(motors1) > 100
        means0 = [statistics.mean(motor) for motor in zip(*motors0)]
        means1 = [statistics.mean(motor) for motor in zip(*motors1)]
        difference = max(abs(a - b) for a, b in zip(means0, means1))
        assert self.mode.flag_control_position_enabled and self.mode.flag_control_rates_enabled
        jitter = sorted(abs(row.shadow_status_interval_ns * 1e-6 - 20.0)
                        for row in rows if row.shadow_status_interval_ns)
        p99 = jitter[math.ceil(0.99 * len(jitter)) - 1]
        status_bps = statistics.mean(len(serialize_message(row)) for row in rows) * 50
        print(f"cpu_percent={cpu:.3f} p99_status_jitter_ms={p99:.3f} "
              f"status_bytes_per_second={status_bps:.0f} motor_mean_delta={difference:.6f} "
              f"mode0_motor_means={means0} mode1_motor_means={means1}", flush=True)
        assert difference < 0.01, difference

        self.target = hover, yaw + 0.18
        self.summarize("yaw_maneuver", self.capture("yaw", 8)[0])
        yaw_change = math.remainder(self.yaw_of(self.status) - yaw, 2 * math.pi)
        assert 0.10 < yaw_change < 0.25, yaw_change
        assert self.counts["thrust"] == self.counts["torque"] == 0
        assert self.unexpected_heartbeats == 0
        assert self.native_heartbeats > 100
        print(f"mode1 forwarded commands=0; observed yaw response={yaw_change:.3f} rad",
              flush=True)
        assert cpu < 20.0 and p99 < 2.0 and status_bps < 50_000, "shadow budget exceeded"

    def land(self):
        if self.vehicle and self.vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED:
            self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0)
            self.wait(lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
                      8, "native land")
            self.target = None
            self.wait(lambda: self.vehicle.arming_state != VehicleStatus.ARMING_STATE_ARMED,
                      25, "native land and disarm")
        self.target = None
        if self.vehicle:
            self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 3.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node-pid", type=int, required=True)
    args = parser.parse_args()
    rclpy.init()
    probe = ShadowProbe(args.node_pid)
    try:
        probe.run_shadow()
    finally:
        try:
            probe.land()
            if probe.params.service_is_ready():
                probe.set_control(0, False)
        finally:
            probe.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
