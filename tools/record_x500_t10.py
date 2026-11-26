"""Prepare a stock x500 audit overlay and record T10 simulator-side evidence."""

import argparse
import csv
import math
import time
from pathlib import Path
from shutil import copy2
from threading import Lock


JOINTS = "/t10/x500/joints"
ODOMETRY = "/t10/x500/odometry"


def prepare(px4_root, output):
    """Add recording-only systems without editing PX4, world physics or motor plugins."""
    stock = px4_root / "Tools/simulation/gz/models/x500"
    destination = output / "models/x500"
    destination.mkdir(parents=True, exist_ok=True)
    copy2(stock / "model.config", destination / "model.config")
    model = (stock / "model.sdf").read_text()
    plugins = f"""
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>{JOINTS}</topic>
      <joint_name>rotor_0_joint</joint_name>
      <joint_name>rotor_1_joint</joint_name>
      <joint_name>rotor_2_joint</joint_name>
      <joint_name>rotor_3_joint</joint_name>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_topic>{ODOMETRY}</odom_topic>
      <odom_frame>world</odom_frame>
      <odom_publish_frequency>100</odom_publish_frequency>
      <dimensions>3</dimensions>
    </plugin>
"""
    if model.count("</model>") != 1:
        raise ValueError("expected stock x500 model")
    (destination / "model.sdf").write_text(model.replace("</model>", plugins + "  </model>"))
    env = px4_root / "build/px4_sitl_default/rootfs/gz_env.sh"
    if not env.is_file():
        raise FileNotFoundError(f"missing PX4 SITL build environment {env}")
    (output / "gz_env.sh").write_text(
        f'. "{env}"\nexport PX4_GZ_MODELS="{output / "models"}"\nexport GZ_SIM_RESOURCE_PATH="{output / "models"}:$GZ_SIM_RESOURCE_PATH"\n'
    )


def capture(output, model_name, world):
    import rclpy
    from gz.msgs10.actuators_pb2 import Actuators
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_wrench_pb2 import EntityWrench
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.transport13 import Node
    from px4_msgs.msg import (
        ActuatorMotors, ControlAllocatorStatus, SensorCombined, VehicleAngularVelocity,
        VehicleAttitude, VehicleCommand, VehicleLocalPosition, VehicleStatus, VehicleThrustSetpoint,
        VehicleTorqueSetpoint,
    )
    from verify_shadow_x500 import ShadowProbe

    def vector(value):
        return value.x, value.y, value.z

    def stamp(header):
        return header.stamp.sec * 1_000_000 + header.stamp.nsec // 1000

    class Capture(ShadowProbe):
        def __init__(self):
            super().__init__(None)
            self.gz = Node()
            self.wrench_pub = self.gz.advertise(f"/world/{world}/wrench/persistent", EntityWrench)
            self.clear_pub = self.gz.advertise(f"/world/{world}/wrench/clear", Entity)
            self.entity = Entity(name=model_name, type=Entity.MODEL)
            self.gazebo_commands = f"/{model_name}/command/motor_speed"
            self.files = {}
            self.lock = Lock()
            self.open_csv("joints", ["sim_us"] + [f"rotor{i}_rad_s" for i in range(4)])
            self.open_csv("motor_speed", ["clock_us"] + [f"rotor{i}_rad_s" for i in range(4)])
            self.open_csv("odometry", [
                "sim_us", "east_m", "north_m", "up_m", "qw", "qx", "qy", "qz",
            ])
            self.open_csv("dds_arrivals", ["topic", "clock_us", "published_us", "sample_us"])
            self.open_csv("phases", [
                "phase", "sim_us", "force_e", "force_n", "force_u",
                "torque_e", "torque_n", "torque_u",
            ])
            self.gz.subscribe(Model, JOINTS, self.record_joints)
            self.gz.subscribe(Odometry, ODOMETRY, self.record_odometry)
            self.gz.subscribe(Actuators, self.gazebo_commands, self.record_motor_speed)
            for name, kind in (
                ("vehicle_local_position", VehicleLocalPosition),
                ("vehicle_attitude", VehicleAttitude),
                ("vehicle_angular_velocity", VehicleAngularVelocity),
                ("vehicle_thrust_setpoint", VehicleThrustSetpoint),
                ("vehicle_torque_setpoint", VehicleTorqueSetpoint),
                ("control_allocator_status", ControlAllocatorStatus),
                ("actuator_motors", ActuatorMotors), ("sensor_combined", SensorCombined),
            ):
                self.observe(kind, f"/fmu/out/{name}", self.record_dds(name))

        def open_csv(self, name, fields):
            stream = (output / f"{name}.csv").open("w", newline="", encoding="utf-8")
            writer = csv.writer(stream)
            writer.writerow(fields)
            self.files[name] = stream, writer

        def record(self, name, row):
            with self.lock:
                if name in self.files:
                    self.files[name][1].writerow(row)

        def close(self):
            self.disconnect_truth()
            self.gz.unsubscribe(self.gazebo_commands)
            with self.lock:
                for stream, _ in self.files.values():
                    stream.close()
                self.files.clear()

        def record_joints(self, msg):
            expected = [f"rotor_{i}_joint" for i in range(4)]
            speeds = {joint.name.split("::")[-1]: joint.axis1.velocity for joint in msg.joint}
            if all(name in speeds for name in expected):
                self.record("joints", [stamp(msg.header)] + [speeds[name] for name in expected])

        def record_motor_speed(self, msg):
            if len(msg.velocity) >= 4:
                self.record("motor_speed", [self.clock_us] + list(msg.velocity[:4]))

        def record_odometry(self, msg):
            pos, q = msg.pose.position, msg.pose.orientation
            self.record("odometry", [stamp(msg.header), *vector(pos), q.w, q.x, q.y, q.z])

        def disconnect_truth(self):
            self.gz.unsubscribe(JOINTS)
            self.gz.unsubscribe(ODOMETRY)

        def record_dds(self, name):
            def receive(msg):
                sample = getattr(msg, "timestamp_sample", msg.timestamp)
                self.record("dds_arrivals", [name, self.clock_us, msg.timestamp, sample])
            return receive

        def mark(self, name, force=(0., 0., 0.), torque=(0., 0., 0.)):
            self.record("phases", [name, self.clock_us, *force, *torque])

        def run_for(self, seconds, label):
            start = self.clock_us
            self.wait(lambda: self.clock_us - start >= 1e6 * seconds, seconds * 1.8 + 5, label)

        def wrench(self, name, force, torque, seconds):
            self.mark(name, force, torque)
            msg = EntityWrench(entity=self.entity)
            for axis, value in zip("xyz", force):
                setattr(msg.wrench.force, axis, value)
            for axis, value in zip("xyz", torque):
                setattr(msg.wrench.torque, axis, value)
            if not self.wrench_pub.publish(msg):
                raise RuntimeError("could not publish Gazebo wrench")
            try:
                self.run_for(seconds, name)
            finally:
                self.clear_pub.publish(self.entity)

        def run_audit(self):
            self.wait(lambda: self.status and self.vehicle and self.params.service_is_ready()
                      and self.clock_us > 0 and self.status.eso_update_count > 20,
                      30, "shadow DDS ready")
            assert not self.status.output_enabled
            self.mark("ground")
            self.run_for(5, "ground")
            origin = tuple(map(float, self.status.position_ned))
            yaw = self.yaw_of(self.status)
            self.target = origin, yaw
            self.run_for(1.5, "native Offboard heartbeat")
            self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.wait(lambda: self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                      and self.vehicle.pre_flight_checks_pass, 8, "native Offboard")
            self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            self.wait(lambda: self.vehicle.arming_state == VehicleStatus.ARMING_STATE_ARMED,
                      8, "native arming")
            hover = (origin[0], origin[1], origin[2] - 1.5)
            self.target = hover, yaw
            self.wait(lambda: self.status.position_ned[2] < origin[2] - 1.3,
                      18, "native takeoff")
            self.run_for(4, "settling")
            # Reinitialize the shadow history at the settled flight condition.
            self.set_control(0, False)
            self.set_control(1, False)
            self.wait(lambda: self.status.position_eso_status == 1
                      and self.status.attitude_eso_status == 1, 8, "airborne observer")
            self.mark("hover")
            self.run_for(12, "hover")

            self.mark("excitation")
            start = self.clock_us
            deadline = time.monotonic() + 45
            while self.clock_us - start < 22_000_000:
                if time.monotonic() > deadline:
                    raise TimeoutError("excitation exceeded wall-clock watchdog")
                t = (self.clock_us - start) * 1e-6
                self.target = (
                    hover[0] + 0.36 * math.sin(1.08 * t),
                    hover[1] + 0.32 * math.sin(0.83 * t),
                    hover[2] + 0.24 * math.sin(0.62 * t),
                ), yaw + 0.24 * math.sin(0.73 * t)
                rclpy.spin_once(self, timeout_sec=0.02)
            self.target = hover, yaw
            self.mark("settled")
            self.run_for(8, "return to hover")

            # Gazebo wrench axes are ENU. Select a known world torque from the
            # nominal FRD attitude so all three body axes are distinguishable.
            c, s = math.cos(yaw), math.sin(yaw)
            roll, pitch, yaw_torque = 0.034, -0.030, 0.030
            torque = (s * roll + c * pitch, c * roll - s * pitch, -yaw_torque)
            force = (-0.65, 1.30, -0.40)
            self.wrench("positive", force, torque, 32)
            self.mark("recovery")
            self.run_for(12, "force removed")
            self.wrench("negative", tuple(-v for v in force), tuple(-v for v in torque), 37)
            self.mark("final_hover")
            self.run_for(8, "final hover")

            self.disconnect_truth()
            self.mark("truth_disconnected")
            count = self.status.eso_update_count
            self.run_for(5, "run with truth recorders disconnected")
            assert self.status.eso_update_count > count + 100
            assert not self.status.output_enabled
            assert self.counts["thrust"] == self.counts["torque"] == 0
            assert self.unexpected_heartbeats == 0
            self.mark("done")
            print("T10 capture completed with both observers active and no shadow control writes",
                  flush=True)

    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    probe = Capture()
    try:
        probe.run_audit()
    finally:
        try:
            probe.clear_pub.publish(probe.entity)
            probe.land()
        finally:
            probe.close()
            probe.destroy_node()
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    overlay = modes.add_parser("prepare")
    overlay.add_argument("--px4-root", type=Path, required=True)
    record = modes.add_parser("capture")
    record.add_argument("--model", default="x500_0")
    record.add_argument("--world", default="default")
    for mode in (overlay, record):
        mode.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.mode == "prepare":
        prepare(args.px4_root.resolve(), args.output.resolve())
    else:
        capture(args.output, args.model, args.world)


if __name__ == "__main__":
    main()
