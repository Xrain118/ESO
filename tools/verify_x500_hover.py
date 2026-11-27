"""Independent native-hover handover/rejection SITL protocol."""
import argparse
import json
import math
from pathlib import Path
import rclpy
from eso_interfaces.msg import HoverHandover
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
    VehicleStatus, VehicleThrustSetpoint, VehicleTorqueSetpoint, VehicleAngularVelocity,
    VehicleControlMode)
from rclpy.qos import qos_profile_sensor_data
from verify_sitl_x500 import Probe

class HoverProbe(Probe):
    def __init__(self, case):
        super().__init__()
        self.case=case
        self.hover=None
        self.drive=False
        self.target=None
        self.research_count=0
        self.injection="none"
        self.heartbeat_pub=self.create_publisher(OffboardControlMode,"/fmu/in/offboard_control_mode",10)
        self.setpoint_pub=self.create_publisher(TrajectorySetpoint,"/fmu/in/trajectory_setpoint",10)
        self.observe(HoverHandover,"/eso/pregme/hover_handover",self.save("hover"))
        self.observe(OffboardControlMode,"/pregme_test/research_heartbeat",self.research)
        for cls,topic,key in [(VehicleThrustSetpoint,"vehicle_thrust_setpoint","native_thrust"),
                              (VehicleTorqueSetpoint,"vehicle_torque_setpoint","native_torque"),
                              (VehicleAngularVelocity,"vehicle_angular_velocity","gyro"),
                              (VehicleControlMode,"vehicle_control_mode","control_mode")]:
            pub=self.create_publisher(cls,"/pregme_test/"+key,qos_profile_sensor_data)
            self.observe(cls,"/fmu/out/"+topic,self.forward(pub,key))
        self.timer=self.create_timer(.01,self.tick_native)

    def forward(self,pub,key):
        def cb(m):
            if self.injection == "drop_"+key: return
            if key=="gyro" and self.injection=="innovation":
                m.xyz[0] += .12 if (m.timestamp_sample//10000)%2 else -.12
            pub.publish(m)
        return cb

    def relay_allocator(self,m):
        if self.injection!="drop_allocator": super().relay_allocator(m)

    def research(self,m):
        self.research_count+=1
        self.heartbeat_pub.publish(m)

    def tick_native(self):
        if not self.drive or self.target is None: return
        self.heartbeat_pub.publish(OffboardControlMode(timestamp=self.clock_us,position=True))
        self.setpoint_pub.publish(TrajectorySetpoint(timestamp=self.clock_us,
            position=self.target,velocity=[0.,0.,0.],acceleration=[0.,0.,0.],
            jerk=[math.nan]*3,yaw=.6 if self.case=="yaw" else 0.,yawspeed=0.))

    def duration(self,seconds):
        start=self.clock_us
        self.wait(lambda:self.clock_us-start>=seconds*1e6,seconds*4+5,"observation window")

    def mark(self,label):
        super().mark(label)
        print(label,self.clock_us, "hover", self.hover, flush=True)

    def run(self):
        self.wait(lambda:self.params.service_is_ready() and self.status and self.vehicle and
            self.hover and self.clock_us>=14000000 and self.vehicle.pre_flight_checks_pass and
            self.status.validity_flags&31==31,90,"ready")
        self.wait_for_recorder()
        self.set_control(0,False)
        self.target=list(map(float,self.status.position_ned))
        self.target[2]-=1.
        self.mark("ground")
        self.drive=True
        self.duration(1.5)
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,1.,6.)
        self.wait(lambda:self.vehicle.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD,8,"native offboard")
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,1.)
        self.wait(lambda:self.vehicle.arming_state==VehicleStatus.ARMING_STATE_ARMED,8,"armed")
        self.mark("armed")
        self.duration(10)
        self.evidence["target"]=self.target
        self.mark("hover_wait")
        self.wait(lambda:self.hover.phase==1,90,"converged hover admission")
        self.mark("ready")
        topics=["/pregme_test/research_heartbeat","/fmu/in/offboard_control_mode",
                "/fmu/in/vehicle_thrust_setpoint","/fmu/in/vehicle_torque_setpoint",
                "/fmu/in/actuator_motors","/fmu/in/actuator_servos"]
        self.evidence["writers"]={t:[e.node_name for e in self.get_publishers_info_by_topic(t)] for t in topics}
        assert self.evidence["writers"][topics[0]]==["pregme_control"]
        assert self.evidence["writers"][topics[1]]==["pregme_sitl_probe"]
        assert all(self.evidence["writers"][t]==["pregme_control"] for t in topics[2:4])
        assert all(not self.evidence["writers"][t] for t in topics[4:])
        if self.case=="reject":
            for fault,bit in [("drop_native_thrust",8),("drop_native_torque",8),
                              ("drop_allocator",4),("innovation",32)]:
                self.injection=fault
                self.duration(.2)
                self.wait(lambda:self.hover.denial_flags&bit,3,"fault visible")
                self.mark(fault)
                before=(self.research_count,self.counts["thrust"],self.counts["torque"])
                self.set_control(3,True)
                self.duration(.6)
                assert before==(self.research_count,self.counts["thrust"],self.counts["torque"])
                assert self.mode.flag_control_position_enabled and self.mode.flag_control_rates_enabled
                assert not self.status.output_enabled and not self.status.offboard_preparing
                self.evidence.setdefault("rejections",[]).append(dict(fault=fault,denial=self.hover.denial_flags,
                    output_delta=[0,0,0]))
                self.set_control(0,False)
                self.injection="none"
                self.wait(lambda:self.hover.phase==1,90,"reconverged")
        else:
            if self.case=="timeout": self.injection="drop_control_mode"
            self.drive=False
            self.mark("request")
            self.set_control(3,True)
            if self.case=="timeout":
                self.wait(lambda:self.status.fault_flags&self.status.FAULT_REENTRY_REQUIRED,5,"transition timeout")
                assert self.counts["thrust"]==self.counts["torque"]==0
                self.injection="none"
            else:
                self.wait(lambda:self.status.active_mode==3 and self.hover.phase==3,5,"hover takeover")
                self.mark("active")
                self.duration(8)
                assert self.status.output_enabled,self.status.reason
                assert len(self.physical_samples)>100
                error=max(math.dist(s.position_ned,self.target) for s in self.physical_samples)
                assert error<=.15,error
                self.evidence["max_tracking_error_m"]=error
                self.mark("hold_end")
        self.mark("land")
        self.drive=False
        self.set_control(0,False)
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND,0.)
        self.wait(lambda:self.vehicle.arming_state!=VehicleStatus.ARMING_STATE_ARMED,35,"disarmed landing")
        self.mark("disarmed")
        self.duration(1)
        self.evidence.update(case=self.case,research_heartbeat_count=self.research_count,counts=self.counts,passed=True)

def main():
    p=argparse.ArgumentParser();p.add_argument("case");p.add_argument("--evidence",type=Path,required=True)
    a=p.parse_args();rclpy.init();n=HoverProbe(a.case)
    try: n.run()
    finally:
        a.evidence.write_text(json.dumps(n.evidence,indent=2)+"\n")
        n.destroy_node();rclpy.shutdown()
if __name__=="__main__": main()
