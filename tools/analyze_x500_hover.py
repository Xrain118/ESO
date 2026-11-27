"""Frozen hover acceptance: 2e-6 wrench tolerance; mixer-bound motor step
plus .002; .15 m tracking; .2 rad tilt. Checks DDS ownership and ULog truth."""
import json
import sys
from pathlib import Path
import numpy as np
import yaml
from analyze_x500_t12 import read_bag,matrix_from_rotors
from x500_recovery import native_sample,recovery

def analyze(root):
    f=json.loads((root/"flight.json").read_text())
    assert f.get("passed"),f
    d=read_bag(next((root/"dds").glob("*.db3")))
    h=d["/eso/pregme/hover_handover"]
    hb=d["/pregme_test/research_heartbeat"]
    thrust=d["/fmu/in/vehicle_thrust_setpoint"]
    torque=d["/fmu/in/vehicle_torque_setpoint"]
    result={"case":f["case"]}
    phases=f["phases_us"]
    if f["case"]=="reject":
        assert not hb and not thrust and not torque
        assert len(f["rejections"])==4
        for row in f["rejections"]:
            native_sample(d,phases[row["fault"]])
        result["rejections"]=f["rejections"]
    else:
        assert hb
        first=hb[0].timestamp
        ready=[m for m in h if m.phase==1 and m.timestamp<=first]
        assert ready
        pre=ready[-1]
        assert pre.timestamp_sample-pre.converged_since>=1000000
        window=[m for m in h if pre.converged_since<=m.timestamp_sample<=pre.timestamp_sample and m.timestamp<=first]
        assert window and all(m.denial_flags in (0,128) and m.position_valid and m.attitude_valid for m in window)
        samples=sorted(set(m.timestamp_sample for m in window))
        assert max(np.diff(samples))<=60000
        assert pre.position_valid and pre.attitude_valid
        assert max(abs(x) for x in pre.position_innovation)<=.05
        assert max(abs(x) for x in pre.attitude_innovation)<=.05
        assert 0<=first-pre.native_publication<=60000
        result["converged_us"]=pre.timestamp_sample-pre.converged_since
        if f["case"]=="timeout":
            assert not thrust and not torque
            assert any(m.phase==5 for m in h)
        else:
            assert len(thrust)==len(torque)>500
            assert [m.timestamp_sample for m in thrust]==[m.timestamp_sample for m in torque]
            out_t=thrust[0].timestamp
            active=next(m for m in h if m.phase==3)
            native_t=[m for m in d["/fmu/out/vehicle_thrust_setpoint"] if m.timestamp<out_t]
            native_q=[m for m in d["/fmu/out/vehicle_torque_setpoint"] if m.timestamp<out_t]
            t_by_sample={m.timestamp_sample:m for m in native_t}
            q_by_sample={m.timestamp_sample:m for m in native_q}
            allocated={m.timestamp_sample for m in d["/fmu/out/pregme_allocation"] if m.timestamp<out_t}
            common=[k for k in t_by_sample.keys()&q_by_sample.keys()&allocated
                    if t_by_sample[k].timestamp==q_by_sample[k].timestamp]
            assert max(common)==active.native_sample
            nt,nq=t_by_sample[max(common)],q_by_sample[max(common)]
            assert nt.timestamp_sample==nq.timestamp_sample==active.native_sample
            assert nt.timestamp==nq.timestamp==active.native_publication
            seed=np.array([*nq.xyz,-nt.xyz[2]])
            np.testing.assert_allclose(seed,active.native_command,rtol=0,atol=0)
            cfg=yaml.safe_load((root/"profile.yaml").read_text())["pregme_control"]["ros__parameters"]["full_control"]
            rates=np.array([*cfg["torque_rate_per_s"],cfg["thrust_rate_per_s"]])
            dt=(out_t-nt.timestamp)*1e-6
            assert 0<dt<=.06
            delta=abs(np.array([*torque[0].xyz,-thrust[0].xyz[2]])-seed)
            assert np.all(delta<=rates*dt+2e-6),(delta,rates*dt)
            # DDS may omit one half of a later native sample. Also check against
            # each last actual native channel, using its own publication interval.
            last_t,last_q=native_t[-1],native_q[-1]
            actual_delta=abs(np.array([*torque[0].xyz,-thrust[0].xyz[2]])-
                             np.array([*last_q.xyz,-last_t.xyz[2]]))
            actual_bound=rates*np.array([out_t-last_q.timestamp]*3+[out_t-last_t.timestamp])*1e-6+2e-6
            assert np.all(actual_delta<=actual_bound),(actual_delta,actual_bound)
            modes=d["/fmu/out/vehicle_control_mode"]
            owned=[m for m in modes if first<=m.timestamp<=out_t and m.flag_control_allocation_enabled and
                not any((m.flag_control_position_enabled,m.flag_control_velocity_enabled,
                         m.flag_control_attitude_enabled,m.flag_control_rates_enabled))]
            assert owned,"first output before confirmed allocation-only ownership"
            motors=d["/fmu/out/actuator_motors"]
            before=[m for m in motors if m.timestamp<out_t][-1]
            after=next(m for m in motors if m.timestamp>=out_t and m.timestamp_sample==thrust[0].timestamp_sample)
            motor_delta=abs(np.array(after.control[:4])-np.array(before.control[:4]))
            params={k:float(v) for k,v in (line.split() for line in (root/"px4_params.txt").read_text().splitlines())}
            mix=matrix_from_rotors(params)
            motor_bound=abs(mix)@(rates*dt)+.002
            assert np.all(motor_delta<=motor_bound),(motor_delta,motor_bound)
            # No native position heartbeats overlap the research ownership window.
            assert all(not m.position for m in d["/fmu/in/offboard_control_mode"]
                if first<=m.timestamp<phases["land"])
            truth=np.load(root/"truth.npz")
            ts=truth["position_us"]
            pos=truth["position"][:,:3]
            target=np.array(active.reference_position)
            mask=(ts>=out_t)&(ts<=phases["hold_end"])
            assert mask.sum()>100
            err=np.linalg.norm(pos[mask]-target,axis=1)
            # ULog ground truth frame may have a small fixed EKF origin offset;
            # frozen acceptance is absolute reference error, not detrended.
            assert max(err)<=.15,max(err)
            q=truth["attitude"][(truth["attitude_us"]>=out_t)&(truth["attitude_us"]<=phases["hold_end"])]
            tilt=np.arccos(np.clip(1-2*np.sum(q[:,1:3]**2,axis=1),-1,1))
            assert max(tilt)<=.2
            result.update(first_delta=delta.tolist(),first_bound=(rates*dt+2e-6).tolist(),
                actual_native_delta=actual_delta.tolist(),actual_native_bound=actual_bound.tolist(),
                handover_interval_s=dt,motor_step=motor_delta.tolist(),motor_bound=motor_bound.tolist(),
                max_tracking_error_m=float(max(err)),max_tilt_rad=float(max(tilt)),output_pairs=len(thrust))
    # Ground-height reference taken before native takeoff.
    truth=np.load(root/"truth.npz")
    rec=recovery(truth,phases["armed"],phases["armed"],phases["disarmed"])
    assert rec["remained_upright"] and rec["upright_landing"],rec
    result.update(recovery=rec,passed=True)
    return result

if __name__=="__main__":
    print(json.dumps(analyze(Path(sys.argv[1])),indent=2))
