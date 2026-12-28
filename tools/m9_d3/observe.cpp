// Five synthetic streams and a virtual timer only. No truth or vehicle interface.
#include "pregme_control/hardware_observer.hpp"
#include "pregme_core/timestamp_tracker.hpp"
#include <algorithm>
#include <map>
using namespace pregme_control;
template<class T, size_t N>
std::array<T,N> values(const double* p) {
  std::array<T,N> a;
  std::copy_n(p,N,a.begin());
  return a;
}
// Events: receipt_us, source_us, publication_us, stream, payload[4].
// Result: decision, reset, input index, rotation index, known, innovation,
// estimate, RK4 previous measurement index. Negative indices mean absent.
extern "C" int observe(int n,const double* p,const double* ev,double* out) {
  ShadowConfig cfg{
    {p[0],values<double,9>(p+1),p[10],values<double,3>(p+11)},
    {values<double,3>(p+14),values<double,3>(p+17),p[20],p[21],p[22],p[23]},
    {values<double,3>(p+24),values<double,3>(p+27),p[20],p[21],p[22],p[23]},
    60000,150000000};
  if(!is_valid(cfg)) return -1;
  ShadowObserver shadow(cfg);
  HardwareObserver hardware(cfg);
  SourceTimeGuard guard;
  constexpr int64_t base=100000000;
  auto witness=[&](int64_t t){guard.observe(t,t,t,t,-50000000,-50000000,1000);};
  witness(base-2000000);
  witness(base-1000000);
  int64_t sync=base;
  std::array<SourceSampleTime,5> time{};
  std::array<pregme::TimestampTracker,5> tracker{};
  std::map<uint64_t,int> ledger[3];
  int held[2]={-1,-1};
  uint64_t floor=0;
  bool running=false, fault=false;
  for(int i=0;i<n;i++,out+=14) {
    auto e=ev+8*i;
    const int64_t now=e[0];
    const uint64_t stamp=e[1], pub=e[2];
    const int id=e[3];
    if(id<0 || id>5 || (i && now<e[-8])) return i+1;
    if(now>=sync) {witness(sync); sync+=1000000;}
    const ObservationClock clock{now,now};
    if(!guard.trusted(now,now)) return i+1;
    auto clear=[&](int reason){
      if(running) out[1]=reason;
      hardware.reset(); shadow.reset();
      for(auto& h:ledger) h.clear();
      held[0]=held[1]=-1;
      floor=now;
      running=false;
    };
    auto fresh=[&](){
      for(int s=0;s<5;s++)
        if(!clock.current(time[s]) || tracker[s].fault_latched()) return false;
      return true;
    };
    if(running && !fresh()) clear(1);
    if(running && !hardware.current(clock)) {clear(2);fault=true;}
    if(id==5) {fault=false;continue;}
    if(stamp && tracker[id].high_water_us()==stamp) {out[0]=-1;continue;}
    if(!guard.in_epoch(stamp) || !SourceTimeGuard::fresh(stamp,pub,now,150000)){
      time[id].rejected=true; out[0]=-2; fault=true; clear(3); continue;
    }
    if(!pregme::timestamp_is_new(tracker[id].observe(stamp))){
      out[0]=-3; fault=true; clear(4); continue;
    }
    auto t=values<float,3>(e+4);
    auto q=values<float,4>(e+4);
    for(float v:q) if(!std::isfinite(v)) return i+1;
    if(id==1 && (t[0] || t[1] || t[2]>0 || t[2]<-1)) return i+1;
    if(id==2) for(float v:t) if(std::abs(v)>1) return i+1;
    auto& s=time[id];
    s.accept(stamp,now,now,150000);
    if(!fresh() || fault || stamp<floor) {out[0]=-4;continue;}
    running=true;
    if(id<3) {
      ledger[id][stamp]=i;
      if(id==0) {hardware.rotation(q,s);shadow.record_attitude(q,stamp,now*1000);}
      if(id==1) {hardware.thrust(t,s);shadow.record_thrust(t,stamp,now*1000);}
      if(id==2) {hardware.torque(t,s);shadow.record_torque(t,stamp,now*1000);}
      out[0]=1; continue;
    }
    if(ledger[0].empty() || ledger[1].empty() || ledger[2].empty()) {out[0]=-5;continue;}
    const bool pos=id==3;
    auto causal=[&](int stream){
      auto& h=ledger[stream];
      auto iter=h.upper_bound(stamp);
      if(iter==h.begin()) return -1;
      --iter;
      return stamp-iter->first<=60000 ? iter->second : -1;
    };
    int u=causal(pos?1:2), r=pos?causal(0):-1;
    bool ok=pos?hardware.velocity(t,s,clock):hardware.omega(t,s,clock);
    if(!ok) {
      int prev=held[id-3];
      int reason=u<0 || (pos && r<0)?5:
        (prev>=0 && (stamp-ev[8*prev+1]>50000 || stamp-ev[8*prev+1]<2000)?6:7);
      out[0]=-reason-1; clear(reason); fault=true; continue;
    }
    if(pos) shadow.position_sample(t,stamp,now*1000);
    else shadow.attitude_sample(t,stamp,now*1000);
    auto& a=pos?shadow.position():shadow.attitude();
    auto& b=pos?hardware.position():hardware.attitude();
    if(!a.update.valid || u<0 || (pos && r<0) ||
       a.timestamp_sample_us!=stamp || a.actuation_sample_us!=ev[8*u+1] ||
       (pos && a.orientation_sample_us!=ev[8*r+1]) ||
       a.update.status!=b.update.status || a.actuation_sample_us!=b.actuation_sample_us ||
       a.orientation_sample_us!=b.orientation_sample_us ||
       a.update.estimate.innovation!=b.update.estimate.innovation ||
       a.update.estimate.disturbance_hat!=b.update.estimate.disturbance_hat) return i+1;
    auto cmd=values<float,3>(ev+8*u+4);
    auto known=pos?pregme::position_known_input(cfg.calibration,values<float,4>(ev+8*r+4),cmd):
                   pregme::attitude_known_input(cfg.calibration,t,cmd);
    if(!known) return i+1;
    out[0]=a.update.integrated?3:2; out[2]=u; out[3]=r;
    std::copy_n(known->begin(),3,out+4);
    std::copy_n(a.update.estimate.innovation.begin(),3,out+7);
    std::copy_n(a.update.estimate.disturbance_hat.begin(),3,out+10);
    out[13]=held[id-3]; held[id-3]=i;
  }
  return 0;
}
