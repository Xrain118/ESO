// Synthetic plant only. No observer headers or transport dependencies.
#include <Eigen/Dense>
#include <algorithm>
#include <vector>
using namespace Eigen;
using V = Vector3d;
using U = Vector4d;
using M = Matrix3d;
using State = Matrix<double,13,1>;
using Wrench = Matrix<double,6,1>;
constexpr double g = 9.80665;

Quaterniond rotation(const State& x) {
  return Quaterniond(x[6],x[7],x[8],x[9]).normalized();
}
struct Body {
  double mass;
  M j, inverse;
  Matrix<double,6,4> arms;
  State rate(const State& x, const U& f, const Wrench& ext) const {
    V w=x.tail<3>(), v=x.segment<3>(7);
    Wrench motor=arms*f;
    State k;
    k.head<3>()=x.segment<3>(3);
    k.segment<3>(3)=(rotation(x)*motor.head<3>()+ext.head<3>())/mass+g*V::UnitZ();
    k[6]=-.5*v.dot(w);
    k.segment<3>(7)=.5*(x[6]*w+v.cross(w));
    k.tail<3>()=inverse*(motor.tail<3>()+ext.tail<3>()-w.cross(j*w));
    return k;
  }
};

// Independent ideal-state PD. No disturbance or estimator arguments.
U control(const State& x,V reference,double hover,V scale,const M& nominal) {
  const M R=rotation(x).toRotationMatrix();
  V a=1.8*(reference-x.head<3>())-2.1*x.segment<3>(3);
  V up=V(0,0,g)-a;
  V z=up.normalized(), y=z.cross(V::UnitX()).normalized();
  M target;
  target << y.cross(z), y, z;
  M err=R.transpose()*target-target.transpose()*R;
  V e=.5*V(err(2,1),err(0,2),err(1,0));
  V w=x.tail<3>();
  V tau=nominal*(81*e-14*w)+w.cross(nominal*w);
  U cmd;
  cmd << (tau.cwiseQuotient(scale)).cwiseMax(-1.).cwiseMin(1.),
         std::clamp(hover*up.dot(R.col(2))/g,0.,1.);
  return cmd;
}

// Inputs held for 10 ms: ext[6], reference[3], prescribed RPYh[4], full thrust.
// Output per tick: x, command, raw, drive target, delayed target, response,
// four forces, motor wrench, true accelerations, pre-normalization error.
extern "C" int plant(int n,int sub,const double* p,const double* inputs,double* output) {
  Body b;
  b.mass=p[0];
  b.j=Map<const M>(p+1);
  b.inverse=b.j.inverse();
  const V cg=Map<const V>(p+10);
  const U eff=Map<const U>(p+13), rise=Map<const U>(p+17), fall=Map<const U>(p+21);
  const double idle=p[25], curve=p[26], fac=p[27], arm=.45/std::sqrt(8.);
  const int delay=p[28], mode=p[29];
  const Matrix4d mix=Map<const Matrix4d>(p+30);
  const M nominal=Map<const M>(p+50);
  State x=Map<const State>(p+59);
  for(int i=0;i<4;i++) {
    V r((i==0||i==2)?arm:-arm,(i==0||i==3)?arm:-arm,0);
    V axis(0,0,-1);
    b.arms.col(i) << axis,(r-cg).cross(axis)+(i<2?.018:-.018)*V::UnitZ();
  }
  const double dt=.01/sub;
  U ur,dr,drive;
  for(int i=0;i<4;i++) {
    ur[i]=rise[i]>0?std::exp(-dt*.5/rise[i]):0;
    dr[i]=fall[i]>0?std::exp(-dt*.5/fall[i]):0;
  }
  std::vector<U> targets(n);
  int tick=0;
  for(int k=0;k<n;k++,inputs+=14,output+=50) {
    Wrench ext=Map<const Wrench>(inputs);
    U cmd=mode==1?control(x,Map<const V>(inputs+6),p[46],Map<const V>(p+47),nominal)
                 :U(Map<const U>(inputs+9));
    U raw=mix*cmd;
    for(int i=0;i<4;i++) {
      double u=std::clamp(raw[i],0.,1.);
      targets[k][i]=fac==1?std::sqrt(u):2*u/(1-fac+std::sqrt((1-fac)*(1-fac)+4*fac*u));
    }
    if(!k) drive=targets[k];
    auto force=[&](const U& d)->U {
      if(mode==2) return U::Zero(); // free-body analytical tests
      return (eff.array()*(idle+(inputs[13]-idle)*d.array()*(1-curve+curve*d.array()))).matrix();
    };
    double worst=0;
    for(int j=0;j<sub;j++,tick++) {
      const U target=targets[std::max(0,tick-delay)/sub];
      U decay=(target.array()>=drive.array()).select(ur,dr);
      for(int i=0;i<4;i++) if(decay[i]==0) drive[i]=target[i];
      U mid=target+(drive-target).cwiseProduct(decay);
      U end=target+(mid-target).cwiseProduct(decay);
      U f=force(drive), half=force(mid);
      State a=b.rate(x,f,ext), b2=b.rate(x+.5*dt*a,half,ext);
      State c=b.rate(x+.5*dt*b2,half,ext), d=b.rate(x+dt*c,force(end),ext);
      if(!j) {
        Map<Matrix<double,49,1>> row(output);
        row << x,cmd,raw,targets[k],target,drive,f,b.arms*f,a.segment<3>(3),a.tail<3>();
      }
      x+=dt/6*(a+2*b2+2*c+d);
      drive=end;
      const double norm=x.segment<4>(6).norm();
      worst=std::max(worst,std::abs(norm-1));
      if(!x.allFinite() || !drive.allFinite() || worst>1e-5 ||
         drive.minCoeff()<0 || drive.maxCoeff()>1 || x.segment<3>(3).norm()>200 ||
         x.tail<3>().norm()>150 || a.segment<3>(3).norm()>200 || a.tail<3>().norm()>2000)
        return -(k+1);
      x.segment<4>(6)/=norm;
      if(mode==1 && (x.head<3>().norm()>5 || rotation(x).toRotationMatrix()(2,2)<.5))
        return k+1;
    }
    output[49]=worst;
  }
  return 0;
}
