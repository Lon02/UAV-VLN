#include <ego_planner/segment_timing.h>

namespace ego_planner {
namespace {
double smooth(double x) {x=std::clamp(x,0.,1.);return x*x*x*(10.+x*(-15.+6.*x));}
double interpolate(const std::vector<double> &x,const std::vector<double> &y,double query) {
  const auto it=std::upper_bound(x.begin(),x.end(),query);
  if(it==x.begin())return y.front();if(it==x.end())return y.back();
  const size_t i=it-x.begin()-1;return y[i]+(y[i+1]-y[i])*(query-x[i])/(x[i+1]-x[i]);
}
}
TimingResult allocateSegmentTime(UniformBspline original,const CurveHeading *heading,
    PlanningEnvironment &env,double vmax,double amax,double jmax,double tolerance,bool norm_xy,ExecutionPreference preference) {
  TimingResult best{original};const double T=original.getTimeSum();
  if(T<1. || vmax<=0. || amax<=0. || jmax<=0.)return best;
  auto budget=[&] {return env.planning_deadline==PlanningEnvironment::SteadyClock::time_point::max() ||
    std::chrono::duration<double>(env.planning_deadline-PlanningEnvironment::SteadyClock::now()).count()>.008;};
  if(!budget())return best;
  const int count=std::max(120,int(original.getControlPoint().cols()-3)*8);
  const double step=T/count;
  auto velocity=original.getDerivative(),acceleration=velocity.getDerivative(),jerk=acceleration.getDerivative();
  // Geometry is deliberately held here. Rank clocks by time and tracking
  // burden; rank different routes (including curvature) in the runtime.
  auto timing_preference=preference;timing_preference.yaw_rate_limit=0.;
  double best_cost=preference.response_s>0.?executionCost(original,env,vmax,amax,jmax,timing_preference):T;
  std::vector<double> time(count+1),demand(count+1),profile(count+1);
  std::vector<double> remaining(count+1,0.);
  for(int i=count-1;i>=0;--i)remaining[i]=remaining[i+1]+(original.evaluateDeBoorT((i+1)*step)-original.evaluateDeBoorT(i*step)).norm();
  const auto h=heading?heading->timingProfile(original):std::vector<std::pair<double,double>>{};
  for(int i=0;i<=count;++i) {
    const double t=i*step;time[i]=t;
    const auto v=velocity.evaluateDeBoorT(t),a=acceleration.evaluateDeBoorT(t),j=jerk.evaluateDeBoorT(t);
    double ratio=std::max({.35,v.cwiseAbs().maxCoeff()/vmax,std::sqrt(a.cwiseAbs().maxCoeff()/amax),std::cbrt(j.norm()/jmax)});
    if(norm_xy)ratio=std::max({ratio,v.head<2>().norm()/vmax,std::sqrt(a.head<2>().norm()/amax)});
    if(!h.empty()) {
      const int k=std::min(int(h.size())-1,int(std::round(t/T*(h.size()-1))));
      ratio=std::max(ratio,h[k].second);
    }
    if(preference.final_rest && preference.response_s>0.)
      ratio=std::max(ratio,v.head<2>().norm()/arrivalSpeed(remaining[i],vmax,amax,jmax,preference));
    demand[i]=preference.response_s>0.?ratio:std::min(1.,ratio);
  }
  // Anticipate nearby bends; smooth the timing law, not the output samples.
  // The final feasibility check also covers the extra derivatives introduced
  // by changing path speed, which a pointwise curvature cap alone misses.
  const int halo=std::max(1,int(std::ceil(std::max(.20,preference.response_s)/step)));
  for(int i=0;i<=count;++i) {
    profile[i]=demand[i];
    for(int k=std::max(0,i-halo);k<=std::min(count,i+halo);++k)profile[i]=std::max(profile[i],demand[k]);
  }
  for(int pass=0;pass<8;++pass) {
    auto next=profile;
    for(int i=1;i<count;++i)next[i]=std::max(demand[i],.25*profile[i-1]+.5*profile[i]+.25*profile[i+1]);
    profile=std::move(next);
  }
  const double anchor=std::min(.6,.2*T);
  for(int i=0;i<=count;++i) {
    const double weight=smooth(time[i]/anchor)*(preference.final_rest && preference.response_s>0.?1.:smooth((T-time[i])/anchor));
    profile[i]=1.-weight*(1.-profile[i]);
  }
  const Eigen::Vector3d start=original.evaluateDeBoorT(0.),finish=original.evaluateDeBoorT(T);
  const std::vector<Eigen::Vector3d> boundary{velocity.evaluateDeBoorT(0.),velocity.evaluateDeBoorT(T),
                                           acceleration.evaluateDeBoorT(0.),acceleration.evaluateDeBoorT(T)};
  // Compare bounded alternatives, retaining the already-valid curve if none
  // improves it. Fitting must earn at least 3%, not add CPU for a trivial gain.
  for(double strength:{1.,.65,.35}) {
    if(!budget())break;
    std::vector<double> cumulative(count+1,0.);
    for(int i=1;i<=count;++i)cumulative[i]=cumulative[i-1]+step*(1.-strength+.5*strength*(profile[i]+profile[i-1]));
    const double duration=cumulative.back();
    if(preference.response_s<=0. && duration>=T/best.gain*.97)continue;
    // The sampler can enter MOVE with any previously scheduled bounded yaw
    // rate. Do not shorten away the time that its existing stop-to-zero
    // contract may require, even when geometric demand here is small.
    if(heading && duration<heading->maximumStoppingDuration()+1e-6)continue;
    const int spans=std::max(12,int(std::ceil(duration/.20)));
    if(spans>96)continue; // bounded dense QR; no unbounded real-time fitting
    const double dt=duration/spans;std::vector<Eigen::Vector3d> samples;
    for(int i=0;i<=spans;++i)samples.push_back(original.evaluateDeBoorT(interpolate(cumulative,time,i*dt)));
    Eigen::MatrixXd q;UniformBspline::parameterizeToBspline(dt,samples,boundary,q);
    UniformBspline::setStartState(q,dt,start,boundary[0],boundary[2]);
    q.col(q.cols()-2)=finish-boundary[3]*dt*dt/6.;
    q.col(q.cols()-3)=q.col(q.cols()-2)-boundary[1]*dt+boundary[3]*dt*dt/2.;
    q.col(q.cols()-1)=q.col(q.cols()-2)+boundary[1]*dt+boundary[3]*dt*dt/2.;
    UniformBspline candidate(q,3,dt);candidate.setPhysicalLimits(vmax,amax,tolerance);
    if(norm_xy)candidate.setHorizontalLimits(vmax,amax);candidate.setJerkLimit(jmax);++best.checked;
    double ratio;
    if(!q.allFinite() || !candidate.checkFeasibility(ratio) ||
       (heading && heading->timingRatio(candidate)>1.+1e-5))continue;
    double error=0.;
    for(int i=0;i<=2*spans;++i) {
      const double t=duration*i/(2*spans);
      error=std::max(error,(candidate.evaluateDeBoorT(t)-original.evaluateDeBoorT(interpolate(cumulative,time,t))).norm());
    }
    if(error>.005 || !budget() || !env.curveClear(candidate))continue;
    const double cost=preference.response_s>0.?executionCost(candidate,env,vmax,amax,jmax,timing_preference):duration;
    if(cost>=best_cost-.03*best.curve.getTimeSum())continue;
    best_cost=cost;best.curve=std::move(candidate);best.gain=T/duration;best.fit_error=error;
  }
  return best;
}
}
