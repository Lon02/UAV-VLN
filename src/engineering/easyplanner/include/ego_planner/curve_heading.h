#pragma once
#include <bspline_opt/uniform_bspline.h>
#include <ego_planner/yaw_trajectory.h>

namespace ego_planner {
// EGO/Fast-Drone forward-chord heading, on a fixed spatial scale, with PX4-derived
// heading smoother. Build a deterministic schedule BEFORE publication: the
// sampler still evaluates one atomic PVA/yaw reference, without feedback rate
// control, online position clipping or an extra reference publisher.
class CurveHeading {
 public:
  CurveHeading(double rate, double acceleration, double lookahead, double nominal_speed=.2)
      : rate_(rate), acceleration_(acceleration), lookahead_(lookahead*nominal_speed) {
    for(double x:{rate_,acceleration_,lookahead_,nominal_speed})
      if(!std::isfinite(x) || x<=0.) throw std::invalid_argument("Invalid curve-heading limits");
  }
  double maximumStoppingDuration() const {return rate_/acceleration_;}
  double rateLimit() const {return rate_;}

  // Time-scale estimate from the geometric forward-chord direction. It regulates the
  // candidate's timing, not individual output points. The native refinement
  // then restores the exact initial PVA and rechecks ALL derivative limits.
  // This sampled demand is not a visibility or actual tracking-error bound.
  std::vector<std::pair<double,double>> timingProfile(UniformBspline curve) const {
    const auto target=targets(curve,0.);
    std::vector<std::pair<double,double>> out;
    for(double t:target.time) out.push_back({t,0.});
    double previous=0.;bool have_previous=false;
    for(size_t i=1;i<target.time.size();++i) {
      // A held direction at a zero-length chord is not an abrupt geometric
      // deceleration. Do not over-slow every curved local horizon because its
      // final sample has no remaining forward displacement.
      if(!target.useful[i] || !target.useful[i-1]) {have_previous=false;continue;}
      const double dt=target.time[i]-target.time[i-1];
      const double rate=wrapYaw(target.yaw[i]-target.yaw[i-1])/dt;
      double ratio=std::abs(rate)/rate_;
      if(have_previous) ratio=std::max(ratio,std::sqrt(std::abs(rate-previous)/dt/acceleration_));
      out[i].second=std::max(out[i].second,ratio);
      out[i-1].second=std::max(out[i-1].second,ratio);
      previous=rate;have_previous=true;
    }
    return out;
  }
  double timingRatio(UniformBspline curve) const {
    double ratio=1.;
    for(const auto &v:timingProfile(curve))ratio=std::max(ratio,v.second);
    return ratio;
  }

  double entryHeading(UniformBspline curve,double fallback) const {
    const auto target=targets(curve,fallback);
    for(size_t i=0;i<target.yaw.size();++i) if(target.useful[i]) return target.yaw[i];
    return fallback;
  }

  YawTrajectory schedule(UniformBspline curve,YawState start) const {
    if(!std::isfinite(start.position) || !std::isfinite(start.rate) ||
       std::abs(start.rate)>rate_+1e-7)
      throw std::invalid_argument("Invalid curve-heading boundary");
    const auto target=targets(curve,start.position);
    const double duration=target.time.back();
    if(std::abs(start.rate)>acceleration_*duration+1e-8)
      throw std::invalid_argument("Curve duration is shorter than angular stopping time");
    YawTrajectory out{{0.},{start.position},{start.rate}};
    for(size_t i=1;i<target.time.size();++i) {
      const double dt=target.time[i]-target.time[i-1];
      const YawState state{out.positions.back(),out.rates.back(),0.};
      const auto guide=YawTrajectory::turn(state,target.yaw[i],rate_,acceleration_);
      // Keep enough remaining time to end this nominal local schedule at zero
      // yaw rate. Ordinary replans splice it BEFORE the local end, without
      // resetting the current angle/rate or forcing an intermediate stop.
      const double remaining=duration-target.time[i];
      const double limit=std::min(rate_,acceleration_*remaining);
      const double next=std::clamp(guide.at(dt).rate,-limit,limit);
      out.times.push_back(target.time[i]);
      out.positions.push_back(state.position+.5*(state.rate+next)*dt);
      out.rates.push_back(next);
    }
    out.validate(rate_,acceleration_);
    return out;
  }

 private:
  struct Targets {std::vector<double> time,yaw;std::vector<bool> useful;};
  double rate_,acceleration_,lookahead_;
  Targets targets(UniformBspline &curve,double fallback) const {
    const double duration=curve.getTimeSum();
    if(!std::isfinite(duration) || duration<=0.) throw std::invalid_argument("Invalid curve duration");
    // A fixed geometric grid and spatial lookahead make heading independent
    // of the time allocation. Slowing a curve must not create a new heading
    // target and force another round of retiming. The lookahead parameter is
    // nominal-speed seconds (1 s at 0.2 m/s -> 0.2 m), not a moving time window.
    const int count=std::max(100,static_cast<int>(curve.getControlPoint().cols()-3)*50);
    std::vector<Eigen::Vector3d> positions;positions.reserve(count+1);
    std::vector<double> arc(count+1,0.);
    for(int i=0;i<=count;++i) {
      positions.push_back(curve.evaluateDeBoorT(duration*i/count));
      if(i) arc[i]=arc[i-1]+(positions[i]-positions[i-1]).head<2>().norm();
    }
    Targets out;out.time.reserve(count+1);out.yaw.reserve(count+1);out.useful.reserve(count+1);
    double yaw=fallback;
    for(int i=0;i<=count;++i) {
      const double distance=lookahead_*std::tanh((arc.back()-arc[i])/lookahead_);
      const double ahead=arc[i]+distance;
      auto end=std::lower_bound(arc.begin()+i,arc.end(),ahead);
      const int k=std::min(count,static_cast<int>(end-arc.begin()));
      Eigen::Vector3d point=positions[k];
      if(k>i && arc[k]>arc[k-1]+1e-12)
        point=positions[k-1]+(positions[k]-positions[k-1])*((ahead-arc[k-1])/(arc[k]-arc[k-1]));
      const Eigen::Vector3d delta=point-positions[i];
      if(!delta.allFinite()) throw std::invalid_argument("Non-finite curve-heading direction");
      const bool useful=delta.head<2>().norm()>.01;
      if(useful) yaw=std::atan2(delta.y(),delta.x());
      out.time.push_back(duration*i/count);out.yaw.push_back(yaw);out.useful.push_back(useful);
    }
    return out;
  }
};
} // namespace ego_planner
