#pragma once
#include <ego_planner/reference_trajectory.h>
#include <ego_planner/yaw_trajectory.h>
#include <ego_planner/msg/motion_trajectory.hpp>
#include <traj_utils/polynomial_traj.h>
namespace ego_planner {
// Native cubic boundary construction for a near-coincident stop: the normal
// optimizer deliberately rejects sub-0.1 mm destinations. Preserve its PVA
// boundary instead of converting a tiny residual velocity into a position jump.
inline UniformBspline shortStop(const PVA &start,const Eigen::Vector3d &end,double duration,
                                double velocity,double acceleration,double tolerance,
                                bool horizontal_norm=false,double jerk=0.) {
  const double dt=duration/3.;
  Eigen::MatrixXd points(3,6);points.colwise()=end;
  UniformBspline::setStartState(points,dt,start.p,start.v,start.a);
  UniformBspline curve(points,3,dt);curve.setPhysicalLimits(velocity,acceleration,tolerance);
  if(horizontal_norm) curve.setHorizontalLimits(velocity,acceleration);
  curve.setJerkLimit(jerk);
  double ratio;
  if(!curve.checkFeasibility(ratio)) throw std::runtime_error("Short stop violates derivative limits");
  return curve;
}
struct StopEstimate { Eigen::Vector3d position;double duration; };
inline StopEstimate stoppingPoint(const PVA &start,double acceleration,double jerk) {
  const double t=std::max({.2,2.*start.v.norm()/acceleration,
                              std::sqrt(10.*start.v.norm()/jerk),4.*start.a.norm()/jerk});
  return {start.p+start.v*t/2.+start.a*t*t/12.,t};
}
// Dedicated stop maneuver, not a new destination optimization. Reuse the
// offboard/core.py brake() quintic boundary/duration search, then native EGO
// polynomial -> cubic fitting. Check the final control-point derivative bounds
// after restoring exact initial PVA and a stationary tail. No sampled clipping.
inline UniformBspline smoothStop(const PVA &start,double velocity,double acceleration,
                                 double jerk,double tolerance,bool horizontal_norm) {
  double duration=stoppingPoint(start,acceleration,jerk).duration;
  const Eigen::Vector3d zero=Eigen::Vector3d::Zero();
  const std::vector<Eigen::Vector3d> derivatives{start.v,zero,start.a,zero};
  for(int attempt=0;attempt<12;++attempt,duration*=1.15) {
    const Eigen::Vector3d end=start.p+start.v*duration/2.+start.a*duration*duration/12.;
    auto polynomial=PolynomialTraj::one_segment_traj_gen(start.p,start.v,start.a,end,zero,zero,duration);
    const int spans=std::max(12,static_cast<int>(std::ceil(duration/.05)));
    const double dt=duration/spans;
    std::vector<Eigen::Vector3d> samples;
    for(int i=0;i<=spans;++i) samples.push_back(polynomial.evaluate(i*dt));
    Eigen::MatrixXd points;
    UniformBspline::parameterizeToBspline(dt,samples,derivatives,points);
    UniformBspline::setStartState(points,dt,start.p,start.v,start.a);
    points.rightCols(3).colwise()=end;
    UniformBspline curve(points,3,dt);
    curve.setPhysicalLimits(velocity,acceleration,tolerance);
    if(horizontal_norm) curve.setHorizontalLimits(velocity,acceleration);
    curve.setJerkLimit(jerk);
    double ratio;
    if(points.allFinite() && curve.checkFeasibility(ratio)) return curve;
  }
  throw std::runtime_error("Cannot construct a smooth stop within derivative limits");
}
// A moving vehicle cannot instantaneously arrive at a newly clicked close point.
// Use the accepted stop curve's control-point envelope, not just the initial
// duration estimate: satisfying jerk may lengthen the stop and move its end.
inline bool needsStopBeforeGoal(const PVA &start,const Eigen::Vector3d &goal,double velocity_limit,
                               double acceleration,double jerk,double tolerance,bool horizontal_norm) {
  const Eigen::Vector2d velocity=start.v.head<2>(),delta=(goal-start.p).head<2>();
  if(velocity.norm()<1e-6) return false;
  if(delta.norm()<1e-4) return true;
  const double target=delta.dot(velocity.normalized());
  if(target<0.) return false;
  auto stop=smoothStop(start,velocity_limit,acceleration,jerk,tolerance,horizontal_norm);
  auto points=stop.getControlPoint();points.colwise()-=start.p;
  const double available=(velocity.normalized().transpose()*points.topRows(2)).maxCoeff();
  return target>=0. && target<=std::max(0.,available);
}
class MotionReference : public ReferenceTrajectory {
 public:
  YawTrajectory yaw;
  std::string behavior;
  MotionReference(const msg::MotionTrajectory &m,double rate,double acceleration)
    :ReferenceTrajectory(m.position),yaw{m.yaw_times,m.yaw_positions,m.yaw_rates},behavior(m.behavior) {
    yaw.validate(rate,acceleration);
    if(behavior!="MOVE" && behavior!="BRAKE" && behavior!="TURN")
      throw std::invalid_argument("Unknown motion behavior");
    if(!final && yaw.duration()>duration+1e-7)
      throw std::invalid_argument("Yaw outlives non-final position segment");
    // Final position is stationary while the remainder of its heading finishes.
    end_time=final ? std::max(duration,yaw.duration()) : duration;
  }
  double end_time;
  YawState heading(const rclcpp::Time &t) const { return yaw.at((t-epoch).seconds()); }
};

// One boundary/lifetime contract for the producer and sampler. Validate against
// the last SCHEDULED predecessor, which may not be active yet. This is numerical
// identity at activation, not a per-sample movement or tracking-error limit.
inline PVA validateMotionHandover(MotionReference &next,MotionReference *previous,
                                 const PVA &seed,const YawState &seed_yaw) {
  PVA expected=seed;YawState expected_yaw=seed_yaw;
  if(previous) {
    if(next.epoch<=previous->epoch)
      throw std::invalid_argument("Non-increasing trajectory activation");
    if(!previous->final && (next.epoch-previous->epoch).seconds()>previous->duration)
      throw std::invalid_argument("Gap between local trajectory segments");
    expected=previous->at(next.epoch);expected_yaw=previous->heading(next.epoch);
  }
  if(boundaryDifference(next.at(0.),expected)>1e-5)
    throw std::invalid_argument("Trajectory start does not match the execution reference");
  const auto heading=next.yaw.at(0.);
  if(std::abs(wrapYaw(heading.position-expected_yaw.position))>1e-5 ||
     std::abs(heading.rate-expected_yaw.rate)>1e-5)
    throw std::invalid_argument("Yaw angle/rate handover mismatch");
  return expected;
}
} // namespace ego_planner
