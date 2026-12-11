#pragma once
#include <traj_utils/plan_container.hpp>
#include <algorithm>
#include <stdexcept>
#include <vector>

namespace ego_planner {
struct LocalTarget {
  Eigen::Vector3d p, v;
};

// A geometric guide has no velocity state. Leave a few control-point spacings
// beyond its selected target to estimate an exit direction, rather than using
// the final A* stair-step at a window/fence corner as a max-speed exit.
inline LocalTarget targetFromGuide(const std::vector<Eigen::Vector3d> &path,
    const Eigen::Vector3d &goal,double speed,double lookahead) {
  if(path.size()<2) throw std::invalid_argument("Local guide needs two points");
  if((path.back()-goal).norm()<1e-3) return {goal,Eigen::Vector3d::Zero()};
  size_t i=path.size()-1;double remaining=0.;
  while(i>1 && remaining<lookahead) {remaining+=(path[i]-path[i-1]).norm();--i;}
  const Eigen::Vector3d forward=path.back()-path[i];
  if(forward.norm()<1e-9) return {path.back(),(path.back()-path[path.size()-2]).normalized()*speed};
  return {path[i],forward.normalized()*speed};
}

// EGO-Swarm getLocalTarget(), retaining its geometric forward-search and target
// velocity policy. A found flag handles BOTH t == duration and t > duration.
inline LocalTarget selectLocalTarget(GlobalTrajData &global,
    const Eigen::Vector3d &start, const Eigen::Vector3d &goal,
    double horizon, double max_vel, double max_acc) {
  const double step = horizon / 20.0 / max_vel;
  double t = global.last_progress_time_, closest = 1e99, closest_t = t;
  LocalTarget target{goal, Eigen::Vector3d::Zero()};
  bool found = false;
  for (; t < global.global_duration_; t += step) {
    Eigen::Vector3d p = global.getPosition(t);
    double distance = (p - start).norm();
    if (t < global.last_progress_time_ + 1e-5 && distance > horizon) {
      for (; t < global.global_duration_; t += step) {
        p = global.getPosition(t);
        distance = (p - start).norm();
        if (distance < horizon) break;
      }
      if (t >= global.global_duration_) break;
    }
    if (distance < closest) { closest = distance; closest_t = t; }
    if (distance >= horizon) {
      target.p = p;
      global.last_progress_time_ = closest_t;
      found = true;
      break;
    }
  }
  if (!found) global.last_progress_time_ = global.global_duration_;
  if ((goal - target.p).norm() >= max_vel * max_vel / (2.0 * max_acc))
    target.v = global.getVelocity(t);
  return target;
}
}  // namespace ego_planner
