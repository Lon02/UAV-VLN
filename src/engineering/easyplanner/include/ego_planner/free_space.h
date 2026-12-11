#pragma once
#include <ego_planner/local_map.h>
#include <ego_planner/field.h>
#include <memory>
#include <chrono>
#include <stdexcept>
#include <vector>

// Same native EGO query surface in explicit free-space and point-cloud modes.
// Missing/stale sensor data is handled by the runtime, never by selecting free space.
class PlanningEnvironment {
 public:
  using Ptr=std::shared_ptr<PlanningEnvironment>;
  ego_planner::LocalObstacleMap::Ptr map;
  ego_planner::FieldFence::Ptr fence;
  double height_min{-std::numeric_limits<double>::infinity()},height_max{std::numeric_limits<double>::infinity()};
  // Zero keeps original/native callers unchanged. Distances are measured OUTSIDE
  // the hard footprint/field inset, not from the raw obstacle or physical wall.
  double preferred_clearance{0.},clearance_weight{0.},guide_clearance_weight{0.};
  // Route-only profiles may keep a stronger quadratic distance preference.
  // Native rebound/refine retains the established cubic profile by default.
  bool quadratic_clearance{false};
  double clearanceCost(const Eigen::Vector3d &p,Eigen::Vector3d *gradient=nullptr) const;
  double curveClearanceCost(const Eigen::MatrixXd &points,Eigen::MatrixXd &gradient) const;
  double getResolution() const {return map ? map->config().resolution : .1;}
  using SteadyClock=std::chrono::steady_clock;
  SteadyClock::time_point planning_deadline{SteadyClock::time_point::max()};
  bool planningExpired() const {return SteadyClock::now()>=planning_deadline;}
  int getInflateOccupancy(const Eigen::Vector3d &p) const {
    if(!p.allFinite()) throw std::invalid_argument("Non-finite planning position");
    if(fence && !fence->contains(p)) return 1;
    return map ? int(p.z()<height_min || p.z()>height_max || map->blocked(p)) : 0;
  }
  bool curveClear(ego_planner::UniformBspline curve,double from=0.,double until=std::numeric_limits<double>::infinity()) const {
    if(fence && !fence->curveClear(curve,from,until)) return false;
    if(!map) return true;
    // Convex-hull height bound for the complete candidate. The runtime checks
    // only the remaining interval for obstacles; old spans keep the same band.
    const auto c=curve.getControlPoint();
    if(c.row(2).minCoeff()<height_min-1e-9 || c.row(2).maxCoeff()>height_max+1e-9) return false;
    return map->curveClear(curve,from,until);
  }
  bool segmentClear(const Eigen::Vector3d &a,const Eigen::Vector3d &b) const {
    return !getInflateOccupancy(a) && !getInflateOccupancy(b) && (!map || map->segmentClear(a,b));
  }
};
using FreeSpaceEnvironment=PlanningEnvironment;
using GridMap=PlanningEnvironment;

// One budget for target search, rebound retries and refinement together.
// Outside execution the default remains unlimited. Restore it before runtime
// collision monitoring; a planning timeout must never disable those checks.
class ScopedPlanningDeadline {
 public:
  ScopedPlanningDeadline(PlanningEnvironment &env,PlanningEnvironment::SteadyClock::time_point deadline)
    :env_(env),previous_(env.planning_deadline) {env_.planning_deadline=std::min(previous_,deadline);}
  ~ScopedPlanningDeadline() {env_.planning_deadline=previous_;}
  ScopedPlanningDeadline(const ScopedPlanningDeadline &)=delete;
  ScopedPlanningDeadline &operator=(const ScopedPlanningDeadline &)=delete;
 private:
  PlanningEnvironment &env_;
  PlanningEnvironment::SteadyClock::time_point previous_;
};

// EGO's 26-connected A* guide for rebound directions, not the executed path.
// RAII storage and fresh heap entries replace the upstream mutable heap keys.
class AStar {
 public:
  using Ptr=std::shared_ptr<AStar>;
  void initGridMap(const GridMap::Ptr &map,const Eigen::Vector3i &) {map_=map;}
  // Optional receding horizon: return a reachable local guide toward an outside
  // goal, rather than requiring an exit along the straight global polynomial.
  bool AstarSearch(double step,const Eigen::Vector3d &start,const Eigen::Vector3d &end,double horizon=0.);
  // Native EGO rebound guides may start/end at occupied CONTROL points.
  // Adjust those guide endpoints only; exact mission/PVA searches stay strict.
  bool AstarSearchForRebound(double step,Eigen::Vector3d start,Eigen::Vector3d end);
  std::vector<Eigen::Vector3d> getPath() const {return path_;}
 private:
  GridMap::Ptr map_;
  std::vector<Eigen::Vector3d> path_;
};
