#pragma once
#include <ego_planner/free_space.h>

namespace ego_planner {
// A planning preference, not a model-based correction of the flight controller.
// The response horizon penalizes rapid changes of feedforward demand. It never
// changes the current PVA or adds feedback to PX4's own position/velocity loops.
struct ExecutionPreference {
  double response_s{0.};
  double position_tolerance{.04};
  bool final_rest{false};
  double yaw_rate_limit{0.};
};
double stoppingDistance(double speed,double acceleration,double jerk);
double arrivalSpeed(double remaining,double vmax,double amax,double jmax,
                    const ExecutionPreference &preference);
double executionCost(UniformBspline curve,const PlanningEnvironment &environment,
                     double vmax,double amax,double jmax,
                     const ExecutionPreference &preference);
// LOS simplification retains the existing soft-clearance edge objective. Only
// a seed is simplified: EGO still optimizes and validates the executed spline.
std::vector<Eigen::Vector3d> routeGuide(const PlanningEnvironment::Ptr &environment,
    const Eigen::Vector3d &start,const Eigen::Vector3d &finish);
}
