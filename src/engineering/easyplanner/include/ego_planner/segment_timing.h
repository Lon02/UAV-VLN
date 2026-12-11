#pragma once
#include <ego_planner/free_space.h>
#include <ego_planner/curve_heading.h>
#include <ego_planner/trajectory_quality.h>

namespace ego_planner {
struct TimingResult {
  UniformBspline curve;
  double gain{1.},fit_error{0.};
  int checked{0};
};
// Alternative timing of a validated geometric curve. Outputs the SAME uniform
// cubic representation, exact start/end PVA and fully rechecked hard bounds.
// Optional execution preference ranks time together with feedforward workload
// and arrival response reserve; gain may be <1 for a smoother, longer clock.
// No online clipping or new executor/feedback state is introduced.
TimingResult allocateSegmentTime(UniformBspline original,const CurveHeading *heading,
    PlanningEnvironment &environment,double velocity,double acceleration,double jerk,
    double tolerance,bool horizontal_norm,ExecutionPreference preference={});
}
