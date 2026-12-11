#include <ego_planner/trajectory_quality.h>

namespace ego_planner {
double stoppingDistance(double v,double a,double j) {
  v=std::max(0.,v);
  if(v==0.)return 0.;
  if(j<=0.)return v*v/(2.*a);
  // Symmetric jerk-limited stop, zero initial/final acceleration. This is a
  // speed-envelope preference; exact arbitrary-PVA feasibility is checked on
  // the resulting spline and the runtime's actual stopping continuation.
  return v<a*a/j ? v*std::sqrt(v/j) : .5*v*(v/a+a/j);
}
double arrivalSpeed(double remaining,double vmax,double amax,double jmax,
                    const ExecutionPreference &p) {
  if(!p.final_rest || p.response_s<=0.)return vmax;
  double low=0.,high=vmax;
  for(int i=0;i<30;++i) {
    const double v=.5*(low+high);
    if(stoppingDistance(v,amax,jmax)+p.response_s*v<=std::max(0.,remaining)+p.position_tolerance)low=v;
    else high=v;
  }
  return .5*(low+high);
}
double executionCost(UniformBspline curve,const PlanningEnvironment &env,
                     double vmax,double amax,double jmax,const ExecutionPreference &p) {
  const double duration=curve.getTimeSum();
  auto vel=curve.getDerivative(),acc=vel.getDerivative(),jerk=acc.getDerivative();
  const int count=std::max(80,int(curve.getControlPoint().cols()-3)*6);
  const double dt=duration/count,tau=p.response_s;
  std::vector<double> remaining(count+1,0.);
  std::vector<Eigen::Vector3d> points;
  for(int i=0;i<=count;++i)points.push_back(curve.evaluateDeBoorT(dt*i));
  for(int i=count-1;i>=0;--i)remaining[i]=remaining[i+1]+(points[i+1]-points[i]).norm();
  double cost=duration;
  for(int i=0;i<=count;++i) {
    const double t=i*dt;
    const Eigen::Vector3d velocity=vel.evaluateDeBoorT(t),acceleration=acc.evaluateDeBoorT(t);
    const double v=velocity.head<2>().norm();
    const double effort=(tau*tau*acceleration.squaredNorm()+
      std::pow(tau,4)*jerk.evaluateDeBoorT(t).squaredNorm())/(vmax*vmax);
    // Geometry preference in equivalent traversal seconds. At nominal speed,
    // curvature consumes yaw authority: yaw_rate ~= curvature * path_speed.
    // Unlike jerk alone this cannot reward a tight bend merely by slowing it.
    const double curvature=v>1e-5 ? (velocity.x()*acceleration.y()-velocity.y()*acceleration.x())/(v*v*v) : 0.;
    const double bending=p.yaw_rate_limit>0.?v*vmax*curvature*curvature/(p.yaw_rate_limit*p.yaw_rate_limit):0.;
    const double speed_variation=v>1e-5 ? tau*std::abs(velocity.head<2>().dot(acceleration.head<2>()))/(v*vmax) : 0.;
    const double reserve=p.final_rest ? std::max(0.,stoppingDistance(v,amax,jmax)+tau*v-
      remaining[i]-p.position_tolerance)/p.position_tolerance : 0.;
    cost+=dt*(i==0 || i==count?.5:1.)*(effort+bending+speed_variation+reserve*reserve+
      env.guide_clearance_weight*env.clearanceCost(points[i]));
  }
  return cost;
}

std::vector<Eigen::Vector3d> routeGuide(const PlanningEnvironment::Ptr &env,
    const Eigen::Vector3d &start,const Eigen::Vector3d &finish) {
  if(env->planningExpired())return {};
  auto edgeCost=[&](const Eigen::Vector3d &a,const Eigen::Vector3d &b) {
    const double length=(b-a).norm();const int n=std::max(1,int(std::ceil(length/env->getResolution()*2.)));
    double cost=0.;
    for(int i=0;i<=n;++i)cost+=(i==0||i==n?.5:1.)*env->clearanceCost(a+(b-a)*(double(i)/n));
    return length*(1.+env->guide_clearance_weight*cost/n);
  };
  if(env->segmentClear(start,finish) && edgeCost(start,finish)<=(finish-start).norm()+1e-9)return {start,finish};
  AStar search;search.initGridMap(env,{100,100,100});
  if(!search.AstarSearch(env->getResolution(),start,finish))return {};
  const auto path=search.getPath();
  if(path.size()<2)return {};
  std::vector<double> cumulative(path.size(),0.);
  for(size_t i=1;i<path.size();++i)cumulative[i]=cumulative[i-1]+edgeCost(path[i-1],path[i]);
  std::vector<Eigen::Vector3d> simplified{path.front()};size_t i=0;
  while(i+1<path.size()) {
    if(env->planningExpired())return {};
    size_t next=i+1;
    for(size_t j=path.size()-1;j>i+1;--j) {
      if(env->segmentClear(path[i],path[j]) && edgeCost(path[i],path[j])<=cumulative[j]-cumulative[i]+1e-8) {next=j;break;}
    }
    simplified.push_back(path[next]);i=next;
  }
  return simplified;
}
}
