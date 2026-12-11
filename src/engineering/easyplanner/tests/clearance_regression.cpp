#include <ego_planner/planner_manager.h>
#include <cassert>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
using namespace ego_planner;
using Eigen::Vector3d;

static void gradientCheck(const PlanningEnvironment &env,const Vector3d &p) {
  Vector3d analytic;env.clearanceCost(p,&analytic);
  for(int axis=0;axis<2;++axis) {
    Vector3d d=Vector3d::Zero();d[axis]=1e-6;
    const double numeric=(env.clearanceCost(p+d)-env.clearanceCost(p-d))/2e-6;
    assert(std::abs(numeric-analytic[axis])<1e-5);
  }
}
int main(int argc,char **argv) {
  LocalMapConfig config;config.minimum={-3,-3,-1};config.maximum={4,3,3};
  config.local_half_size={4,4,3};config.inflation_xy=.6;
  config.inflation_up=config.inflation_down=0.;config.query_below=.30;config.query_above=.11;
  auto map=std::make_shared<LocalObstacleMap>(config);
  std::vector<Vector3d> wall;
  for(double z=0.;z<.8;z+=.05) wall.push_back({1.2,.01,z});
  map->update(wall,{1,0,.2},1.);
  auto env=std::make_shared<PlanningEnvironment>();env->map=map;
  env->height_min=env->height_max=.2;
  env->preferred_clearance=.2;env->clearance_weight=.2;env->guide_clearance_weight=2.;
  const Vector3d near(1.24,.75,.2),far(1.24,1.05,.2);
  assert(!map->blocked(near));const auto distance=map->clearanceXY(near,.2);
  assert(std::abs(distance.first-.05)<1e-9 && distance.second.y()>.99);
  assert(env->clearanceCost(near)>0. && env->clearanceCost(far)==0.);
  gradientCheck(*env,near);gradientCheck(*env,{1.94,.75,.2});
  // Floor/overhead uses the SAME vertical sweep, not all-height XY projection.
  map->update({{1.2,.01,-.4}},{1,0,.2},1.1);
  assert(env->clearanceCost(near)==0.);
  map->update(wall,{1,0,.2},1.2);
  FieldConfig field;field.enabled=true;field.minimum={-3,-3,-1};field.maximum={4,3,3};
  field.vehicle.horizontal_error=.03;field.vehicle.extra_xy=0.;
  env->fence=std::make_shared<FieldFence>(field);
  const auto bound=env->fence->maximum();
  gradientCheck(*env,{bound.x()-.08,bound.y()-.09,.2});
  Vector3d g;assert(env->clearanceCost({bound.x()-.05,0,.2},&g)>0. && g.x()>0.);
  // Outside points retain an inward objective gradient, but NEVER pass admission.
  assert(env->clearanceCost({bound.x()+.02,0,.2},&g)>1. && g.x()>0.);
  assert(env->getInflateOccupancy({bound.x()+.02,0,.2}));
  // A route profile shares hard geometry but does not mutate the optimizer or
  // turn its comfort band into forbidden cells (including fixed near goals).
  auto route=std::make_shared<PlanningEnvironment>(*env);
  route->preferred_clearance=.25;route->quadratic_clearance=true;
  assert(!env->quadratic_clearance && env->preferred_clearance==.2);
  assert(route->clearanceCost(near)>env->clearanceCost(near));
  assert(route->getInflateOccupancy(near)==env->getInflateOccupancy(near));
  gradientCheck(*route,{1.24,.85,.2});
  gradientCheck(*route,{bound.x()-.08,bound.y()-.09,.2});
  Vector3d edge_gradient;
  assert(route->clearanceCost({1.24,.95,.2},&edge_gradient)<1e-20);
  assert(edge_gradient.norm()<1e-9);
  // Numerical gradient of actual cubic quadrature, including fixed end controls.
  Eigen::MatrixXd q(3,8);q.row(0)<<.6,.7,.9,1.1,1.3,1.5,1.7,1.9;
  q.row(1).setConstant(.77);q.row(2).setConstant(.2);Eigen::MatrixXd analytic;
  for(const auto &profile:{env,route}) {
    assert(profile->curveClearanceCost(q,analytic)>0.);
    for(int col=0;col<q.cols();++col) for(int axis=0;axis<2;++axis) {
      auto plus=q,minus=q;plus(axis,col)+=1e-6;minus(axis,col)-=1e-6;Eigen::MatrixXd scratch;
      const double numeric=(profile->curveClearanceCost(plus,scratch)-profile->curveClearanceCost(minus,scratch))/2e-6;
      assert(std::abs(numeric-analytic(axis,col))<2e-5);
    }
  }
  // Search prefers extra spacing without rejecting an exact near-wall goal.
  const Vector3d a(0,.75,.2),b(2.5,.75,.2);AStar astar;astar.initGridMap(env,{100,100,100});
  double search_peak[2];
  for(int enabled=0;enabled<2;++enabled) {
    env->guide_clearance_weight=enabled ? 2. : 0.;
    assert(astar.AstarSearch(.1,a,b));search_peak[enabled]=a.y();
    for(const auto &p:astar.getPath()) {assert(env->fence->contains(p));search_peak[enabled]=std::max(search_peak[enabled],p.y());}
    assert((astar.getPath().front()-a).norm()<1e-12 && (astar.getPath().back()-b).norm()<1e-12);
  }
  assert(search_peak[1]>search_peak[0]+.05);
  std::cout<<"PASS shared distance/point/curve gradients, field corners and soft A*; guide peak_y "<<search_peak[0]<<" -> "<<search_peak[1]<<"\n";

  rclcpp::init(argc,argv);
  rclcpp::NodeOptions options;options.parameter_overrides({
    {"manager/max_vel",.2},{"manager/max_acc",.3},{"manager/max_jerk",.6},
    {"manager/horizontal_norm_limits",true},{"manager/control_points_distance",.1},
    {"manager/feasibility_tolerance",.05},{"manager/planning_horizon",2.}, {"manager/drone_id",0},
    {"optimization/lambda_smooth",1.},{"optimization/lambda_collision",1.},
    {"optimization/lambda_feasibility",.1},{"optimization/lambda_fitness",1.},{"optimization/dist0",.1}});
  auto node=std::make_shared<rclcpp::Node>("clearance_regression",options);
  EGOPlannerManager manager;manager.initPlanModules(node,std::make_shared<PlanningVisualization>(node));
  manager.deliverTrajToOptimizer();manager.setDroneIdtoOpt();
  manager.grid_map_->map=map;manager.grid_map_->fence=env->fence;
  manager.grid_map_->height_min=.15;manager.grid_map_->height_max=.25;
  manager.grid_map_->preferred_clearance=.2;
  const Vector3d zero=Vector3d::Zero();double minimum_gap[2];
  std::ofstream trace;if(const char *file=std::getenv("EGO_CLEARANCE_TRACE")) trace.open(file);
  if(trace) trace<<"enabled,t,x,y,z,clearance\n";
  for(int enabled=0;enabled<2;++enabled) {
    manager.grid_map_->clearance_weight=enabled ? .2 : 0.;
    manager.grid_map_->guide_clearance_weight=enabled ? 2. : 0.;
    const auto begin=std::chrono::steady_clock::now();
    assert(manager.reboundReplan(a,zero,zero,b,zero,true,false,node->now(),true));
    const auto curve=manager.local_data_.position_traj_;const double T=manager.local_data_.duration_;
    assert(manager.grid_map_->curveClear(curve));
    assert((UniformBspline(curve).evaluateDeBoorT(0)-a).norm()<1e-8);
    assert((UniformBspline(curve).evaluateDeBoorT(T)-b).norm()<1e-8);
    minimum_gap[enabled]=.2;
    for(double t=0.;t<=T;t+=.01) {
      const auto p=UniformBspline(curve).evaluateDeBoorT(t);const double d=map->clearanceXY(p,.2).first;
      minimum_gap[enabled]=std::min(minimum_gap[enabled],d);
      if(trace) trace<<enabled<<","<<t<<","<<p.x()<<","<<p.y()<<","<<p.z()<<","<<d<<"\n";
    }
    std::cout<<"near-but-not-colliding enabled="<<enabled<<" min_gap="<<minimum_gap[enabled]<<" compute_ms="
      <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count()<<"\n";
  }
  assert(minimum_gap[1]>minimum_gap[0]+.02);
  // Corridor too narrow for the preferred 20 cm EACH SIDE remains navigable.
  wall.clear();for(double x=-.3;x<2.9;x+=.05) for(double y:{-.72,.72}) wall.push_back({x,y,.01});
  map->update(wall,{1,0,.2},2.);
  const Vector3d ca(0,0,.2),cb(2.5,0,.2);
  assert(!map->blocked(ca) && env->clearanceCost(ca)>0.);
  const auto symmetric=map->clearanceXY({1,0,.2},.2);
  assert(symmetric.second.norm()<1e-8);
  assert(astar.AstarSearch(.1,ca,cb));
  AStar route_astar;route_astar.initGridMap(route,{100,100,100});
  assert(route_astar.AstarSearch(.1,ca,cb));
  assert(manager.reboundReplan(ca,zero,zero,cb,zero,true,false,node->now(),true));
  assert(manager.grid_map_->curveClear(manager.local_data_.position_traj_));
  std::cout<<"PASS optimizer increases spacing without collisions; soft preference keeps narrow corridor usable\n";
  // The same objective works for the physical field, even without obstacles.
  // Exact near-edge goals stay valid; only the free middle of the curve moves.
  map->update({},Vector3d(1,0,.2),2.1);
  const double edge_y=env->fence->minimum().y()+.05;
  double mid_y[2];
  for(int enabled=0;enabled<2;++enabled) {
    manager.grid_map_->clearance_weight=enabled ? .2 : 0.;
    assert(manager.reboundReplan({0,edge_y,.2},zero,zero,{2.5,edge_y,.2},zero,true,false,node->now(),true));
    auto curve=manager.local_data_.position_traj_;const double T=curve.getTimeSum();
    assert(manager.grid_map_->curveClear(curve));mid_y[enabled]=curve.evaluateDeBoorT(T*.5).y();
    assert((curve.evaluateDeBoorT(T)-Vector3d(2.5,edge_y,.2)).norm()<1e-8);
  }
  assert(mid_y[1]>mid_y[0]+.02);
  const auto saved=manager.local_data_.position_traj_.getControlPoint();
  assert(!manager.reboundReplan({0,edge_y,.2},zero,zero,{bound.x()+.01,0,.2},zero,true,false,node->now(),true));
  assert((saved-manager.local_data_.position_traj_.getControlPoint()).norm()<1e-12);
  std::cout<<"PASS field preference moves interior away from edge without clipping goals; midpoint_y "
           <<mid_y[0]<<" -> "<<mid_y[1]<<"; outside goal rejected, previous reference retained\n";
  rclcpp::shutdown();
}
