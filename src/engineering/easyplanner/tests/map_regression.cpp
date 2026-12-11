#include <ego_planner/local_map.h>
#include <ego_planner/free_space.h>
#include <ego_planner/planner_manager.h>
#include <ego_planner/local_target.h>
#include <ego_planner/curve_heading.h>
#include <cassert>
#include <chrono>
#include <iostream>
#include <fstream>
using namespace ego_planner;
using Eigen::Vector3d;
static UniformBspline line(Vector3d a,Vector3d b) {
  Eigen::MatrixXd c(3,6);c.leftCols(3).colwise()=a;c.rightCols(3).colwise()=b;
  return UniformBspline(c,3,1.);
}
int main(int argc,char **argv) {
  LocalMapConfig c;c.minimum={-3,-3,-1};c.maximum={3,3,3};c.inflation_xy=.2;
  c.inflation_down=.11;c.inflation_up=.30;
  auto map=std::make_shared<LocalObstacleMap>(c);
  assert(!map->valid() && map->blocked({0,0,.2}));
  map->update({{1,0,.2}},{0,0,.2},10.);
  assert(map->fresh(10.4,.5) && !map->fresh(10.6,.5));
  assert(map->blocked({1,0,.2}) && map->blocked({1,0,.49}) && map->blocked({1,0,.10}));
  assert(!map->blocked({1,0,.7}) && !map->blocked({1,0,-.2}));
  assert(!map->blocked({0,0,.2}) && map->blocked({2.1,0,.2}));
  assert(!map->segmentClear({0,0,.2},{1.8,0,.2}));
  assert(map->segmentClear({0,.6,.2},{1.8,.6,.2}));
  assert(!map->curveClear(line({0,0,.2},{1.8,0,.2})));
  assert(map->curveClear(line({0,.6,.2},{1.8,.6,.2})));
  assert(!map->update({},Vector3d::Zero(),9.));assert(map->occupiedCount()==1);
  map->update({},Vector3d::Zero(),10.1);assert(map->occupiedCount()==0);
  assert(map->curveClear(line({0,0,.2},{1.8,0,.2})));
  // Observation halo: points beyond the query box must still inflate into it.
  map->update({{2.1,0,.2}},Vector3d::Zero(),10.2);assert(map->blocked({1.99,0,.2}));
  map->update({},Vector3d(1,0,0),10.3);assert(!map->blocked({2.1,0,.2}));
  // A curved path with coincident endpoints can still cross an obstacle.
  Eigen::MatrixXd loop(3,9);loop.setZero();loop.row(2).setConstant(.2);
  loop.row(0)<<0,0,0,1.5,1.5,1.5,0,0,0;
  map->update({{1,0,.2}},Vector3d::Zero(),10.4);
  assert(!map->curveClear(UniformBspline(loop,3,1.)));
  assert(map->curveClear(UniformBspline(loop,3,1.),0.,.2));
  assert(!map->curveClear(UniformBspline(loop,3,1.),.5,2.));
  c.retention_s=.2;LocalObstacleMap retained(c);
  retained.update({{1,0,.2}},Vector3d::Zero(),10.);
  retained.update({},Vector3d::Zero(),10.1);assert(retained.occupiedCount()==1);
  retained.update({},Vector3d::Zero(),10.21);assert(retained.occupiedCount()==0);
  auto env=std::make_shared<GridMap>();env->map=map;AStar search;search.initGridMap(env,{100,100,100});
  assert(search.AstarSearch(.1,{0,0,.2},{1.8,0,.2}));
  auto path=search.getPath();assert((path.front()-Vector3d(0,0,.2)).norm()<1e-9);
  assert((path.back()-Vector3d(1.8,0,.2)).norm()<1e-9);
  for(size_t i=1;i<path.size();++i) assert(map->segmentClear(path[i-1],path[i]));
  assert(!search.AstarSearch(.1,{0,0,.2},{1,0,.2}));assert(search.getPath().empty());
  // Requested ground-preview policy: 0.6 m XY, occupied Z layer only.
  LocalMapConfig flat=c;flat.retention_s=0.;flat.inflation_xy=.6;
  flat.inflation_down=flat.inflation_up=0.;LocalObstacleMap horizontal(flat);
  horizontal.update({{1.03,.03,.25}},Vector3d::Zero(),11.);
  assert(horizontal.blocked({.5,.03,.25}));
  assert(!horizontal.blocked({.2,.03,.25}));
  assert(!horizontal.blocked({1.03,.03,.15}));
  assert(!horizontal.blocked({1.03,.03,.35}));
  // No vertical display inflation, but collision queries sweep the body height.
  flat.query_below=.30;flat.query_above=.11;
  auto body_map=std::make_shared<LocalObstacleMap>(flat);
  body_map->update({{1.,0.,.02}},Vector3d(0,0,.2),12.);
  assert(body_map->blocked({1.,0.,.2}));
  assert(!body_map->blocked({0.,0.,.2}) && !body_map->blocked({1.8,0.,.2}));
  assert(!body_map->segmentClear({0,0,.2},{1.8,0,.2}));
  assert(!body_map->curveClear(line({0,0,.2},{1.8,0,.2})));
  // Query extents do not alter the displayed horizontal-only voxel map.
  for(const auto &v:body_map->voxels(true)) assert(v.z()<.11);
  body_map->update({{1.,0.,.30}},Vector3d(0,0,.2),12.1);
  assert(body_map->blocked({1.,0.,.2})); // overhead hits the upper envelope
  body_map->update({{1.,0.,.50}},Vector3d(0,0,.2),12.2);
  assert(!body_map->blocked({1.,0.,.2})); // sufficiently high object stays clear
  body_map->update({{1.,0.,-.29}},Vector3d(0,0,.2),12.3);
  assert(!body_map->blocked({1.,0.,.2})); // floor does not block level flight
  body_map->update({{1.,0.,.02}},Vector3d(0,0,.2),12.4);
  auto body_env=std::make_shared<GridMap>();body_env->map=body_map;
  body_env->height_min=.15;body_env->height_max=.25;
  AStar body_search;body_search.initGridMap(body_env,{100,100,100});
  assert(!body_search.AstarSearch(.1,{0,0,.149},{1.8,0,.2}));
  assert(body_search.AstarSearchForRebound(.1,{0,0,.149},{1.8,0,.2}));
  assert(std::abs(body_search.getPath().front().z()-.15)<1e-12);
  assert(!body_search.AstarSearch(.1,{0,0,.2},{1,0,.2}));
  assert(body_search.AstarSearchForRebound(.1,{0,0,.2},{1,0,.2}));
  assert(body_search.getPath().back().x()>1.6);
  for(size_t i=1;i<body_search.getPath().size();++i)
    assert(body_env->segmentClear(body_search.getPath()[i-1],body_search.getPath()[i]));
  assert(body_search.AstarSearch(.1,{0,0,.2},{1.8,0,.2}));
  for(size_t i=1;i<body_search.getPath().size();++i)
    assert(body_env->segmentClear(body_search.getPath()[i-1],body_search.getPath()[i]));
  assert(!body_map->blocked({0,0,.2}));
  assert(body_map->contains({0,0,2.15}) && body_map->blocked({0,0,2.15})); // body must fit too
  assert(!body_search.AstarSearch(.1,{0,0,.2},{2.8,.2,.2})); // exact search contract unchanged
  assert(body_search.AstarSearch(.1,{0,0,.2},{2.8,.2,.2},1.3));
  const auto local_path=body_search.getPath();
  assert((local_path.back()-Vector3d(0,0,.2)).norm()>=1.3);
  assert((local_path.back()-Vector3d(2.8,.2,.2)).norm()<Vector3d(2.8,.2,0).norm());
  for(size_t i=1;i<local_path.size();++i) {
    assert(std::abs(local_path[i].z()-.2)<1e-12);
    assert(body_env->segmentClear(local_path[i-1],local_path[i]));
  }
  // Shared deadline cancels target/rebound searches, not collision monitoring.
  AStar timed_search;timed_search.initGridMap(body_env,{100,100,100});
  {
    ScopedPlanningDeadline expired(*body_env,PlanningEnvironment::SteadyClock::now()-std::chrono::milliseconds(1));
    assert(!timed_search.AstarSearch(.1,{0,0,.2},{1.8,0,.2}));
    assert(!timed_search.AstarSearchForRebound(.1,{0,0,.2},{1.8,0,.2}));
    assert(!body_env->curveClear(line({0,0,.2},{1.8,0,.2})));
  }
  assert(!body_env->planningExpired());
  std::cout<<"PASS shared A* deadline without disabling collision queries\n";
  // Restored display/map inflation carries the SAME body-height allowance;
  // queries have zero remaining vertical sweep rather than counting it twice.
  LocalMapConfig restored=flat;
  restored.minimum={-1.05,-1.15,-.46};restored.maximum={5.7,5.,2.74};
  restored.inflation_down=.11;restored.inflation_up=.30;
  restored.query_below=restored.query_above=0.;
  auto vertical=std::make_shared<LocalObstacleMap>(restored);
  vertical->update({{1.,0.,-.213}},{0,0,.2},14.);
  assert(!vertical->blocked({1.,0.,.2}));
  assert(vertical->segmentClear({0,0,.2},{1.8,0,.2}));
  assert(vertical->curveClear(line({0,0,.2},{1.8,0,.2})));
  for(const auto &voxel:vertical->voxels(true)) assert(voxel.z()<.2);
  vertical->update({{1.,0.,.02}},{0,0,.2},14.1);
  assert(vertical->blocked({1.,0.,.2}));
  assert(!vertical->segmentClear({0,0,.2},{1.8,0,.2}));
  assert(!vertical->curveClear(line({0,0,.2},{1.8,0,.2})));
  vertical->update({{1.,0.,.30}},{0,0,.2},14.2);
  assert(vertical->blocked({1.,0.,.2}));
  vertical->update({{1.,0.,.55}},{0,0,.2},14.3);
  assert(!vertical->blocked({1.,0.,.2}));
  std::cout<<"PASS restored asymmetric vertical voxels: floor clearance, low/overhead obstacles and full-curve checks\n";
  std::cout<<"PASS snapshots/expiry/staleness, asymmetric inflation, halo, whole-curve/loop collision, A* detour, body-height sweep with unchanged voxel display\n";
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("map_regression");
  rclcpp::Parameter p[]{ {"manager/max_vel",.2},{"manager/max_acc",.3},
    {"manager/max_jerk",.6},{"manager/horizontal_norm_limits",true},
    {"manager/control_points_distance",.1},{"manager/feasibility_tolerance",.05},
    {"manager/planning_horizon",1.5},{"manager/drone_id",0},
    {"optimization/lambda_smooth",1.},{"optimization/lambda_collision",1.},
    {"optimization/lambda_feasibility",.1},{"optimization/lambda_fitness",1.},
    {"optimization/dist0",.1}};
  rclcpp::NodeOptions options;options.parameter_overrides(std::vector<rclcpp::Parameter>(std::begin(p),std::end(p)));
  node=std::make_shared<rclcpp::Node>("map_native_rebound",options);
  auto vis=std::make_shared<PlanningVisualization>(node);EGOPlannerManager manager;
  manager.initPlanModules(node,vis);manager.deliverTrajToOptimizer();manager.setDroneIdtoOpt();
  c.retention_s=0.;c.inflation_xy=.25;
  map=std::make_shared<LocalObstacleMap>(c);std::vector<Vector3d> wall;
  for(double y=-.2;y<=.2;y+=.05) for(double z=-.1;z<=.7;z+=.05) wall.push_back({.9,y,z});
  map->update(wall,{.8,0,.2},20.);manager.grid_map_->map=map;
  const Vector3d a(0,0,.2),b(1.8,0,.2),zero=Vector3d::Zero();
  assert(!map->curveClear(line(a,b)));
  const auto begin=std::chrono::steady_clock::now();
  const bool success=manager.reboundReplan(a,zero,zero,b,zero,true,false,node->now(),true);
  const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  if(!success) {std::cerr<<"FAIL native obstacle rebound\n";return 1;}
  assert(map->curveClear(manager.local_data_.position_traj_));
  std::cout<<"PASS native EGO rebound/refine avoids a blocked straight line; T="<<manager.local_data_.duration_<<" compute_ms="<<ms<<"\n";
  auto saved=manager.local_data_.position_traj_.getControlPoint();
  assert(!manager.reboundReplan(a,zero,zero,{5.,0,.2},zero,true,false,node->now(),true));
  assert((saved-manager.local_data_.position_traj_.getControlPoint()).norm()<1e-9);
  std::cout<<"PASS failed candidate does not overwrite accepted local trajectory\n";
  // Actual all-yaw body radius and allowance, 0.6 x 0.6 x 1.2 m box;
  // low-height queries must go AROUND it, not fly over the top.
  FieldConfig field;field.enabled=true;field.takeoff_offset={.5,.5,0.};
  c.minimum=field.odomMin();c.maximum=field.odomMax();
  manager.grid_map_->fence=std::make_shared<FieldFence>(field);
  c.inflation_xy=.6;c.inflation_down=c.inflation_up=0.;
  c.query_below=.30;c.query_above=.11;
  map=std::make_shared<LocalObstacleMap>(c);wall.clear();
  for(double x=1.2;x<=1.8+1e-9;x+=.05)
    for(double y=-.3;y<=.3+1e-9;y+=.05)
      for(double z=-.26;z<=.94+1e-9;z+=.1) wall.push_back({x,y,z});
  map->update(wall,{0,0,.2},30.);manager.grid_map_->map=map;
  manager.grid_map_->height_min=.15;manager.grid_map_->height_max=.25;
  manager.configureCurveHeading(20.*std::acos(-1.)/180.,15.*std::acos(-1.)/180.,1.);
  const Vector3d destination(1.6,1.6,.2);
  assert(!map->blocked(a) && !map->blocked(destination));
  const auto actual_begin=std::chrono::steady_clock::now();
  assert(manager.reboundReplan(a,zero,zero,destination,zero,true,false,node->now(),true));
  assert(manager.grid_map_->curveClear(manager.local_data_.position_traj_));
  std::ofstream trace("/tmp/ego-map-check/native-avoidance.csv");trace<<"t,x,y,z,v\n";
  for(double t=0.;t<manager.local_data_.duration_;t+=.02) {
    const auto p=manager.local_data_.position_traj_.evaluateDeBoorT(t);
    trace<<t<<","<<p.x()<<","<<p.y()<<","<<p.z()<<","<<manager.local_data_.velocity_traj_.evaluateDeBoorT(t).norm()<<"\n";
    assert(p.z()>=.15 && p.z()<=.25);
  }
  std::cout<<"PASS actual body inflation / 1.2 m box, low-height avoidance, coordinated heading; compute_ms="
           <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-actual_begin).count()<<"\n";
  // An extreme heading request must reject a candidate before dense fitting
  // grows into GB, while preserving the last accepted trajectory.
  auto accepted=manager.local_data_.position_traj_.getControlPoint();
  manager.configureCurveHeading(1e-6,1e-6,1.);
  const auto bounded_begin=std::chrono::steady_clock::now();
  assert(!manager.reboundReplan(a,zero,zero,destination,zero,true,false,node->now(),true));
  assert(std::chrono::duration<double>(std::chrono::steady_clock::now()-bounded_begin).count()<.5);
  assert((accepted-manager.local_data_.position_traj_.getControlPoint()).norm()<1e-9);
  std::cout<<"PASS excessive heading retime rejects within fitting budget without replacing the accepted curve\n";
  // Return-start case found by the isolated ROS execution fixture.
  field.minimum={-1.05,-1.15,-.26};field.maximum={5.70,5.00,2.74};
  field.takeoff_offset.setZero();field.vehicle.horizontal_error=.07;field.vehicle.extra_xy=0.;
  manager.grid_map_->fence=std::make_shared<FieldFence>(field);
  c.minimum=field.minimum;c.minimum.z()-=.20;c.maximum=field.maximum;
  map=std::make_shared<LocalObstacleMap>(c);wall.clear();
  for(double x=2.37;x<=3.02+.04;x+=.08)
    for(double y=.17;y<=.83+.04;y+=.08)
      for(double z=-.28;z<=.85+.04;z+=.08) wall.push_back({x,y,z});
  const Vector3d back_start(3.9,.5,.2),back_goal(0,0,.2);
  map->update(wall,back_start,40.);manager.grid_map_->map=map;
  manager.configureCurveHeading(20.*std::acos(-1.)/180.,15.*std::acos(-1.)/180.,1.);
  assert(manager.planGlobalTraj(back_start,zero,zero,back_goal,zero,zero));
  auto target=selectLocalTarget(manager.global_data_,back_start,back_goal,1.3,.2,.3);
  const auto base_target=target.p;const Vector3d delta=back_goal-base_target;
  for(double step=.05;step<=delta.norm()+.05;step+=.05) {
    const auto q=(base_target+delta*(std::min(step,delta.norm())/delta.norm())).eval();
    if(q.x()<map->queryMin().x()+.1 || q.y()<map->queryMin().y()+.1) break;
    if(!manager.grid_map_->getInflateOccupancy(q)) {
      const auto ahead=(q+delta.normalized()*std::min(.1,(back_goal-q).norm())).eval();
      if(manager.grid_map_->segmentClear(q,ahead)) {target.p=ahead;break;}
    }
  }
  if(manager.grid_map_->getInflateOccupancy(target.p)) {
    AStar guide;guide.initGridMap(manager.grid_map_,{100,100,100});
    assert(guide.AstarSearch(.1,back_start,back_goal,1.3));
    auto local=guide.getPath();
    for(size_t i=1;i<local.size();++i) for(int axis=0;axis<2;++axis) {
      const double cell=(local[i][axis]-map->config().minimum[axis])/.1;
      assert(std::abs(cell-std::floor(cell)-.5)<1e-8);
    }
    target=targetFromGuide(local,back_goal,.2,.3);
  }
  assert(manager.reboundReplan(back_start,zero,zero,target.p,target.v,true,false,node->now(),false));
  auto returned=manager.local_data_.position_traj_;
  assert(manager.grid_map_->curveClear(returned));
  // Time metadata is also used by interval-specific obstacle/fence checks.
  assert(std::abs(returned.getTimeSum()/(returned.getControlPoint().cols()-3)-returned.getInterval())<1e-10);
  assert((returned.evaluateDeBoorT(0.)-back_start).norm()<1e-9);
  assert(returned.getDerivative().evaluateDeBoorT(0.).norm()<1e-9);
  assert(returned.getDerivative().getDerivative().evaluateDeBoorT(0.).norm()<1e-9);
  assert(returned.getDerivative().evaluateDeBoorT(returned.getTimeSum()).norm()>1e-3);
  assert(CurveHeading(20.*std::acos(-1.)/180.,15.*std::acos(-1.)/180.,1.).timingRatio(returned)<=1.+1e-5);
  std::cout<<"PASS blocked return horizon, stationary geometry-preserving timing and consistent interval metadata\n";
  rclcpp::shutdown();return 0;
}
