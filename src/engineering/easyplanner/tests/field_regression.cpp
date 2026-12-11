#include <ego_planner/field.h>
#include <ego_planner/free_space.h>
#include <ego_planner/motion_reference.h>
#include <cassert>
#include <iostream>
using namespace ego_planner;
using Eigen::Vector3d;
int main() {
  FieldConfig c;c.enabled=true;c.takeoff_offset={.5,.5,0.};FieldFence fence(c);
  const double clearance=std::hypot(.375,.375)+.26+.06;
  assert((c.odomMin()-Vector3d(-1.1,-1.1,-.26)).norm()<1e-12);
  assert((c.odomMax()-Vector3d(4.9,4.9,2.74)).norm()<1e-12);
  assert(std::abs(fence.minimum().x()-(-1.1+clearance))<1e-12);
  assert(fence.contains({0,0,.2}) && fence.containsXY({0,0,0}));
  assert(!fence.contains({0,0,0}) && !fence.contains({4.1,0,.2}));
  FieldConfig old=c;old.takeoff_offset.setZero();assert(!FieldFence(old).containsXY({0,0,0}));
  // The tracking allowance is reserved for actual deviations, not subtracted twice.
  assert(fence.actualBodyInside({-.4,0,.2}) && !fence.contains({-.4,0,.2}));
  assert(!fence.actualBodyInside({-.6,0,.2}));
  Eigen::MatrixXd p(3,9);p.setZero();p.row(2).setConstant(.2);p.row(0)<<0,0,0,8,8,8,0,0,0;
  UniformBspline loop(p,3,1.);assert(!fence.curveClear(loop));
  assert(fence.curveClear(loop,0.,.01) && fence.curveClear(loop,5.99,6.));
  // A control point outside the box need not mean that the curve is outside.
  Eigen::MatrixXd hull(3,6);hull.setZero();hull.row(2).setConstant(.2);hull(0,1)=4.2;
  assert(fence.curveClear(UniformBspline(hull,3,1.)));
  // Interior extremum just beyond a boundary: endpoints alone cannot detect it.
  p.setZero();p.row(2).setConstant(.2);p.row(0)<<0,0,0,4.5,4.5,4.5,0,0,0;
  assert(!fence.curveClear(UniformBspline(p,3,1.)));
  PVA state;state.p={4.,0.,.2};state.v={.2,0.,0.};
  auto stop=smoothStop(state,.2,.3,.6,.05,true);assert(!fence.curveClear(stop));
  state.p.x()=3.4;stop=smoothStop(state,.2,.3,.6,.05,true);assert(fence.curveClear(stop));
  auto env=std::make_shared<GridMap>();env->fence=std::make_shared<FieldFence>(c);
  assert(env->getInflateOccupancy({4.1,0,.2}) && !env->getInflateOccupancy({0,0,.2}));
  assert(!env->curveClear(UniformBspline(p,3,1.)));
  AStar astar;astar.initGridMap(env,{100,100,100});assert(astar.AstarSearch(.1,{0,0,.2},{1,.2,.2}));
  for(const auto &x:astar.getPath()) assert(fence.contains(x));
  assert(!astar.AstarSearch(.1,{0,0,.2},{4.1,0,.2}));
  // Measured scene: wider reference fence, same physical field/body geometry.
  // Defaults above keep their original contract; scene.yaml opts into this reserve.
  FieldConfig measured;measured.enabled=true;
  measured.minimum={-1.05,-1.15,-.26};measured.maximum={5.7,5.,2.74};
  auto previous=FieldFence(measured);
  measured.vehicle.horizontal_error=.07;measured.vehicle.extra_xy=0.;
  FieldFence wider(measured);
  assert(std::abs(wider.minimum().x()-(-1.05+std::hypot(.375,.375)+.07))<1e-12);
  assert(wider.contains({0,4.35,.2}) && !previous.contains({0,4.35,.2}));
  assert(wider.contains({-.4,0,.2}) && !previous.contains({-.4,0,.2}));
  const Vector3d edge(0,wider.maximum().y(),.2);
  assert(wider.actualBodyInside(edge+Vector3d(0,.06,0)));
  assert(!wider.actualBodyInside(edge+Vector3d(0,.08,0)));
  assert(!wider.contains({0,4.5,.2}));
  // A clear intermediate endpoint is NOT sufficient: its moving exit must
  // leave a collision-free stopping continuation, even well inside the fence.
  LocalMapConfig flat;flat.minimum={-3,-3,-1};flat.maximum={3,3,3};
  flat.inflation_xy=.6;flat.inflation_up=flat.inflation_down=0.;flat.query_below=.30;flat.query_above=.11;
  auto stop_map=std::make_shared<LocalObstacleMap>(flat);
  stop_map->update({{1.72,0.,.2}},{0,0,.2},13.);
  FieldConfig stop_field;stop_field.enabled=true;
  stop_field.minimum={-3,-3,-1};stop_field.maximum={3,3,3};
  PlanningEnvironment stop_env;stop_env.map=stop_map;
  stop_env.fence=std::make_shared<FieldFence>(stop_field);
  Eigen::MatrixXd approach_points(3,6);approach_points.leftCols(3).colwise()=Vector3d(0,0,.2);
  approach_points.rightCols(3).colwise()=Vector3d(1.,0,.2);
  const auto approach=UniformBspline(approach_points,3,1.);
  assert(stop_env.curveClear(approach));
  const PVA moving_exit{Vector3d(1.,0.,.2),Vector3d(.2,0,0),Vector3d::Zero()};
  const auto blocked_stop=smoothStop(moving_exit,.2,.3,.6,.05,true);
  assert(stop_env.fence->curveClear(blocked_stop));
  assert(!stop_env.curveClear(blocked_stop));
  stop_map->update({},Vector3d(0,0,.2),13.1);
  assert(stop_env.curveClear(blocked_stop));
  std::cout<<"PASS obstacle-aware stopping continuation inside a geometrically valid field\n";
  std::cout<<"PASS physical-to-new-odom placement, all-yaw body/error inset, reference/actual separation, exact cubic extrema, stopping envelope, fence-only A*\n";
}
