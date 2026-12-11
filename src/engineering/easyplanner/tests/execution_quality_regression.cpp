#include <ego_planner/trajectory_quality.h>
#include <ego_planner/segment_timing.h>
#include <cassert>
#include <iostream>
using namespace ego_planner;
using Eigen::Vector3d;

int main() {
  assert(std::abs(stoppingDistance(.2,.3,.6)-.1166666666667)<1e-10);
  assert(std::abs(stoppingDistance(.3,.3,.6)-.225)<1e-12);
  assert(stoppingDistance(.1,.3,.6)<stoppingDistance(.2,.3,.6));
  const ExecutionPreference approach{.5,.04,true};
  assert(arrivalSpeed(.1,.2,.3,.6,approach)<.16);
  assert(arrivalSpeed(.3,.2,.3,.6,approach)>.199);
  assert(arrivalSpeed(0.,.2,.3,.6,approach)>0.); // tolerance avoids an asymptotic/infinite-time arrival
  for(int i=0;i<100;++i)assert(arrivalSpeed(i*.01,.2,.3,.6,approach)<=arrivalSpeed((i+1)*.01,.2,.3,.6,approach));
  assert(arrivalSpeed(.01,.2,.3,.6,{.5,.04,false})==.2);
  assert(arrivalSpeed(.01,.2,.3,.6,{0.,.04,true})==.2);

  PlanningEnvironment clear;
  Eigen::MatrixXd q(3,15);
  for(int i=0;i<q.cols();++i)q.col(i)<<.08*i,0.,.2;
  auto w=q;for(int i=3;i<w.cols()-3;++i)w(1,i)=.04*std::sin(i*1.2);
  UniformBspline straight(q,3,.6),wiggle(w,3,.6);
  const ExecutionPreference cruise{.5,.04,false};
  assert(executionCost(wiggle,clear,.2,.3,.6,cruise)>executionCost(straight,clear,.2,.3,.6,cruise));

  LocalMapConfig config;config.minimum={-2,-2,-1};config.maximum={4,3,2};
  config.local_half_size={4,4,3};config.inflation_xy=.6;
  config.inflation_up=config.inflation_down=0.;config.query_below=.3;config.query_above=.11;
  auto env=std::make_shared<PlanningEnvironment>();env->map=std::make_shared<LocalObstacleMap>(config);
  env->height_min=env->height_max=.2;env->preferred_clearance=.2;env->guide_clearance_weight=2.;
  const Vector3d start(0.,0.,.2),end(2.5,0.,.2);
  env->map->update({},start,1.);
  auto direct=routeGuide(env,start,end);assert(direct.size()==2);
  std::vector<Vector3d> box;
  for(double x=1.;x<1.4;x+=.05)for(double y=-.2;y<.2;y+=.05)box.push_back({x,y,.2});
  env->map->update(box,start,2.);
  const auto detour=routeGuide(env,start,end);
  assert(detour.size()>2 && (detour.front()-start).norm()<1e-12 && (detour.back()-end).norm()<1e-12);
  for(size_t i=1;i<detour.size();++i)assert(env->segmentClear(detour[i-1],detour[i]));
  assert(!env->segmentClear(start,end));
  env->planning_deadline=PlanningEnvironment::SteadyClock::now();assert(routeGuide(env,start,end).empty());
  std::cout<<"PASS jerk-aware arrival preference, tracking effort, direct/obstructed clearance-aware LOS guide and deadline\n";
}
