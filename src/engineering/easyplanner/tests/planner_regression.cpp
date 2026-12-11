#include <ego_planner/planner_manager.h>
#include <ego_planner/local_target.h>
#include <ego_planner/workspace.h>
#include <ego_planner/reference_trajectory.h>
#include <ego_planner/motion_reference.h>
#include <ego_planner/curve_heading.h>
#include <ego_planner/segment_timing.h>
#include <cassert>
#include <cmath>
#include <iostream>
#include <fstream>
#include <cstdlib>
#include <limits>

namespace ego_planner {
class OptimizerRegression {
 public:
  static void run() {
    BsplineOptimizer opt;opt.bending_weight_=.0003;Eigen::MatrixXd q(3,9);
    for(int i=0;i<9;++i)q.col(i)<<.1*i,.2*std::sin(.7*i),.2;
    Eigen::MatrixXd g=Eigen::MatrixXd::Zero(3,9);double value;opt.calcSmoothnessCost(q,value,g);
    for(int i=0;i<9;++i)for(int a=0;a<3;++a) {
      auto plus=q,minus=q;plus(a,i)+=1e-6;minus(a,i)-=1e-6;
      Eigen::MatrixXd scratch=Eigen::MatrixXd::Zero(3,9);double f1,f2;
      opt.calcSmoothnessCost(plus,f1,scratch);scratch.setZero();opt.calcSmoothnessCost(minus,f2,scratch);
      assert(std::abs((f1-f2)/2e-6-g(a,i))<1e-7);
    }
    PlanningEnvironment environment;
    Eigen::MatrixXd p(3,20);
    for(int i=0;i<20;++i) {const double x=.12*i;p.col(i)<<x,.3*std::tanh((x-1.1)/.5),.2;}
    p.leftCols(3).colwise()=p.col(2).eval();p.rightCols(3).colwise()=p.col(17).eval();
    UniformBspline curve(p,3,2.5);CurveHeading heading(10.*M_PI/180.,7.5*M_PI/180.,1.);
    assert(heading.timingRatio(curve)<=1.+1e-5);
    auto result=allocateSegmentTime(curve,&heading,environment,.2,.3,.6,.05,true);
    std::cout<<"LOCAL TIMING gain="<<result.gain<<" error="<<result.fit_error<<" checked="<<result.checked<<std::endl;
    assert(result.gain>1.1 && result.fit_error<=.005);
    double ratio;assert(result.curve.checkFeasibility(ratio));assert(heading.timingRatio(result.curve)<=1.+1e-5);
    auto v0=curve.getDerivative(),a0=v0.getDerivative(),v1=result.curve.getDerivative(),a1=v1.getDerivative();
    for(bool end:{false,true}) {
      const double t0=end?curve.getTimeSum():0.,t1=end?result.curve.getTimeSum():0.;
      assert((curve.evaluateDeBoorT(t0)-result.curve.evaluateDeBoorT(t1)).norm()<1e-9);
      assert((v0.evaluateDeBoorT(t0)-v1.evaluateDeBoorT(t1)).norm()<1e-9);
      assert((a0.evaluateDeBoorT(t0)-a1.evaluateDeBoorT(t1)).norm()<1e-9);
    }
    environment.planning_deadline=PlanningEnvironment::SteadyClock::now();
    const auto unchanged=allocateSegmentTime(curve,&heading,environment,.2,.3,.6,.05,true);
    assert(unchanged.gain==1. && unchanged.checked==0);
    std::cout<<"PASS bending gradient, local timed fit, exact endpoint PVA and expired-budget no-op\n";
  }
};
}

static void checkCurveHeading() {
  using namespace ego_planner;
  const double pi=std::acos(-1.),rate=20.*pi/180.,acc=15.*pi/180.;
  const CurveHeading heading(rate,acc,1.);
  Eigen::MatrixXd points(3,11);
  points<<0,0,0,.1,.2,.3,.35,.37,.37,.37,.37,
          0,0,0,0,0,.03,.1,.2,.3,.3,.3,
          .2,.2,.2,.2,.2,.2,.2,.2,.2,.2,.2;
  UniformBspline sharp(points,3,.5),gentle(points,3,2.);
  const double initial_duration=sharp.getTimeSum();
  assert(heading.timingRatio(sharp)>1.1);
  // Time changes must not redefine the geometric heading target. A fixed
  // spatial lookahead has exactly the same target under uniform retiming.
  UniformBspline four_times_slower(points,3,2.);
  assert(std::abs(heading.timingRatio(four_times_slower)-std::max(1.,heading.timingRatio(sharp)/4.))<1e-6);
  assert(std::abs(wrapYaw(heading.entryHeading(sharp,0.)-heading.entryHeading(four_times_slower,0.)))<1e-10);
  assert(heading.timingRatio(gentle)<=1.+1e-5);
  // Pure geometry fixture: scale all knots uniformly, not the native moving-
  // boundary refinement exercised below. This leaves the exact curve intact.
  for(int i=0;i<8 && heading.timingRatio(sharp)>1.+1e-5;++i) {
    const double ratio=1.05*heading.timingRatio(sharp);
    sharp.setKnot((sharp.getKnot()*ratio).eval());
  }
  assert(heading.timingRatio(sharp)<=1.+1e-5 && sharp.getTimeSum()>initial_duration);
  std::ofstream trace;
  if(const char *path=std::getenv("EGO_CURVE_TRACE_PATH")) {
    trace.open(path);trace<<"case,t,x,y,speed,yaw,yaw_rate,yaw_acc\n";
  }
  auto check=[&](UniformBspline curve,YawState start,const char *name) {
    auto schedule=heading.schedule(curve,start);schedule.validate(rate,acc);
    assert(schedule.duration()==curve.getTimeSum());
    assert(schedule.positions.front()==start.position && schedule.rates.front()==start.rate);
    assert(schedule.rates.back()==0.);
    auto velocity=curve.getDerivative();
    for(double t=0.;t<schedule.duration();t+=.01) {
      auto state=schedule.at(t),next=schedule.at(t+1e-6);
      assert(std::abs((next.position-state.position)/1e-6-state.rate)<1e-6);
      assert(std::abs(state.rate)<=rate+1e-8 && std::abs(state.acceleration)<=acc+1e-8);
      if(trace) {
        auto p=curve.evaluateDeBoorT(t);
        trace<<name<<","<<t<<","<<p.x()<<","<<p.y()<<","<<velocity.evaluateDeBoorT(t).head<2>().norm()
             <<","<<state.position<<","<<state.rate<<","<<state.acceleration<<"\n";
      }
    }
    return schedule;
  };
  auto bend=check(sharp,{0.,0.,0.},"retimed_90deg");
  assert(std::abs(wrapYaw(bend.positions.back()-pi/2))<.01);
  check(gentle,{0.,0.,0.},"gentle_90deg");
  Eigen::MatrixXd line=points;line.row(1).setZero();
  UniformBspline straight(line,3,2.);
  assert(heading.timingRatio(straight)==1.);
  auto hold=check(straight,{0.,0.,0.},"straight");
  for(double x:hold.positions) assert(x==0.);
  auto tiny_points=points;
  tiny_points.topRows(2)*=.001;
  UniformBspline tiny(tiny_points,3,.5);
  assert(heading.timingRatio(tiny)==1.);
  const auto tiny_yaw=heading.schedule(tiny,{1.1,0.,0.});
  for(double x:tiny_yaw.positions) assert(x==1.1);
  // Constant-curvature, non-stopping local horizon: clipping lookahead at its
  // end must not manufacture a sharp angular-acceleration limit or needless
  // slowdowns. This arc's true direction rate is only ~5.7 degrees/second.
  Eigen::MatrixXd circle(3,20);
  for(int i=0;i<circle.cols();++i) circle.col(i)<<std::sin(.1*i),1.-std::cos(.1*i),.2;
  UniformBspline arc(circle,3,1.);
  assert(heading.timingRatio(arc)<=1.+1e-5);
  // A new MOVE schedule starts from the scheduled, not measured, yaw/rate.
  const double cut=sharp.getTimeSum()*.4;
  const auto initial=bend.at(cut);
  auto replaced=heading.schedule(gentle,initial);
  assert(replaced.positions.front()==initial.position && replaced.rates.front()==initial.rate);
  // Path spanning +/-pi takes the small, continuous turn through pi.
  Eigen::Matrix2d rotate;
  const double offset=179.*pi/180.;rotate<<cos(offset),-sin(offset),sin(offset),cos(offset);
  Eigen::MatrixXd wrapped=points;wrapped.topRows(2)=(rotate*points.topRows(2)).eval();
  auto wrap=check(UniformBspline(wrapped,3,2.),{offset,0.,0.},"wrap_90deg");
  assert(wrap.positions.back()>pi && std::abs(wrap.positions.back()-offset-pi/2)<.01);
  // S bend: heading reverses smoothly without zeroing translational velocity
  // at its inflection or resetting the yaw state as each local curve changes.
  Eigen::MatrixXd s(3,18);
  for(int i=0;i<s.cols();++i) {
    double f=std::clamp((i-2.)/13.,0.,1.);
    s.col(i)<<f,.08*std::sin(2*pi*f),.2;
  }
  UniformBspline scurve(s,3,2.);
  auto sh=check(scurve,{std::atan2(.08*2*pi,1.),0.,0.},"s_bend");
  assert(*std::min_element(sh.rates.begin(),sh.rates.end())<-.005);
  assert(*std::max_element(sh.rates.begin(),sh.rates.end())>.005);
  assert(scurve.getDerivative().evaluateDeBoorT(scurve.getTimeSum()/2.).head<2>().norm()>.001);
  Eigen::MatrixXd vertical=points;vertical.topRows(2).setZero();
  auto vh=check(UniformBspline(vertical,3,2.),{1.2,0.,0.},"vertical");
  assert(std::abs(vh.positions.back()-1.2)<1e-12);
  std::cout<<"PASS forward-curve yaw, straight/90deg/S/wrap/end holds, bounded angular derivatives and replan handover\n";
  std::cout<<"CURVE sharp 90deg: original_T="<<initial_duration<<" coordinated_T="<<sharp.getTimeSum()
           <<" end_yaw_deg="<<bend.positions.back()*180/pi<<"\n";
}

// No flight interfaces, simulated vehicle or ROS input publisher is created.
int main(int argc,char **argv) {
  ego_planner::OptimizerRegression::run();
  checkCurveHeading();
  const double pi=std::acos(-1.),rate=pi/6.,dt=.02;
  {
  using ego_planner::YawTrajectory;using ego_planner::YawState;
  const auto future_hold=YawTrajectory::hold(.7).at(-.1);
  assert(std::isfinite(future_hold.position) && std::abs(future_hold.position-.7)<1e-12);
  assert(future_hold.rate==0. && future_hold.acceleration==0.);
  for(const auto &boundary: {YawState{.3,0.,0.},YawState{3.13,.2,0.},YawState{-3.13,-.3,0.}}) {
    auto turn=YawTrajectory::turn(boundary,-3.1,rate,rate);
    turn.validate(rate,rate);
    assert(std::abs(turn.at(0.).position-boundary.position)<1e-9);
    assert(std::abs(turn.at(0.).rate-boundary.rate)<1e-9);
    for(double t=0.;t<turn.duration();t+=dt) {
      auto p=turn.at(t),n=turn.at(t+1e-5);
      assert(std::abs(p.rate)<=rate+1e-9 && std::abs(p.acceleration)<=rate+1e-9);
      assert(std::abs((n.position-p.position)/1e-5-p.rate)<1e-5);
      auto tail=turn.tail(t);
      assert(std::abs(tail.at(0.).position-p.position)<1e-9);
      assert(std::abs(tail.at(0.).rate-p.rate)<1e-9);
      assert(std::abs(tail.at(tail.duration()).position-turn.at(turn.duration()).position)<1e-9);
    }
    assert(std::abs(ego_planner::wrapYaw(turn.at(turn.duration()).position+3.1))<1e-9);
    assert(turn.at(turn.duration()+1.).rate==0.);
  }
  // Online same-direction target updates retain angular momentum instead of
  // requiring zero rate at each new goal. Nearer/reverse targets still brake.
  YawState online{0.,.3,0.};
  for(int i=0;i<50;++i) {
    auto profile=YawTrajectory::turn(online,2.+.1*std::sin(i*.2),rate,rate);
    auto next=profile.at(dt);
    assert(next.rate>=online.rate-1e-10);
    assert(std::abs(next.rate-online.rate)<=rate*dt+1e-9);
    assert(std::abs(profile.at(profile.duration()).position-(2.+.1*std::sin(i*.2)))<1e-8);
    online=next;
  }
  auto reversing=YawTrajectory::turn(online,-1.,rate,rate);
  assert(std::abs(reversing.at(0.).rate-online.rate)<1e-10);
  assert(reversing.at(dt).rate<online.rate);
  std::cout<<"PASS online heading updates keep same-direction rate and smoothly reverse\n";
  for(double speed:{-.3490658503988659,-.2,-1e-7,0.,1e-7,.2,.3490658503988659}) {
    const YawState boundary{3.13,speed,0.};const double acceleration=15.*pi/180.;
    auto stop=YawTrajectory::stop(boundary,20.*pi/180.,acceleration);
    stop.validate(20.*pi/180.,acceleration);
    assert(std::abs(stop.at(0.).position-boundary.position)<1e-10);
    assert(std::abs(stop.at(0.).rate-speed)<1e-10);
    assert(std::abs(stop.duration()-std::abs(speed)/acceleration)<1e-8);
    assert(std::abs(stop.positions.back()-boundary.position-speed*std::abs(speed)/(2.*acceleration))<1e-9);
    for(double t=0.;t<stop.duration();t+=.001) {
      const auto state=stop.at(t);
      assert(std::abs(state.rate)<=std::abs(speed)+1e-9);
      assert(state.rate*speed>=-1e-10);
    }
  }
  assert(YawTrajectory::stop({0.,0.,0.},.35,.26).duration()==0.);
  std::cout<<"PASS yaw stop preserves angular boundary without cancelled MOVE duration/turn\n";
  auto crossing=YawTrajectory::turn({179.*pi/180.,0.,0.},-179.*pi/180.,rate,rate);
  assert(crossing.at(crossing.duration()/2.).rate>0.);
  auto invalid=crossing;invalid.positions.back()+=.1;
  bool rejected=false;try{invalid.validate(rate,rate);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
  std::cout<<"PASS bounded yaw profiles, retarget/tail continuity, wrap and invalid schedule rejection\n";
  }
  ego_planner::Workspace workspace;
  workspace.validate();
  assert(workspace.contains(0.,0.) && workspace.contains(5.4,5.4));
  assert(!workspace.contains(-.001,1.) && !workspace.contains(1.,5.401));
  workspace.x_min=-.6;workspace.x_max=5.4;
  assert(workspace.contains(-.5,1.) && !workspace.contains(5.5,1.));
  std::cout<<"PASS configurable target rectangle\n";
  rclcpp::init(argc,argv);
  auto options=rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("frame_id","odom"),
    rclcpp::Parameter("manager/max_vel",.2),
    rclcpp::Parameter("manager/max_acc",.3),
    rclcpp::Parameter("manager/control_points_distance",.1),
    rclcpp::Parameter("manager/feasibility_tolerance",.05),
    rclcpp::Parameter("manager/planning_horizon",2.),
    rclcpp::Parameter("manager/drone_id",0),
    rclcpp::Parameter("optimization/lambda_smooth",1.),
    rclcpp::Parameter("optimization/lambda_collision",.5),
    rclcpp::Parameter("optimization/lambda_feasibility",.1),
    rclcpp::Parameter("optimization/lambda_fitness",1.)});
  auto node=std::make_shared<rclcpp::Node>("planner_regression",options);
  node->declare_parameter("frame_id","odom");
  auto vis=std::make_shared<ego_planner::PlanningVisualization>(node);
  ego_planner::EGOPlannerManager planner;
  planner.initPlanModules(node,vis);planner.deliverTrajToOptimizer();planner.setDroneIdtoOpt();
  const Eigen::Vector3d zero=Eigen::Vector3d::Zero(), goal(2,0,.2), start(0,0,.2);
  assert(planner.planGlobalTraj(start,zero,zero,goal,zero,zero));
  auto first=ego_planner::selectLocalTarget(planner.global_data_,start,goal,1.,.2,.3);
  auto last=ego_planner::selectLocalTarget(planner.global_data_,Eigen::Vector3d(1.5,0,.2),goal,1.,.2,.3);
  assert((last.p-goal).norm()<1e-12);
  assert(last.v.norm()==0.);
  assert(first.v.norm()>0.); // Intermediate local targets must not force a stop.
  std::cout<<"PASS exact-duration target and intermediate target velocity\n";

  auto epoch=node->now();
  assert(planner.reboundReplan(start,zero,zero,first.p,first.v,true,false,epoch,false));
  assert(planner.local_data_.velocity_traj_.evaluateDeBoorT(planner.local_data_.duration_).norm()>1e-3);
  std::cout<<"PASS intermediate local trajectory keeps non-zero terminal velocity\n";
  assert(planner.reboundReplan(start,zero,zero,goal,zero,true,false,epoch,true));
  auto &data=planner.local_data_;
  assert((data.position_traj_.evaluateDeBoorT(0)-start).norm()<1e-10);
  assert(data.velocity_traj_.evaluateDeBoorT(0).norm()<1e-10);
  assert(data.acceleration_traj_.evaluateDeBoorT(0).norm()<1e-10);
  assert(data.start_time_==epoch);
  for (int iteration=0;iteration<6;++iteration) {
    const double t=std::min(1.0,data.duration_/3.);
    Eigen::Vector3d p=data.position_traj_.evaluateDeBoorT(t);
    Eigen::Vector3d v=data.velocity_traj_.evaluateDeBoorT(t);
    Eigen::Vector3d a=data.acceleration_traj_.evaluateDeBoorT(t);
    epoch=data.start_time_+rclcpp::Duration::from_seconds(t);
    assert(planner.reboundReplan(p,v,a,goal,zero,false,false,epoch,true));
    assert((data.position_traj_.evaluateDeBoorT(0)-p).norm()<1e-9);
    assert((data.velocity_traj_.evaluateDeBoorT(0)-v).norm()<1e-9);
    assert((data.acceleration_traj_.evaluateDeBoorT(0)-a).norm()<1e-9);
    assert(data.start_time_==epoch);
    assert((data.position_traj_.evaluateDeBoorT(data.duration_)-goal).norm()<1e-9);
    assert(data.velocity_traj_.evaluateDeBoorT(data.duration_).norm()<1e-9);
    assert(data.acceleration_traj_.evaluateDeBoorT(data.duration_).norm()<1e-9);
  }
  std::cout<<"PASS moving-PVA replan boundaries and reference epoch\n";
  {
    const auto saved=planner.planningState();
    const double cut=std::min(1.,data.duration_/4.);
    const Eigen::Vector3d p=data.position_traj_.evaluateDeBoorT(cut),
      v=data.velocity_traj_.evaluateDeBoorT(cut),a=data.acceleration_traj_.evaluateDeBoorT(cut);
    const Eigen::Vector3d destination(2.,.4,.2);
    const std::vector<Eigen::Vector3d> guide{p,(p+destination)*.5,destination};
    const auto activation=data.start_time_+rclcpp::Duration::from_seconds(cut);
    assert(planner.reboundReplan(p,v,a,destination,zero,true,false,activation,true,&guide));
    auto &guided=planner.local_data_;
    assert(planner.guidedSeed());
    assert((guided.position_traj_.evaluateDeBoorT(0.)-p).norm()<1e-9);
    assert((guided.velocity_traj_.evaluateDeBoorT(0.)-v).norm()<1e-9);
    assert((guided.acceleration_traj_.evaluateDeBoorT(0.)-a).norm()<1e-9);
    assert((guided.position_traj_.evaluateDeBoorT(guided.duration_)-destination).norm()<1e-9);
    assert(guided.velocity_traj_.evaluateDeBoorT(guided.duration_).norm()<1e-9);
    assert(guided.acceleration_traj_.evaluateDeBoorT(guided.duration_).norm()<1e-9);
    planner.restorePlanningState(saved);
    std::cout<<"PASS path-guided native initialization preserves moving future PVA, terminal rest and activation\n";
  }
  {
    // A straight cruising warm start must not inherit the polynomial
    // initializer's 1.5x time padding after equal-distance resampling.
    const auto saved=planner.planningState();
    Eigen::MatrixXd q(3,20);
    for(int i=0;i<q.cols();++i)q.col(i)<<.1*(i-1),0.,.2;
    ego_planner::UniformBspline line(q,3,.5);
    auto &old=planner.local_data_;old.position_traj_=line;
    old.velocity_traj_=line.getDerivative();old.acceleration_traj_=old.velocity_traj_.getDerivative();
    old.duration_=line.getTimeSum();old.start_time_=node->now();old.start_pos_=line.evaluateDeBoorT(0.);
    const auto activation=old.start_time_+rclcpp::Duration::from_seconds(1.);
    const Eigen::Vector3d p0=line.evaluateDeBoorT(1.),v0(.2,0.,0.);
    const Eigen::Vector3d same_exit=line.evaluateDeBoorT(line.getTimeSum());
    assert(planner.reboundReplan(p0,v0,zero,same_exit,v0,false,false,activation,false));
    auto &fresh=planner.local_data_;
    assert((fresh.position_traj_.evaluateDeBoorT(0.)-p0).norm()<1e-9);
    assert((fresh.velocity_traj_.evaluateDeBoorT(0.)-v0).norm()<1e-9);
    assert(fresh.acceleration_traj_.evaluateDeBoorT(0.).norm()<1e-9);
    const double progress=fresh.position_traj_.evaluateDeBoorT(2.).x()-p0.x();
    std::cout<<"CRUISE warm-start 2s progress="<<progress<<std::endl;
    assert(progress>.36); // > 0.18 m/s mean, with no obstacle or yaw demand.
    planner.restorePlanningState(saved);
    std::cout<<"PASS nominal-speed warm-start timing with exact future PVA; 2s progress="<<progress<<"\n";
  }
  double peak_v=0.,peak_a=0.,peak_j=0.;
  auto jerk=data.acceleration_traj_.getDerivative();
  for(int i=0;i<=1000;++i) {
    double t=data.duration_*i/1000.;
    auto p=data.position_traj_.evaluateDeBoorT(t);
    auto v=data.velocity_traj_.evaluateDeBoorT(t);
    auto a=data.acceleration_traj_.evaluateDeBoorT(t);
    assert(p.allFinite()&&v.allFinite()&&a.allFinite());
    peak_v=std::max(peak_v,v.norm());peak_a=std::max(peak_a,a.norm());
    peak_j=std::max(peak_j,jerk.evaluateDeBoorT(t).norm());
  }
  std::cout<<"SAMPLED last plan: T="<<data.duration_<<" vmax="<<peak_v<<" amax="<<peak_a
           <<" jmax="<<peak_j<<" end_error="<<(data.position_traj_.evaluateDeBoorT(data.duration_)-goal).norm()
           <<" end_speed="<<data.velocity_traj_.evaluateDeBoorT(data.duration_).norm()<<"\n";

  // Ideal reference execution, including a new target while moving. This is not
  // a vehicle dynamics simulation and makes no claim about tracking accuracy.
  Eigen::Vector3d destination(4,0,.2), p=start, v=zero, a=zero;
  const auto base=node->now();
  assert(planner.planGlobalTraj(p,v,a,destination,zero,zero));
  bool final=false, running=false, finished=false;
  int next_replan=0, plans=0;
  double max_v=0.,max_a=0.,max_j=0.;
  std::ofstream trace;
  if(const char *path=std::getenv("EGO_TRACE_PATH")) {
    trace.open(path);trace<<"t,x,y,z,vx,vy,vz,ax,ay,az,jx,jy,jz\n";
  }
  for(int i=0;i<3000;++i) {
    auto now=base+rclcpp::Duration::from_seconds(i*.02);
    double t=running ? (now-data.start_time_).seconds() : 0.;
    if(running) {
      p=data.position_traj_.evaluateDeBoorT(t);
      v=data.velocity_traj_.evaluateDeBoorT(t);
      a=data.acceleration_traj_.evaluateDeBoorT(t);
      if(t>=data.duration_ && final) { finished=true;break; }
    }
    const bool new_goal=i==200;
    if(new_goal) {
      destination=Eigen::Vector3d(1.5,1.5,.2);
      assert(planner.planGlobalTraj(p,v,a,destination,zero,zero));
    }
    if(!running || new_goal || (i>=next_replan && (!final || (p-destination).norm()>.5))) {
      auto target=ego_planner::selectLocalTarget(planner.global_data_,p,destination,2.,.2,.3);
      final=(target.p-destination).norm()<1e-3;
      bool ok=planner.reboundReplan(p,v,a,target.p,target.v,new_goal||!running,false,now,final);
      if(!ok && running && !new_goal)ok=planner.reboundReplan(p,v,a,target.p,target.v,true,false,now,final);
      assert(ok);
      assert((data.position_traj_.evaluateDeBoorT(0)-p).norm()<1e-8);
      assert((data.velocity_traj_.evaluateDeBoorT(0)-v).norm()<1e-8);
      assert((data.acceleration_traj_.evaluateDeBoorT(0)-a).norm()<1e-8);
      running=true;next_replan=i+50;++plans;t=0.;
    }
    auto j=data.acceleration_traj_.getDerivative().evaluateDeBoorT(t);
    max_v=std::max(max_v,v.norm());max_a=std::max(max_a,a.norm());max_j=std::max(max_j,j.norm());
    assert(p.allFinite()&&v.allFinite()&&a.allFinite()&&j.allFinite());
    if(trace)trace<<i*.02<<","<<p.x()<<","<<p.y()<<","<<p.z()<<","<<v.x()<<","<<v.y()<<","<<v.z()
      <<","<<a.x()<<","<<a.y()<<","<<a.z()<<","<<j.x()<<","<<j.y()<<","<<j.z()<<"\n";
  }
  assert(finished);
  assert((p-destination).norm()<1e-9 && v.norm()<1e-9 && a.norm()<1e-9);
  std::cout<<"PASS full reference execution with mid-course goal change; plans="<<plans
           <<" norm_vmax="<<max_v<<" norm_amax="<<max_a<<" norm_jmax="<<max_j<<"\n";
  const double near_end = data.duration_ - .001;
  Eigen::Vector3d late_p = data.position_traj_.evaluateDeBoorT(near_end);
  Eigen::Vector3d late_v = data.velocity_traj_.evaluateDeBoorT(near_end);
  Eigen::Vector3d late_a = data.acceleration_traj_.evaluateDeBoorT(near_end);
  epoch = data.start_time_ + rclcpp::Duration::from_seconds(near_end);
  assert(planner.reboundReplan(late_p, late_v, late_a, late_p + Eigen::Vector3d(.05,0,0),
                              zero, false, false, epoch, true));
  std::cout<<"PASS late short warm-start regenerates without an empty-segment loop\n";
  // A new goal behind a moving vehicle exposed a refine result that exceeded
  // both configured derivative limits. Verify the FINAL published candidate.
  for (double distance : {.05,.15,.30}) for (double speed : {.04,.10,.18}) {
    const Eigen::Vector3d reverse_start(distance,distance,.2);
    const Eigen::Vector3d reverse_v(speed,speed,0), reverse_a(.06,.06,0);
    assert(planner.reboundReplan(reverse_start,reverse_v,reverse_a,start,zero,
                                true,false,node->now(),true));
    auto candidate=planner.local_data_.position_traj_;
    candidate.setPhysicalLimits(.2,.3,.05);
    double ratio;
    if (!candidate.checkFeasibility(ratio,false))
      std::cerr<<"FAILED reverse distance="<<distance<<" speed="<<speed<<" ratio="<<ratio<<std::endl;
    assert(candidate.checkFeasibility(ratio,false));
    assert((candidate.evaluateDeBoorT(0)-reverse_start).norm()<1e-9);
    assert((candidate.getDerivative().evaluateDeBoorT(0)-reverse_v).norm()<1e-9);
    assert((candidate.getDerivative().getDerivative().evaluateDeBoorT(0)-reverse_a).norm()<1e-9);
    assert((candidate.evaluateDeBoorT(candidate.getTimeSum())-start).norm()<1e-9);
  }
  std::cout<<"PASS short moving reversals retain PVA and final derivative limits\n";
  for (double speed : {.19,.20}) {
    const Eigen::Vector3d p0(.15,.15,.2),v0(speed,speed,0),a0(.25,.25,0);
    assert(planner.reboundReplan(p0,v0,a0,start,zero,true,false,node->now(),true));
    auto &d=planner.local_data_;double ratio;
    auto candidate=d.position_traj_;candidate.setPhysicalLimits(.2,.3,.05);
    assert(candidate.checkFeasibility(ratio,false));
    assert((d.velocity_traj_.evaluateDeBoorT(0)-v0).norm()<1e-9);
    assert((d.acceleration_traj_.evaluateDeBoorT(0)-a0).norm()<1e-9);
  }
  auto unchanged_id=planner.local_data_.traj_id_;
  assert(!planner.reboundReplan(start,Eigen::Vector3d(.4,0,0),zero,goal,zero,true,false,node->now(),true));
  assert(planner.local_data_.traj_id_==unchanged_id);
  std::cout<<"PASS near-limit initial PVA; impossible boundary never replaces a valid trajectory\n";
  ego_planner::msg::Bspline message;
  message.order=3;message.traj_id=7;message.start_time=data.start_time_;message.final_segment=true;
  auto knots=data.position_traj_.getKnot();
  message.knots.assign(knots.data(),knots.data()+knots.size());
  auto points=data.position_traj_.getControlPoint();
  for(int i=0;i<points.cols();++i) {
    geometry_msgs::msg::Point point;point.x=points(0,i);point.y=points(1,i);point.z=points(2,i);
    message.pos_pts.push_back(point);
  }
  ego_planner::ReferenceTrajectory sampled(message);
  for(int i=0;i<=100;++i) {
    double t=sampled.duration*i/100.;auto ref=sampled.at(t);
    assert((ref.p-data.position_traj_.evaluateDeBoorT(t)).norm()<1e-12);
    assert((ref.v-data.velocity_traj_.evaluateDeBoorT(t)).norm()<1e-12);
    assert((ref.a-data.acceleration_traj_.evaluateDeBoorT(t)).norm()<1e-12);
  }
  auto invalid=message;invalid.knots[2]=invalid.knots[1];
  bool rejected=false;
  try { ego_planner::ReferenceTrajectory bad(invalid); } catch(const std::invalid_argument &) { rejected=true; }
  assert(rejected);
  invalid=message;invalid.pos_pts[0].x=std::numeric_limits<double>::quiet_NaN();rejected=false;
  try { ego_planner::ReferenceTrajectory bad(invalid); } catch(const std::invalid_argument &) { rejected=true; }
  assert(rejected);
  ego_planner::PVA residual;residual.p=Eigen::Vector3d(1.,2.,.2);
  residual.v=Eigen::Vector3d(1e-5,-2e-5,0.);residual.a=Eigen::Vector3d(1e-5,0.,0.);
  auto stop=ego_planner::shortStop(residual,residual.p+residual.v*.1+residual.a*.04/12.,.2,.2,.3,.05);
  auto stopv=stop.getDerivative(),stopa=stopv.getDerivative();
  assert((stop.evaluateDeBoorT(0.)-residual.p).norm()<1e-12);
  assert((stopv.evaluateDeBoorT(0.)-residual.v).norm()<1e-12);
  assert((stopa.evaluateDeBoorT(0.)-residual.a).norm()<1e-12);
  assert(stopv.evaluateDeBoorT(stop.getTimeSum()).norm()<1e-12);
  assert(stopa.evaluateDeBoorT(stop.getTimeSum()).norm()<1e-12);
  ego_planner::msg::MotionTrajectory motion;motion.position=message;motion.behavior="MOVE";
  auto angle=ego_planner::YawTrajectory::turn({0.,0.,0.},1.,pi/6.,pi/6.);
  motion.yaw_times=angle.times;motion.yaw_positions=angle.positions;motion.yaw_rates=angle.rates;
  ego_planner::MotionReference combined(motion,pi/6.,pi/6.);
  assert(combined.end_time>=combined.duration);
  assert(std::abs(combined.heading(combined.epoch+rclcpp::Duration::from_seconds(combined.end_time)).rate)<1e-8);
  std::cout<<"PASS near-coincident C2 stop and atomic position/heading schedule\n";
  std::cout<<"PASS native PVA sampling and invalid spline rejection\n";
  // Project runtime opts into horizontal norm and jerk constraints; legacy
  // native callers above retain their original axis-only contract.
  auto norm_options=options;
  auto parameters=norm_options.parameter_overrides();
  parameters.emplace_back("manager/horizontal_norm_limits",true);
  parameters.emplace_back("manager/max_jerk",.6);
  norm_options.parameter_overrides(parameters);
  auto norm_node=std::make_shared<rclcpp::Node>("planner_norm_regression",norm_options);
  norm_node->declare_parameter("frame_id","odom");
  auto norm_vis=std::make_shared<ego_planner::PlanningVisualization>(norm_node);
  ego_planner::EGOPlannerManager bounded;
  bounded.initPlanModules(norm_node,norm_vis);bounded.deliverTrajToOptimizer();bounded.setDroneIdtoOpt();
  assert(bounded.horizontalNormLimits() && bounded.jerkLimit()==.6);
  struct Boundary {Eigen::Vector3d p,v,a,goal;};
  for(const auto &b:std::vector<Boundary>{
      {start,zero,zero,Eigen::Vector3d(2.,2.,.2)},
      {Eigen::Vector3d(.3,.3,.2),Eigen::Vector3d(.12,.12,0),Eigen::Vector3d(.03,.03,0),start},
      {Eigen::Vector3d(.2,.2,.2),Eigen::Vector3d(.1,0,0),zero,Eigen::Vector3d(.21,.2,.2)},
      {Eigen::Vector3d(0.,.51333109526,.2),Eigen::Vector3d(0.,.15450262860,0.),
       Eigen::Vector3d(0.,.13631035832,0.),Eigen::Vector3d(0.,1.8,.2)},
      {start,Eigen::Vector3d(.2,0,0),Eigen::Vector3d(.04,0,0),Eigen::Vector3d(.5,.1,.2)}}) {
    // Execution uses a geometric global guide while keeping actual PVA in the
    // local spline. Moving boundary terms must not make the guide overshoot.
    assert(bounded.planGlobalTraj(b.p,zero,zero,b.goal,zero,zero));
    for(int i=0;i<=100;++i) {
      auto p=bounded.global_data_.getPosition(bounded.global_data_.global_duration_*i/100.);
      assert(((p-b.p).array()*(b.goal-b.p).array()>=-1e-8).all());
      assert((p-b.p).norm()<=(b.goal-b.p).norm()+1e-8);
    }
    auto target=ego_planner::selectLocalTarget(bounded.global_data_,b.p,b.goal,2.,.2,.3);
    assert(bounded.reboundReplan(b.p,b.v,b.a,target.p,target.v,true,false,norm_node->now(),(target.p-b.goal).norm()<1e-3));
    auto &d=bounded.local_data_;
    assert((d.position_traj_.evaluateDeBoorT(0)-b.p).norm()<1e-8);
    assert((d.velocity_traj_.evaluateDeBoorT(0)-b.v).norm()<1e-8);
    assert((d.acceleration_traj_.evaluateDeBoorT(0)-b.a).norm()<1e-8);
    assert(d.velocity_traj_.getControlPoint().topRows(2).colwise().norm().maxCoeff()<=.2101+1e-8);
    assert(d.acceleration_traj_.getControlPoint().topRows(2).colwise().norm().maxCoeff()<=.3151+1e-8);
    assert(d.acceleration_traj_.getDerivative().getControlPoint().colwise().norm().maxCoeff()<=.6301+1e-8);
    if((target.p-b.goal).norm()<1e-3) {
      assert((d.position_traj_.evaluateDeBoorT(d.duration_)-b.goal).norm()<1e-8);
      assert(d.velocity_traj_.evaluateDeBoorT(d.duration_).norm()<1e-8);
      assert(d.acceleration_traj_.evaluateDeBoorT(d.duration_).norm()<1e-8);
    } else assert(d.velocity_traj_.evaluateDeBoorT(d.duration_).norm()>1e-3);
  }
  std::cout<<"PASS horizontal norm and jerk bounds on diagonal, moving reverse, close goal and near-limit boundaries\n";
  for(const auto &b:std::vector<Boundary>{
      {start,Eigen::Vector3d(.11682903864,0,0),Eigen::Vector3d(.16745222439,0,0),start},
      {start,Eigen::Vector3d(.2,0,0),Eigen::Vector3d(.1,0,0),start},
      {start,Eigen::Vector3d(.12,.12,0),Eigen::Vector3d(.03,.03,0),start},
      {start,zero,Eigen::Vector3d(.1,0,0),start},
      {start,zero,zero,start}}) {
    auto curve=ego_planner::smoothStop({b.p,b.v,b.a},.2,.3,.6,.05,true);
    assert((curve.evaluateDeBoorT(0)-b.p).norm()<1e-8);
    auto v=curve.getDerivative(),a=v.getDerivative(),j=a.getDerivative();
    assert((v.evaluateDeBoorT(0)-b.v).norm()<1e-8);
    assert((a.evaluateDeBoorT(0)-b.a).norm()<1e-8);
    assert(v.getControlPoint().topRows(2).colwise().norm().maxCoeff()<=.2101+1e-8);
    assert(a.getControlPoint().topRows(2).colwise().norm().maxCoeff()<=.3151+1e-8);
    assert(j.getControlPoint().colwise().norm().maxCoeff()<=.6301+1e-8);
    assert(v.evaluateDeBoorT(curve.getTimeSum()).norm()<1e-8);
    assert(a.evaluateDeBoorT(curve.getTimeSum()).norm()<1e-8);
  }
  std::cout<<"PASS dedicated smooth stops preserve PVA and bounded jerk from accelerating, near-speed-limit and diagonal states\n";
  ego_planner::PVA accelerating{start,Eigen::Vector3d(.08,0,0),Eigen::Vector3d(.2,0,0)};
  assert(ego_planner::stoppingPoint(accelerating,.3,.6).position.x()<.1);
  assert(ego_planner::needsStopBeforeGoal(accelerating,start+Eigen::Vector3d(.1,0,0),.2,.3,.6,.05,true));
  assert(!ego_planner::needsStopBeforeGoal(accelerating,start+Eigen::Vector3d(1.,0,0),.2,.3,.6,.05,true));
  std::cout<<"PASS close-goal decision uses the accepted stop envelope after jerk-based duration adjustment\n";
  // Execution opts into coordinated timing; it must retain a moving initial
  // PVA, rather than reducing each sampled velocity independently or forcing
  // every intermediate local target to become a stop.
  bounded.configureCurveHeading(20.*pi/180.,15.*pi/180.,1.);
  const ego_planner::CurveHeading moving_heading(20.*pi/180.,15.*pi/180.,1.);
  bool slowed_bend=false;
  for(const auto &b:std::vector<Boundary>{
      {start,zero,zero,Eigen::Vector3d(1.,1.,.2)},
      {start,Eigen::Vector3d(.10,0,0),zero,Eigen::Vector3d(.8,.3,.2)},
      {start,Eigen::Vector3d(.08,0,0),Eigen::Vector3d(.01,.01,0),Eigen::Vector3d(.5,.2,.2)}}) {
    assert(bounded.reboundReplan(b.p,b.v,b.a,b.goal,zero,true,false,norm_node->now(),true));
    auto &d=bounded.local_data_;
    assert((d.position_traj_.evaluateDeBoorT(0)-b.p).norm()<1e-8);
    assert((d.velocity_traj_.evaluateDeBoorT(0)-b.v).norm()<1e-8);
    assert((d.acceleration_traj_.evaluateDeBoorT(0)-b.a).norm()<1e-8);
    assert(moving_heading.timingRatio(d.position_traj_)<=1.+1e-5);
    assert(d.velocity_traj_.getControlPoint().topRows(2).colwise().norm().maxCoeff()<=.2101+1e-8);
    assert(d.acceleration_traj_.getControlPoint().topRows(2).colwise().norm().maxCoeff()<=.3151+1e-8);
    assert(d.acceleration_traj_.getDerivative().getControlPoint().colwise().norm().maxCoeff()<=.6301+1e-8);
    slowed_bend=slowed_bend || bounded.headingTimeScale()>1.01;
  }
  assert(slowed_bend);
  assert(bounded.reboundReplan(start,Eigen::Vector3d(.08,0,0),zero,Eigen::Vector3d(1.,.25,.2),
                              Eigen::Vector3d(.16,.04,0),true,false,norm_node->now(),false));
  assert(bounded.local_data_.velocity_traj_.evaluateDeBoorT(bounded.local_data_.duration_).norm()>1e-3);
  std::cout<<"PASS coordinated native refinement preserves initial PVA, V/A/J limits and non-zero intermediate exit speed\n";
  // Existing callers remain unlimited. An execution budget can cancel an
  // attempt without modifying its committed curve; RAII restores the budget.
  auto env=bounded.grid_map_;
  const auto committed=bounded.local_data_.position_traj_.getControlPoint();
  ego_planner::BsplineOptimizer timed_optimizer;timed_optimizer.setEnvironment(env);
  assert(!env->planningExpired());
  assert(!ego_planner::BsplineOptimizer::deadlineExit(&timed_optimizer,nullptr,nullptr,0,0,0,0,0,0,0));
  {
    ScopedPlanningDeadline expired(*env,PlanningEnvironment::SteadyClock::now()-std::chrono::milliseconds(1));
    assert(ego_planner::BsplineOptimizer::deadlineExit(&timed_optimizer,nullptr,nullptr,0,0,0,0,0,0,0));
    assert(!bounded.reboundReplan(start,zero,zero,Eigen::Vector3d(1.,.25,.2),zero,true,false,norm_node->now(),true));
    assert((committed-bounded.local_data_.position_traj_.getControlPoint()).norm()<1e-12);
  }
  assert(!env->planningExpired());
  assert(bounded.reboundReplan(start,zero,zero,Eigen::Vector3d(1.,.25,.2),zero,true,false,norm_node->now(),true));
  assert(bounded.planGlobalTraj(start,zero,zero,Eigen::Vector3d(1.,.25,.2),zero,zero));
  auto snapshot=bounded.planningState();
  assert(bounded.planGlobalTraj(start,zero,zero,Eigen::Vector3d(.2,.8,.2),zero,zero));
  bounded.restorePlanningState(snapshot);
  assert((bounded.local_data_.position_traj_.getControlPoint()-snapshot.local.position_traj_.getControlPoint()).norm()<1e-12);
  assert(bounded.global_data_.global_duration_==snapshot.global.global_duration_);
  assert((bounded.global_data_.getPosition(bounded.global_data_.global_duration_)-Eigen::Vector3d(1.,.25,.2)).norm()<1e-9);
  std::cout<<"PASS shared execution deadline cancels without overwriting committed data and restores native caller budget\n";
  rclcpp::shutdown();
}
