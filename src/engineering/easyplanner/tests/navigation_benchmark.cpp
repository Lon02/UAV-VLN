// Deterministic virtual-time reference execution through the REAL planner.
// No Offboard node, mode/arm service, dynamics model, or real sensor is started.
#define main easyplanner_unused_main
#include "../src/planner_node.cpp"
#undef main
#include <rcl/time.h>
#include <fstream>
#include <cstdlib>
#include <cassert>

namespace ego_planner {
class PlannerRuntimeRegression {
 public:
  static bool run(PlannerRuntime &r,const std::string &file,const std::string &scene) {
    auto clock=r.node_->get_clock();
    auto time=[&](double t) {assert(rcl_set_ros_time_override(clock->get_clock_handle(),int64_t((1000.+t)*1e9))==RCL_RET_OK);};
    assert(rcl_enable_ros_time_override(clock->get_clock_handle())==RCL_RET_OK);time(0.);
    r.have_odom_=r.valid_odom_=r.enabled_=true;r.seed_p_={0,0,.2};r.seed_yaw_=0.;
    r.execution_epoch_=r.node_->now();r.phase_="READY";r.goal_=r.pending_goal_=r.seed_p_;
    std::vector<Eigen::Vector3d> world;
    for(double x=-.8;x<5.5;x+=.12)for(double y=-1.1;y<4.9;y+=.12)world.push_back({x,y,-.28});
    if(scene!="empty") {
      std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>> boxes;
      if(scene=="single" || scene=="retarget") boxes={{{1.29,1.30,-.28},{1.96,1.97,.90}}};
      else if(scene=="double") boxes={{{1.09,2.70,-.28},{1.73,3.39,.87}},{{2.37,.17,-.28},{3.02,.83,.85}}};
      else if(scene=="far_blocked") boxes={{{2.1,2.1,-.28},{2.7,2.7,.92}}};
      for(const auto &[lo,hi]:boxes)
        for(double x=lo.x();x<=hi.x()+.04;x+=.08)for(double y=lo.y();y<=hi.y()+.04;y+=.08)for(double z=lo.z();z<=hi.z()+.04;z+=.08)
          if(x<lo.x()+.04||x>hi.x()-.08||y<lo.y()+.04||y>hi.y()-.08||z>hi.z()-.08)world.push_back({x,y,z});
      if(scene=="flight49") {
        // Rotated fitted box geometry and manually selected destinations from
        // flight 49. Reference execution only, not a replay of vehicle dynamics.
        const std::vector<std::vector<Eigen::Vector2d>> polygons={
          {{.1944894,2.6749796},{.7091704,3.1083813},{.3181756,3.5727026},{-.1965055,3.1393009}},
          {{1.6134244,.5694936},{2.2900931,.6645932},{2.1970030,1.3269637},{1.5203343,1.2318641}}};
        for(const auto &poly:polygons)for(int side=0;side<4;++side)
          for(double f=0.;f<=1.;f+=.08)for(double z=-.28;z<=.90;z+=.08) {
            const Eigen::Vector2d xy=poly[side]+f*(poly[(side+1)%4]-poly[side]);world.push_back({xy.x(),xy.y(),z});
          }
      }
    }
    if(scene=="narrow")for(double x=-.4;x<3.6;x+=.08)for(double y:{-.72,.72})
      for(double z=-.2;z<.8;z+=.08)world.push_back({x,y,z});
    const std::vector<Eigen::Vector3d> goals=scene=="flight49" ? std::vector<Eigen::Vector3d>{{3.50430298,3.02188540,.2},{.26514792,.36070108,.2}} :
      scene=="double" ? std::vector<Eigen::Vector3d>{{3.9,.5,.2},{.2,.2,.2}} :
      scene=="narrow" ? std::vector<Eigen::Vector3d>{{3.,0.,.2},{.2,0.,.2}} :
      scene=="far_blocked" ? std::vector<Eigen::Vector3d>{{2.4,2.4,.2}} :
      std::vector<Eigen::Vector3d>{{3.6760807,2.9763587,.2},{.8522145,.2600369,.2}};
    std::ofstream out(file);out<<"t,x,y,z,vx,vy,vz,ax,ay,az,yaw,yaw_rate,yaw_acc,phase,behavior,heading_scale,plan_id,rejected,obstacle_clearance,timing_gain,guided_seed,execution_cost\n";
    int leg=0;double next_goal=1.,blocked_since=-1.;bool inserted=false,map_loss=false;
    for(int i=0;i<20000;++i) {
      const double t=i*.02;time(t);const auto now=r.node_->now();
      const auto pva=r.referenceAt(now);const auto yaw=r.headingAt(now);
      r.odom_p_=r.lio_p_=pva.p;r.odom_v_=pva.v;r.odom_yaw_=yaw.position;r.odom_yaw_rate_=yaw.rate;r.odom_stamp_=now;
      if(scene=="map_loss" && pva.p.head<2>().norm()>1.)map_loss=true;
      if((scene=="new_obstacle" || scene=="late_obstacle") && !inserted && pva.p.head<2>().norm()>1.) {
        // Fixed WORLD geometry in both old/new comparisons. A wall placed
        // relative to the moving feedback changes its voxel alignment when
        // timing changes, confounding a near-limit stopping comparison.
        inserted=true;Eigen::Vector3d forward(3.6760807,2.9763587,0.);forward.normalize();
        const Eigen::Vector3d side(-forward.y(),forward.x(),0.);
        const Eigen::Vector3d wall=(scene=="late_obstacle"?1.65:2.10)*forward+Eigen::Vector3d(0.,0.,.2);
        for(double y=-6.;y<=6.;y+=.08)for(double z=-.28;z<1.;z+=.08)
          world.push_back(wall+y*side+Eigen::Vector3d(0.,0.,z-.2));
      }
      if(!map_loss && (i%5==0 || i==0)) {
        std::vector<Eigen::Vector3d> points;for(const auto &p:world) if((p-pva.p).norm()<=2.5)points.push_back(p);
        r.map_input_->map->update(points,pva.p,now.seconds());
      }
      if(scene=="retarget" && leg==1 && r.phase_=="ACTIVE" && pva.p.head<2>().norm()>1.2) {
        geometry_msgs::msg::PoseStamped g;g.header.frame_id="odom";g.pose.position.x=.2;g.pose.position.y=.2;
        r.goal(g);leg=2;
      }
      if(t>=next_goal && leg<int(goals.size())) {
        geometry_msgs::msg::PoseStamped g;g.header.frame_id="odom";g.pose.position.x=goals[leg].x();g.pose.position.y=goals[leg].y();
        r.goal(g);++leg;next_goal=std::numeric_limits<double>::infinity();
      }
      const auto epoch=now+rclcpp::Duration::from_seconds(.1);
      if(r.checkMapForTick(epoch))r.executionTick(epoch);
      double clearance=2.;
      for(const auto &p:world) if(p.z()>=pva.p.z()-.30&&p.z()<=pva.p.z()+.11)clearance=std::min(clearance,(p-pva.p).head<2>().norm());
      out<<std::setprecision(12)<<t<<","<<pva.p.x()<<","<<pva.p.y()<<","<<pva.p.z()<<","<<pva.v.x()<<","<<pva.v.y()<<","<<pva.v.z()
        <<","<<pva.a.x()<<","<<pva.a.y()<<","<<pva.a.z()<<","<<yaw.position<<","<<yaw.rate<<","<<yaw.acceleration<<","<<r.phase_<<","<<r.behavior_
        <<","<<r.manager_.headingTimeScale()<<","<<r.publication_id_<<","<<r.rejected_replans_<<","<<clearance<<","<<r.manager_.localTimingGain()
        <<","<<r.manager_.guidedSeed()<<","<<r.manager_.executionCostValue()<<"\n";
      if(r.phase_=="BLOCKED" && (scene=="new_obstacle" || scene=="far_blocked")) {
        assert(!r.active_ && r.referenceAt(now).v.norm()<1e-6);
        if(blocked_since<0.)blocked_since=t;
        if(t-blocked_since>=2.) {std::cout<<"BENCHMARK expected BLOCKED hold T="<<t<<"\n";return true;}
      }
      if(r.phase_=="FINISHED" && !std::isfinite(next_goal)) {
        assert(scene!="new_obstacle" && scene!="late_obstacle" && scene!="far_blocked");
        if(leg==int(goals.size())) {std::cout<<"BENCHMARK complete T="<<t<<" rejected="<<r.rejected_replans_<<" plans="<<r.publication_id_<<"\n";return true;}
        next_goal=t+2.;
      }
      if(r.phase_=="ERROR" && scene=="map_loss") {
        assert(map_loss && !r.map_input_->fresh());std::cout<<"BENCHMARK expected stale-map ERROR T="<<t<<"\n";return true;
      }
      if(r.phase_=="ERROR" && scene=="late_obstacle") {
        assert(inserted);std::cout<<"BENCHMARK expected unavailable-stop ERROR T="<<t<<"\n";return true;
      }
      if(r.phase_=="ERROR" || (r.phase_=="BLOCKED" && scene!="new_obstacle" && scene!="far_blocked")) {
        std::cerr<<"BENCHMARK stopped "<<r.phase_<<" detail="<<r.plan_detail_<<" t="<<t<<"\n";return false;
      }
    }
    std::cerr<<"BENCHMARK timeout\n";return false;
  }
};
}
int main(int argc,char **argv) {
  const char *domain=std::getenv("ROS_DOMAIN_ID");
  if(!domain || std::string(domain)!="217") {std::cerr<<"Use isolated ROS_DOMAIN_ID=217\n";return 2;}
  rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("easyplanner");ego_planner::PlannerRuntime r(node);
  const auto scene=node->declare_parameter("benchmark_case","single");const char *file=std::getenv("EASYPLANNER_BENCH_TRACE");
  assert(scene=="empty" || scene=="single" || scene=="double" || scene=="flight49" || scene=="retarget" ||
         scene=="new_obstacle" || scene=="late_obstacle" || scene=="far_blocked" || scene=="map_loss" || scene=="narrow");
  bool ok=ego_planner::PlannerRuntimeRegression::run(r,file?file:"/tmp/easyplanner-benchmark.csv",scene);
  rclcpp::shutdown();return ok?0:1;
}
