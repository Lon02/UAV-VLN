// Actual ROS action server/client + read-only queries, virtual perfect tracking.
// No Offboard node, arming, FCU, camera, LiDAR or flight dynamics.
#define main easyplanner_unused_main
#include "../src/planner_node.cpp"
#undef main
#include <rcl/time.h>
#include <cassert>
#include <thread>

namespace ego_planner {
class NavigationApiRegression {
  using ClientHandle=rclcpp_action::ClientGoalHandle<action::Navigate>;
  PlannerRuntime &r;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp_action::Client<action::Navigate>::SharedPtr client;
  double t{1000.};
  void spin() {executor.spin_some();}
  template<class Future> auto wait(Future future) {
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(future.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
      spin();assert(std::chrono::steady_clock::now()<end);std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return future.get();
  }
  void feedback() {
    const auto now=r.node_->now();const auto p=r.referenceAt(now);const auto yaw=r.headingAt(now);
    r.odom_p_=r.lio_p_=p.p;r.odom_v_=p.v;r.odom_yaw_=yaw.position;r.odom_yaw_rate_=yaw.rate;
    r.have_odom_=r.valid_odom_=true;r.odom_stamp_=now;
    r.seed_received_=std::chrono::steady_clock::now();
    r.map_input_->map->update({},p.p,now.seconds());
  }
  void step() {
    t+=.05;assert(rcl_set_ros_time_override(r.node_->get_clock()->get_clock_handle(),int64_t(t*1e9))==RCL_RET_OK);
    feedback();r.tick();spin();
    assert(r.phase_!="ERROR");
    const auto yaw=r.headingAt(r.node_->now());assert(std::abs(yaw.rate)<=r.yaw_rate_+1e-5);
    assert(r.referenceAt(r.node_->now()).p.z()>=.15 && r.referenceAt(r.node_->now()).p.z()<=.25);
  }
  void reset() {
    t+=1.;assert(rcl_set_ros_time_override(r.node_->get_clock()->get_clock_handle(),int64_t(t*1e9))==RCL_RET_OK);
    trajectory_msgs::msg::MultiDOFJointTrajectory seed;seed.header.frame_id="odom";seed.header.stamp=r.node_->now();
    seed.points.resize(1);seed.points[0].transforms.resize(1);
    seed.points[0].transforms[0].translation.z=.2;seed.points[0].transforms[0].rotation.w=1.;
    r.seed(seed);feedback();r.tick();spin();
    assert(r.enabled_ && r.phase_=="READY");
  }
  ClientHandle::SharedPtr send(double x,double y,double yaw=0.,bool orient=true,double stop_clearance=0.) {
    action::Navigate::Goal g;g.header.frame_id="odom";g.header.stamp=r.node_->now();
    g.execution_epoch=r.execution_epoch_;g.target.x=x;g.target.y=y;g.target.z=.2;g.use_yaw=orient;g.yaw=yaw;
    g.stop_clearance_m=stop_clearance;
    return wait(client->async_send_goal(g));
  }
  template<class Predicate> void until(Predicate predicate,int count=2400) {
    for(int i=0;i<count && !predicate();++i) step();assert(predicate());
  }
 public:
  explicit NavigationApiRegression(PlannerRuntime &runtime):r(runtime) {
    r.timer_->cancel();executor.add_node(r.node_);
    auto clock=r.node_->get_clock()->get_clock_handle();assert(rcl_enable_ros_time_override(clock)==RCL_RET_OK);
    client=rclcpp_action::create_client<action::Navigate>(r.node_,"planning/navigate");
    assert(client->wait_for_action_server(std::chrono::seconds(3)));
  }
  void run() {
    reset();
    // Geometry queries cannot publish/commit/turn, nor claim outside-window or
    // wrong-height candidates reachable. Occupancy and fence share the runtime query.
    srv::EvaluateGoals::Request q;q.header.frame_id="odom";q.execution_epoch=r.execution_epoch_;
    for(const Eigen::Vector3d p: {Eigen::Vector3d(.8,.4,.2),Eigen::Vector3d(4.,4.,.2),Eigen::Vector3d(.8,.4,0.)}) {
      geometry_msgs::msg::Point m;m.x=p.x();m.y=p.y();m.z=p.z();q.targets.push_back(m);q.terminal_yaws.push_back(0.);
    }
    srv::EvaluateGoals::Response response;const auto before=r.publication_id_;
    r.evaluateGoals(q,response);assert(response.ready && response.reachable[0] && !response.reachable[1] && !response.reachable[2]);
    assert(response.evaluated==std::vector<bool>({true,true,true}));
    assert(response.endpoint_clearance_cost.size()==3 && response.endpoint_clearance_cost[0]==0. &&
           !std::isfinite(response.endpoint_clearance_cost[1]));
    assert(!response.outside_local_window[0] && response.outside_local_window[1] && !response.outside_local_window[2]);
    assert(r.publication_id_==before && !r.pending_ && !r.active_ && !r.execution_reference_);
    // A far endpoint cannot mask a blocked live start. Task code must not
    // mistake this denial for permission to start a receding-horizon action.
    r.map_input_->map->update({r.odom_p_},r.odom_p_,r.node_->now().seconds()+1e-6);
    r.evaluateGoals(q,response);
    assert(response.ready && !response.reachable[1] && response.evaluated[1] && !response.outside_local_window[1]);
    reset();q.execution_epoch=r.execution_epoch_;
    r.map_input_->map->update({{.8,.4,.2}},r.odom_p_,r.node_->now().seconds()+1e-6);
    r.evaluateGoals(q,response);assert(!response.reachable[0]);reset();
    auto detour=q;detour.execution_epoch=r.execution_epoch_;detour.targets.resize(1);detour.terminal_yaws.resize(1);
    detour.targets[0].x=1.5;detour.targets[0].y=0.;detour.targets[0].z=.2;
    r.map_input_->map->update({{.75,0.,.2}},r.odom_p_,r.node_->now().seconds()+1e-6);
    r.evaluateGoals(detour,response);assert(response.ready && response.reachable[0] && response.path_length_m[0]>1.5);
    assert(r.publication_id_==before && !r.execution_reference_);reset();

    // A geometrically admitted stop near inflation carries the SAME soft
    // clearance preference as the optimizer, without increasing hard inflation.
    auto edge=detour;edge.execution_epoch=r.execution_epoch_;edge.targets[0].x=.8;edge.targets[0].y=.4;
    r.map_input_->map->update({{1.55,.4,.2}},r.odom_p_,r.node_->now().seconds()+1e-6);
    r.evaluateGoals(edge,response);
    assert(response.ready && response.reachable[0] && response.endpoint_clearance_cost[0]>0.);
    assert(r.publication_id_==before && !r.execution_reference_);
    // Same obstacle and route map: a passage is legal, but not a 15 cm-reserve
    // observation station. Ordinary task/approach goals keep their zero default.
    edge.stop_clearance_m=.15;r.evaluateGoals(edge,response);
    assert(response.ready && response.evaluated[0] && !response.reachable[0]);
    assert(!send(.8,.4,0.,true,.15));
    edge.stop_clearance_m=0.;r.evaluateGoals(edge,response);assert(response.reachable[0]);reset();

    // New observations shrink only the FINAL stop reserve, while the actual
    // route/start remain unoccupied. Use the existing checked brake and typed
    // BLOCKED, not a sudden reference drop, terminal turn or relaxed admission.
    auto station=send(1.,0.,2.8,true,.15);assert(station);
    auto station_result=client->async_get_result(station);
    for(int i=0;i<4;++i) step();
    r.map_input_->map->update({{1.75,0.,.2}},r.odom_p_,r.node_->now().seconds()+1e-6);
    assert(!r.map_input_->map->blocked({1.,0.,.2}));
    r.tick();spin();assert(r.behavior_=="BRAKE" && !r.terminal_turn_);
    until([&]{return !r.task_goal_;});
    assert(wait(station_result).result->code==action::Navigate::Result::BLOCKED);
    assert(r.phase_=="BLOCKED" && r.odom_v_.norm()<1e-6);reset();

    // New task: move, settle, final yaw, settle, typed success. Returning the
    // action result before final orientation or on predicted arrival is forbidden.
    auto h=send(.8,.4,2.8);assert(h);auto result=client->async_get_result(h);
    bool saw_terminal=false;Eigen::Vector3d terminal_p;
    until([&]{
      if(r.terminal_turn_) {
        const auto p=r.referenceAt(r.node_->now()).p;
        if(!saw_terminal) {terminal_p=p;saw_terminal=true;}
        assert((p-terminal_p).norm()<1e-6);
      }
      return !r.task_goal_;
    });
    auto reached=wait(result);assert(reached.code==rclcpp_action::ResultCode::SUCCEEDED);
    assert(reached.result->code==action::Navigate::Result::REACHED && saw_terminal);
    assert((r.lio_p_-Eigen::Vector3d(.8,.4,.2)).norm()<=r.position_tolerance_);
    assert(std::abs(wrapYaw(r.odom_yaw_-2.8))<=r.heading_tolerance_);

    // The action owns the FINAL destination, including outside the current
    // 4 m window. Native receding-horizon segments are not separate task goals
    // and cannot produce an early REACHED at an arbitrary relay endpoint.
    reset();auto far=send(3.8,3.2,.4);assert(far);auto far_result=client->async_get_result(far);
    bool saw_local_segment=false;
    until([&]{
      if(r.active_ && !r.final_segment_) {saw_local_segment=true;assert(r.task_goal_);}
      return !r.task_goal_;
    });
    assert(saw_local_segment && wait(far_result).result->code==action::Navigate::Result::REACHED);
    assert((r.lio_p_-Eigen::Vector3d(3.8,3.2,.2)).norm()<=r.position_tolerance_);

    // Restore the earlier final pose for the following terminal-yaw cancel.
    reset();h=send(.8,.4,2.8);result=client->async_get_result(h);
    until([&]{return !r.task_goal_;});assert(wait(result).result->code==action::Navigate::Result::REACHED);

    // Cancel while yawing: preserve XY, brake yaw, keep the stream alive, do
    // not resume the old goal or use STOPPED (sampler treats that as Land).
    h=send(.8,.4,-1.0);assert(h);result=client->async_get_result(h);
    until([&]{return r.terminal_turn_ && std::abs(r.odom_yaw_rate_)>.02;});
    assert(wait(client->async_cancel_goal(h))->goals_canceling.size()==1);
    until([&]{return !r.task_goal_;});
    auto canceled=wait(result);assert(canceled.code==rclcpp_action::ResultCode::CANCELED);
    assert(canceled.result->code==action::Navigate::Result::CANCELED && r.phase_=="FINISHED" && r.enabled_);
    assert((r.referenceAt(r.node_->now()).p-Eigen::Vector3d(.8,.4,.2)).norm()<1e-4);
    assert(std::abs(r.odom_yaw_rate_)<1e-6);

    reset();h=send(1.4,0.,0.);assert(h);result=client->async_get_result(h);
    until([&]{return r.behavior_=="MOVE" && r.odom_v_.norm()>.04;});
    assert(wait(client->async_cancel_goal(h))->goals_canceling.size()==1);
    until([&]{return !r.task_goal_;});canceled=wait(result);
    assert(canceled.code==rclcpp_action::ResultCode::CANCELED && r.phase_=="FINISHED");
    assert(r.odom_v_.norm()<1e-6 && r.odom_p_.x()<1.3);
    for(int i=0;i<30;++i)step();assert(r.behavior_=="HOLD" && !r.pending_);

    // A found object replaces an ongoing observation goal without a mandatory
    // cancel/stop for a forward continuation. Exact future PVA stays continuous.
    reset();h=send(1.,0.);assert(h);result=client->async_get_result(h);
    until([&]{return r.behavior_=="MOVE" && r.odom_v_.norm()>.04;});
    auto replacement=send(1.5,0.);assert(replacement);
    assert(wait(result).result->code==action::Navigate::Result::PREEMPTED);
    step();assert(r.behavior_=="MOVE" && r.odom_v_.norm()>.04 && !r.cancel_braking_);
    auto replacement_result=client->async_get_result(replacement);
    until([&]{return !r.task_goal_;});
    assert(wait(replacement_result).result->code==action::Navigate::Result::REACHED);

    // Invalid new goals don't replace an active task; a valid manual goal does.
    reset();h=send(1.,.5);assert(h);result=client->async_get_result(h);
    assert(!send(10.,10.));assert(r.task_goal_);
    geometry_msgs::msg::PoseStamped manual;manual.header.frame_id="odom";manual.pose.position.x=10.;
    r.goal(manual);assert(r.task_goal_);
    manual.pose.position.x=.4;manual.pose.position.y=.4;r.goal(manual);spin();
    auto preempted=wait(result);assert(preempted.result->code==action::Navigate::Result::PREEMPTED);
    assert(!r.terminal_yaw_ && r.pending_ && (r.pending_goal_-Eigen::Vector3d(.4,.4,.2)).norm()<1e-8);

    // No-go task optimization -> checked stop -> typed BLOCKED, no resumed old destination.
    reset();h=send(1.,0.);assert(h);result=client->async_get_result(h);
    until([&]{return r.behavior_=="MOVE" && r.odom_v_.norm()>.04;});
    r.planningRejected(true,"synthetic unavailable task route");
    until([&]{return !r.task_goal_;});assert(wait(result).result->code==action::Navigate::Result::BLOCKED);
    assert(r.phase_=="BLOCKED" && r.odom_v_.norm()<1e-6);

    reset();h=send(1.,0.);assert(h);result=client->async_get_result(h);
    trajectory_msgs::msg::MultiDOFJointTrajectory empty;r.seed(empty);spin();
    assert(wait(result).result->code==action::Navigate::Result::PERMISSION_LOST);
    assert(!r.enabled_ && r.phase_=="STOPPED");
    reset();h=send(1.,0.);assert(h);result=client->async_get_result(h);
    t+=1.;assert(rcl_set_ros_time_override(r.node_->get_clock()->get_clock_handle(),int64_t(t*1e9))==RCL_RET_OK);
    r.odom_stamp_=r.node_->now();r.seed_received_=std::chrono::steady_clock::now();r.tick();spin();
    assert(wait(result).result->code==action::Navigate::Result::INPUT_LOST && r.phase_=="ERROR");
    std::cout<<"PASS action/query: read-only local evaluation, terminal yaw, turn/move cancel, manual preemption, blocked stop, permission and map loss\\n";
  }
};
}
int main(int argc,char **argv) {
  assert(std::string(std::getenv("ROS_DOMAIN_ID") ? std::getenv("ROS_DOMAIN_ID") : "")=="232");
  rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("easyplanner");
  ego_planner::PlannerRuntime runtime(node);ego_planner::NavigationApiRegression(runtime).run();
  rclcpp::shutdown();return 0;
}
